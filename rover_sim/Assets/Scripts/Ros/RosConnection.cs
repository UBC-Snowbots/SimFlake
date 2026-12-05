using System;
using System.Buffers;
using System.Buffers.Text;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Text;
using System.Threading;
using UnityEngine;

namespace SimFlake.Ros
{
    /// <summary>
    /// Shortcut API. Typical use inside a MonoBehaviour:
    /// <code>
    ///   var pub = Ros.Advertise&lt;sensor_msgs.msg.Imu&gt;("/imu/data");
    ///   pub.Publish(msg);                         // any thread
    ///   Ros.Subscribe&lt;geometry_msgs.msg.Twist&gt;("/cmd_vel", OnCmdVel);   // callback runs on the main thread
    /// </code>
    /// </summary>
    public static class Ros
    {
        public static RosPublisher<T> Advertise<T>(string topic, int queueSize = 10, bool dedicatedSocket = false) where T : RosMessage
            => RosConnection.Instance.Advertise<T>(topic, queueSize, dedicatedSocket);

        public static RosSubscription Subscribe<T>(string topic, Action<T> callback, int queueLength = 10, int throttleMs = 0) where T : RosMessage
            => RosConnection.Instance.Subscribe(topic, callback, queueLength, throttleMs);

        public static bool Connected => RosConnection.HasInstance && RosConnection.Instance.IsConnected;

        /// <summary>rosbridge call_service. <paramref name="argsJson"/> is the request as a JSON object (e.g.
        /// <c>{"topic":"/x"}</c>). The callback runs on the main thread with (values JSON, result); values is null and
        /// result false when rosbridge reports an error. Returns false (no callback) when not connected. If rosbridge
        /// never answers (disconnect, service hangs) the callback is never called, so callers need their own timeout.</summary>
        public static bool CallService(string service, string argsJson, Action<string, bool> callback)
            => RosConnection.HasInstance && RosConnection.Instance.CallService(service, argsJson, callback);
    }

    public sealed class RosPublisher<T> where T : RosMessage
    {
        public readonly string Topic;
        public readonly int QueueSize;
        internal readonly RosBridgeSocket Socket;
        internal readonly RosBridgeSocket.PendingCounter Pending = new RosBridgeSocket.PendingCounter();
        readonly byte[] prefix;

        internal RosPublisher(string topic, int queueSize, RosBridgeSocket socket)
        {
            Topic = topic;
            QueueSize = Math.Max(1, queueSize);
            Socket = socket;
            prefix = Encoding.UTF8.GetBytes("{\"op\":\"publish\",\"topic\":" + RosJson.Quote(topic) + ",\"msg\":");
        }

        internal string AdvertiseOp() =>
            "{\"op\":\"advertise\",\"topic\":" + RosJson.Quote(Topic) + ",\"type\":" + RosJson.Quote(RosType<T>.Name) +
            ",\"queue_size\":" + QueueSize + "}";

        /// <summary>Stop publishing (an object that is destroyed while the scene keeps running, e.g. a swapped-out rover):
        /// closes a dedicated socket, and the advertisement is not repeated on reconnect.</summary>
        public void Close()
        {
            if (RosConnection.HasInstance) RosConnection.Instance.Close(Socket, AdvertiseOp);
        }

        /// <summary>True when the frame was queued, false when dropped (not connected, or the publisher is behind).</summary>
        public bool Publish(T msg)
        {
            if (!Socket.Connected) return false;
            // Drop instead of building up latency when the link can't keep up.
            if (Volatile.Read(ref Pending.Value) >= QueueSize) return false;

            string body = JsonUtility.ToJson(msg);
            byte[] buf;
            int len;
            if (msg is IBinaryMessage bin)
            {
                // body is "{...}" without the binary field: splice `"data":"<base64>"` in before the closing brace.
                var data = bin.BinaryData;
                int bodyLen = body.Length - 1; // drop trailing '}'
                bool hasFields = body.Length > 2;
                string fieldHead = (hasFields ? "," : "") + "\"" + bin.BinaryFieldName + "\":\"";
                int b64Len = Base64.GetMaxEncodedToUtf8Length(data.Count);
                int max = prefix.Length + Encoding.UTF8.GetMaxByteCount(bodyLen) + fieldHead.Length + b64Len + 3;
                buf = ArrayPool<byte>.Shared.Rent(max);
                len = 0;
                Buffer.BlockCopy(prefix, 0, buf, 0, prefix.Length); len += prefix.Length;
                len += Encoding.UTF8.GetBytes(body, 0, bodyLen, buf, len);
                len += Encoding.ASCII.GetBytes(fieldHead, 0, fieldHead.Length, buf, len);
                Base64.EncodeToUtf8(new ReadOnlySpan<byte>(data.Array, data.Offset, data.Count),
                                    new Span<byte>(buf, len, b64Len), out _, out int written);
                len += written;
                buf[len++] = (byte)'"';
                buf[len++] = (byte)'}';
                buf[len++] = (byte)'}';
            }
            else
            {
                int max = prefix.Length + Encoding.UTF8.GetMaxByteCount(body.Length) + 1;
                buf = ArrayPool<byte>.Shared.Rent(max);
                Buffer.BlockCopy(prefix, 0, buf, 0, prefix.Length);
                len = prefix.Length + Encoding.UTF8.GetBytes(body, 0, body.Length, buf, prefix.Length);
                buf[len++] = (byte)'}';
            }
            return Socket.Enqueue(new RosBridgeSocket.Frame { Buffer = buf, Length = len, Pooled = true, Counter = Pending });
        }
    }

    public abstract class RosSubscription
    {
        public readonly string Topic;
        internal RosSubscription(string topic) { Topic = topic; }
        internal abstract string SubscribeOp();
        internal abstract void HandleBackground(string fullJson, ConcurrentQueue<Action> mainThread);
        public bool Active { get; internal set; } = true;
        public void Unsubscribe()
        {
            Active = false;
            if (RosConnection.HasInstance) RosConnection.Instance.Unsubscribe(this);
        }
    }

    internal sealed class RosSubscription<T> : RosSubscription where T : RosMessage
    {
        readonly Action<T> callback;
        readonly int queueLength, throttleMs;
        bool gotFirst;

        public RosSubscription(string topic, Action<T> cb, int queueLength, int throttleMs) : base(topic)
        {
            callback = cb;
            this.queueLength = queueLength;
            this.throttleMs = throttleMs;
        }

        internal override string SubscribeOp() =>
            "{\"op\":\"subscribe\",\"topic\":" + RosJson.Quote(Topic) + ",\"type\":" + RosJson.Quote(RosType<T>.Name) +
            ",\"queue_length\":" + queueLength + ",\"throttle_rate\":" + throttleMs + "}";

        internal override void HandleBackground(string fullJson, ConcurrentQueue<Action> mainThread)
        {
            string body = RosJson.ExtractField(fullJson, "msg");
            if (body == null) return;
            T msg = JsonUtility.FromJson<T>(body); // JsonUtility is safe to use off the main thread
            if (!gotFirst) { gotFirst = true; Debug.Log($"[ROS] first message on {Topic}"); }
            mainThread.Enqueue(() => { if (Active) callback(msg); });
        }
    }

    /// <summary>
    /// Owns the rosbridge connection(s). One is created automatically the first time a script
    /// uses <see cref="Ros"/>; drop this component into a scene only if you want to change the settings.
    /// </summary>
    [DefaultExecutionOrder(-1000)]
    public sealed class RosConnection : MonoBehaviour
    {
        [Tooltip("rosbridge WebSocket URL. Override with env SIMFLAKE_ROSBRIDGE_URL or the --rosbridge-url <url> command-line flag.")]
        public string rosbridgeUrl = "ws://127.0.0.1:9090";

        [Tooltip("If nothing is listening at the URL above (and it is localhost), start rosbridge automatically using your ~/.bashrc ROS environment. It is stopped again when the sim stops.")]
        public bool autoLaunchRosbridge = true;

        // Camera streams go through their own rosbridge process. rosbridge is one Python process: decoding a raw
        // 640x480 stream (~37 MB/s of base64 JSON at 30 Hz) keeps it at 85-100 % CPU, and then fast publishers stall the
        // other way (measured, /cmd_vel: 60 Hz fine, 100 Hz up to 0.4 s late, 150 Hz 2 s, 230 Hz nothing arrives; sim_check
        // published ~230 Hz and turning by ROS looked broken). When the sim launches rosbridge itself it also launches "rosbridge_streams" on the next
        // port. When a rosbridge is already running (started by you or a launch file, maybe on another domain), the
        // streams share it, as before, unless --rosbridge-stream-url / SIMFLAKE_ROSBRIDGE_STREAM_URL says otherwise.
        Uri streamUri;                                   // null until decided
        readonly List<RosBridgeSocket> pendingStreams = new List<RosBridgeSocket>();

        [Tooltip("Show a small connection indicator in the corner of the Game view.")]
        public bool showStatusOverlay = true;

        static RosConnection instance;
        static bool quitting;
        public static bool HasInstance => instance != null;

        /// <summary>No ROS at all: a multiplayer client (the host is the one that talks to ROS, see NetSession). Publishers and
        /// subscriptions still work but nothing is sent and rosbridge is never launched.</summary>
        public static bool Offline { get; private set; }

        /// <summary>Switch <see cref="Offline"/>. The current connection is shut down (and rosbridge stopped if we launched it);
        /// the next Advertise / Subscribe builds a new one. Scripts of the scene that is running keep their old (dead) publishers:
        /// call this before loading a world.</summary>
        public static void SetOffline(bool off)
        {
            if (Offline == off) return;
            Offline = off;
            if (instance != null) DestroyImmediate(instance);     // OnDestroy -> Shutdown; only this component, a scene may share its object
            instance = null;
            quitting = false;
            Debug.Log(off ? "[ROS] off (network client)" : "[ROS] back on");
        }

        public static RosConnection Instance
        {
            get
            {
                if (instance != null) return instance;
                if (quitting) throw new InvalidOperationException("ROS connection is shutting down");
                instance = FindObjectOfType<RosConnection>();
                if (instance == null)
                    instance = new GameObject("ROS Connection (auto)").AddComponent<RosConnection>();
                instance.Init();
                return instance;
            }
        }

        readonly object registryLock = new object();
        readonly ConcurrentQueue<Action> mainThread = new ConcurrentQueue<Action>();
        readonly Dictionary<string, List<RosSubscription>> subsByTopic = new Dictionary<string, List<RosSubscription>>();
        readonly List<Func<string>> mainAdverts = new List<Func<string>>();
        readonly List<RosBridgeSocket> sockets = new List<RosBridgeSocket>();
        RosBridgeSocket main;
        Uri uri;
        bool initialized;
        float launchAfter = -1;
        readonly Dictionary<string, (Action<string, bool> cb, int tick)> pendingCalls = new Dictionary<string, (Action<string, bool> cb, int tick)>();
        int nextCallId;

        public bool IsConnected => main != null && main.Connected;
        public string Url => uri?.ToString();

        void Awake()
        {
            if (instance != null && instance != this) { Destroy(gameObject); return; }
            instance = this;
            Init();
        }

        void Init()
        {
            if (initialized) return;
            initialized = true;
            quitting = false;
            if (transform.parent == null) DontDestroyOnLoad(gameObject);

            string url = Environment.GetEnvironmentVariable("SIMFLAKE_ROSBRIDGE_URL");
            var args = Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
                if (args[i] == "--rosbridge-url") url = args[i + 1];
            if (!string.IsNullOrEmpty(url)) rosbridgeUrl = url;
            uri = new Uri(rosbridgeUrl);

            string streamUrl = Environment.GetEnvironmentVariable("SIMFLAKE_ROSBRIDGE_STREAM_URL");
            for (int i = 0; i < args.Length - 1; i++)
                if (args[i] == "--rosbridge-stream-url") streamUrl = args[i + 1];
            streamUri = !string.IsNullOrEmpty(streamUrl) ? new Uri(streamUrl) : null;

            main = NewSocket("rosbridge", MainHandshake, start: !Offline);
            main.OnText = HandleIncoming;
            // Give an already-running rosbridge a moment to answer before launching our own.
            launchAfter = !Offline && autoLaunchRosbridge && uri.IsLoopback ? Time.realtimeSinceStartup + 1.5f : -1;
            if (!Offline && launchAfter < 0 && streamUri == null) SetStreamUri(uri);
        }

        void SetStreamUri(Uri u)
        {
            streamUri = u;
            if (u != uri) Debug.Log($"[ROS] camera streams go through {u} (control topics: {uri})");
            foreach (var s in pendingStreams) { s.Uri = u; s.Start(); }
            pendingStreams.Clear();
        }

        RosBridgeSocket NewSocket(string name, Func<List<string>> handshake, bool start = true)
        {
            var s = new RosBridgeSocket(uri, name) { Log = m => Debug.Log("[ROS] " + m), Handshake = handshake };
            sockets.Add(s);
            if (start) s.Start();
            return s;
        }

        List<string> MainHandshake()
        {
            var ops = new List<string>();
            lock (registryLock)
            {
                foreach (var a in mainAdverts) ops.Add(a());
                foreach (var list in subsByTopic.Values)
                    foreach (var s in list) ops.Add(s.SubscribeOp());
            }
            return ops;
        }

        public RosPublisher<T> Advertise<T>(string topic, int queueSize, bool dedicatedSocket) where T : RosMessage
        {
            if (!dedicatedSocket)
            {
                var pub = new RosPublisher<T>(topic, queueSize, main);
                lock (main.HandshakeLock)
                {
                    lock (registryLock) mainAdverts.Add(pub.AdvertiseOp);
                    if (main.Connected) main.EnqueueText(pub.AdvertiseOp());
                }
                return pub;
            }
            // Big streams (camera images) get their own socket so they never delay small messages.
            var sock = NewSocket("rosbridge:" + topic, null, start: false);
            var dpub = new RosPublisher<T>(topic, queueSize, sock);
            sock.Handshake = () => new List<string> { dpub.AdvertiseOp() };
            if (streamUri != null) { sock.Uri = streamUri; sock.Start(); }
            else pendingStreams.Add(sock);                      // until we know whether there is a streams rosbridge
            return dpub;
        }

        public RosSubscription Subscribe<T>(string topic, Action<T> callback, int queueLength, int throttleMs) where T : RosMessage
        {
            var sub = new RosSubscription<T>(topic, callback, queueLength, throttleMs);
            lock (main.HandshakeLock)
            {
                lock (registryLock)
                {
                    if (!subsByTopic.TryGetValue(topic, out var list)) subsByTopic[topic] = list = new List<RosSubscription>();
                    list.Add(sub);
                }
                if (main.Connected) main.EnqueueText(sub.SubscribeOp());
            }
            return sub;
        }

        public bool CallService(string service, string argsJson, Action<string, bool> callback)
        {
            if (main == null || !main.Connected) return false;
            string id = "call_service:" + service + ":" + Interlocked.Increment(ref nextCallId);
            int now = Environment.TickCount;
            lock (registryLock)
            {
                // Forget calls that never got an answer (sent just before a disconnect, etc.).
                List<string> stale = null;
                foreach (var kv in pendingCalls)
                    if (unchecked(now - kv.Value.tick) > 30000) { if (stale == null) stale = new List<string>(); stale.Add(kv.Key); }
                if (stale != null) foreach (var k in stale) pendingCalls.Remove(k);
                pendingCalls[id] = (callback, now);
            }
            string op = "{\"op\":\"call_service\",\"id\":" + RosJson.Quote(id) + ",\"service\":" + RosJson.Quote(service) +
                        ",\"args\":" + (string.IsNullOrEmpty(argsJson) ? "{}" : argsJson) + "}";
            if (main.EnqueueText(op)) return true;
            lock (registryLock) pendingCalls.Remove(id);
            return false;
        }

        // Background thread. Returns false when id isn't one of our pending calls.
        bool CompleteCall(string id, string values, bool result)
        {
            if (id == null) return false;
            Action<string, bool> cb;
            lock (registryLock)
            {
                if (!pendingCalls.TryGetValue(id, out var entry)) return false;
                pendingCalls.Remove(id);
                cb = entry.cb;
            }
            if (cb != null) mainThread.Enqueue(() => cb(values, result));
            return true;
        }

        internal void Close(RosBridgeSocket socket, Func<string> advertiseOp)
        {
            if (socket != main)
            {
                socket.Dispose();
                sockets.Remove(socket);
                pendingStreams.Remove(socket);
                return;
            }
            lock (registryLock) mainAdverts.Remove(advertiseOp);
        }

        internal void Unsubscribe(RosSubscription sub)
        {
            sub.Active = false;
            lock (main.HandshakeLock)
            {
                bool last = false;
                lock (registryLock)
                {
                    if (subsByTopic.TryGetValue(sub.Topic, out var list))
                    {
                        list.Remove(sub);
                        if (list.Count == 0) { subsByTopic.Remove(sub.Topic); last = true; }
                    }
                }
                // Last local subscriber gone: drop rosbridge's subscription too. rosbridge is one Python process, and a busy
                // topic nobody reads still costs it (see claude/rosbridge-camera-starvation.md). Our subscribes carry no id,
                // so this removes this client's subscription to the topic.
                if (last && main.Connected) main.EnqueueText("{\"op\":\"unsubscribe\",\"topic\":" + RosJson.Quote(sub.Topic) + "}");
            }
        }

        [Serializable] class Envelope { public string op; public string id; public string topic; public string level; public string msg; }

        // Background thread.
        void HandleIncoming(string json)
        {
            string op = ReadStringField(json, "op");
            if (op == "publish")
            {
                string topic = ReadStringField(json, "topic");
                RosSubscription[] targets;
                lock (registryLock)
                {
                    if (topic == null || !subsByTopic.TryGetValue(topic, out var list)) return;
                    targets = list.ToArray();
                }
                foreach (var s in targets) s.HandleBackground(json, mainThread);
            }
            else if (op == "service_response")
            {
                bool ok = RosJson.ExtractField(json, "result")?.Trim() == "true";
                CompleteCall(ReadStringField(json, "id"), ok ? RosJson.ExtractField(json, "values") : null, ok);
            }
            else if (op == "status")
            {
                var env = JsonUtility.FromJson<Envelope>(json);
                // An error about one of our service calls (e.g. rosapi not running): fail the call quietly, the caller decides.
                if (env.level == "error" && CompleteCall(env.id, null, false)) return;
                if (env.level == "error") Debug.LogError("[rosbridge] " + env.msg);
                else if (env.level == "warning") Debug.LogWarning("[rosbridge] " + env.msg);
            }
        }

        static string ReadStringField(string json, string key)
        {
            return RosJson.Unquote(RosJson.ExtractField(json, key));
        }

        void Update()
        {
            while (mainThread.TryDequeue(out var a))
            {
                try { a(); }
                catch (Exception e) { Debug.LogException(e); }
            }

            if (launchAfter > 0 && Time.realtimeSinceStartup > launchAfter)
            {
                launchAfter = -1;
                if (!main.Connected)
                {
                    RosBridgeLauncher.Launch(uri.Port);
                    // the camera port is ours to start; elsewhere (Windows / macOS) cameras share the main rosbridge
                    if (streamUri == null && RosProcess.Supported)
                    {
                        var su = new UriBuilder(uri) { Port = uri.Port + 1 }.Uri;
                        RosBridgeLauncher.Launch(su.Port, "rosbridge_streams");
                        SetStreamUri(su);
                    }
                }
                if (streamUri == null) SetStreamUri(uri);
            }
        }

        void OnGUI()
        {
            if (!showStatusOverlay) return;
            string text;
            Color c;
            if (Offline) { text = "ROS: off (network client)"; c = new Color(0.6f, 0.65f, 0.7f); }
            else if (IsConnected) { text = "ROS: connected"; c = new Color(0.2f, 0.8f, 0.3f); }
            else if (RosBridgeLauncher.Running) { text = "ROS: starting rosbridge..."; c = new Color(0.95f, 0.75f, 0.2f); }
            else { text = $"ROS: waiting for rosbridge ({uri?.Host}:{uri?.Port})"; c = new Color(0.9f, 0.3f, 0.3f); }
            var prev = GUI.color;
            GUI.color = c;
            GUI.Label(new Rect(Screen.width - 330, 6, 324, 22), text, new GUIStyle(GUI.skin.label) { alignment = TextAnchor.UpperRight, fontStyle = FontStyle.Bold });
            GUI.color = prev;
        }

        /// <summary>
        /// Before loading another scene: forget every subscription and advertisement (their owners are about to be
        /// destroyed) and close the per-topic camera sockets. The main socket and rosbridge stay up; the new scene's
        /// scripts advertise and subscribe again.
        /// </summary>
        public static void ResetForSceneChange()
        {
            if (instance == null) return;
            var c = instance;
            lock (c.main.HandshakeLock)
                lock (c.registryLock)
                {
                    foreach (var list in c.subsByTopic.Values)
                        foreach (var s in list) s.Active = false;
                    c.subsByTopic.Clear();
                    c.mainAdverts.Clear();
                }
            foreach (var s in c.sockets) if (s != c.main) s.Dispose();
            c.sockets.RemoveAll(s => s != c.main);
            c.pendingStreams.Clear();
            while (c.mainThread.TryDequeue(out _)) { }
        }

        void OnApplicationQuit() => Shutdown();
        void OnDestroy() { if (instance == this) Shutdown(); }

        void Shutdown()
        {
            if (!initialized) return;
            initialized = false;
            quitting = true;
            foreach (var s in sockets) s.Dispose();
            sockets.Clear();
            RosNodeRunner.StopAll();
            RosBridgeLauncher.Stop();
            if (instance == this) instance = null;
        }
    }
}
