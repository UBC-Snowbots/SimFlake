using System;
using System.Collections;
using System.Collections.Generic;
using System.Net;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace SimFlake.Net
{
    /// <summary>
    /// Multiplayer session (see <c>claude/multiplayer.md</c>). One host runs the world exactly as single player (rover physics,
    /// soil, props, ROS, sensor cameras); clients run the same build with physics frozen and ROS off, load the host's world and
    /// show its rover and astronauts as puppets posed from snapshots. Phase 2: each client also plays its own astronaut (simulated
    /// on the client against the frozen world, sent to the host, shown there to the rover's sensors and relayed to the others).
    ///
    /// Start: <c>--net-host [port]</c>, <c>--net-join host[:port]</c>, <c>--net-name name</c>, or the title page / Esc > NETWORK.
    /// Lives across scene loads; one per process. Everything runs on the main thread (the transport is polled in Update).
    /// </summary>
    [DefaultExecutionOrder(-1000)]
    public partial class NetSession : MonoBehaviour
    {
        public enum Role { Off, Host, Client }

        public static NetSession Instance { get; private set; }
        public static Role CurrentRole => Instance != null ? Instance.role : Role.Off;
        public static bool IsHost => CurrentRole == Role.Host;
        public static bool IsClient => CurrentRole == Role.Client;

        public static string PlayerName = DefaultName();
        /// <summary>Why the last session ended (shown on the title / NETWORK tab), or null.</summary>
        public static string LastError;

        static string DefaultName()
        {
            try { var n = Environment.UserName; if (!string.IsNullOrEmpty(n)) return n; } catch (Exception) { }
            return "player";
        }

        Role role;
        INetTransport transport;
        readonly NetWriter w = new NetWriter();
        readonly NetReader r = new NetReader(Array.Empty<byte>(), 0);
        public string Status { get; private set; } = "";
        public int Port { get; private set; }
        public long BytesSent => transport != null ? transport.BytesSent : 0;
        public long BytesReceived => transport != null ? transport.BytesReceived : 0;
        /// <summary>Payload by message id, and what went on the wire (see <see cref="NetTraffic"/>); null when not in a session.</summary>
        public NetTraffic Traffic => transport?.Traffic;
        public (long bytesSent, long bytesReceived, long packetsSent, long packetsReceived) Wire =>
            transport != null ? (transport.WireBytesSent, transport.WireBytesReceived, transport.WirePacketsSent, transport.WirePacketsReceived) : (0, 0, 0, 0);
        string pendingLeave;

        // ------------------------------------------------------------ host state
        sealed partial class Peer
        {
            public int Id; public string Name, Address, Build; public bool Ready; public int WorldSeq = -1;
            /// <summary>The client's clock (its astronauts' snapshots carry it) and its astronauts, by the client's own ids.</summary>
            public readonly NetClock Clock = new NetClock();
            public readonly Dictionary<int, NetActorPuppet> Own = new Dictionary<int, NetActorPuppet>();
        }
        readonly Dictionary<int, Peer> peers = new Dictionary<int, Peer>();
        int worldSeq;
        string worldScene = "";
        bool worldReady;
        float nextSnap, nextRefresh, nextPlayers;
        readonly NetRoverHost roverHost = new NetRoverHost();
        readonly NetActorsHost actorsHost = new NetActorsHost();
        readonly List<int> gone = new List<int>();
        readonly List<NetActorsHost.Entry> changed = new List<NetActorsHost.Entry>();
        SkyEnvironment hostSky;
        int skyState = -1;
        bool hadClient, quitWhenEmpty, warnedBig;
        Coroutine hostWorld;

        public int ClientCount => peers.Count;
        public string WorldScene => worldScene;
        public NetRoverHost RoverHost => roverHost;
        public int HostActorsLocal => actorsHost.LocalCount;
        public int ActorCount => role == Role.Host ? actorsHost.Count : puppets.Count + ownActors.Count;
        /// <summary>Other people's astronauts shown here (name tags): on a client everyone else's, on the host the clients'.</summary>
        public IEnumerable<NetActorPuppet> ShownAstronauts
        {
            get
            {
                if (role == Role.Client) { foreach (var p in puppets.Values) if (!p.Dead) yield return p; }
                else if (role == Role.Host) foreach (var peer in peers.Values) foreach (var p in peer.Own.Values) if (!p.Dead) yield return p;
            }
        }
        /// <summary>Host: the astronauts clients play, as shown here (tests).</summary>
        public IEnumerable<(string player, NetActorPuppet puppet, NetClock clock)> RemoteAstronauts
        {
            get { foreach (var peer in peers.Values) foreach (var p in peer.Own.Values) yield return (peer.Name, p, peer.Clock); }
        }
        /// <summary>Host only: fires each time snapshots go out (host time), for the net test's log.</summary>
        public event Action<double> SnapshotSent;

        // ------------------------------------------------------------ client state
        int hostPeer = -1;
        public string HostAddress { get; private set; } = "";
        public string HostName { get; private set; } = "";
        bool joined, clientReady, swapping;
        int clientSeq = -1;
        string loadingScene;
        readonly NetClock clock = new NetClock();
        readonly NetRoverPuppet rover = new NetRoverPuppet();
        readonly Dictionary<int, NetActorPuppet> puppets = new Dictionary<int, NetActorPuppet>();
        float nextFreeze, nextOwnRefresh, nextOwnSnap;
        int myPeerId = -1;
        /// <summary>The astronaut(s) this client plays (sent to the host).</summary>
        readonly NetActorsHost ownActors = new NetActorsHost();
        /// <summary>This client's own astronaut in the current world, or null.</summary>
        public Actor OwnAstronaut { get; private set; }
        public bool ClientReady => clientReady;
        public NetClock Clock => clock;
        public NetRoverPuppet RoverPuppet => rover;
        public IReadOnlyDictionary<int, NetActorPuppet> Puppets => puppets;
        public int RoundTripMs => transport != null && hostPeer >= 0 ? transport.RoundTripMs(hostPeer) : -1;

        /// <summary>Everyone in the session (host first), as the host last reported it.</summary>
        public readonly List<(string name, bool host, int rtt)> Players = new List<(string, bool, int)>();

        // ------------------------------------------------------------ LAN browsing (while not in a session)
        public sealed class Found
        {
            public string Address, Host, World, Build, Kind, Version = "?"; public int Port, Players, Protocol; public float Seen;
            /// <summary>The host's session id (0: an older host): the same host found on several networks is one row.</summary>
            public uint Session;
            /// <summary>Every address it answered from lately; <see cref="Address"/> is the best (LAN, then ZeroTier, then IPv6).</summary>
            public List<(string addr, string kind, int rank, float seen)> Via = new List<(string, string, int, float)>();
        }
        public readonly List<Found> Discovered = new List<Found>();
        INetTransport browser;
        float nextBrowse, browseUntil;

        // ============================================================ start-up

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
        static void Boot()
        {
            var name = Arg("--net-name");
            if (!string.IsNullOrEmpty(name)) PlayerName = name;
            // tests: lose incoming packets (link diagnostics, timeouts)
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            if (float.TryParse(Arg("--net-sim-loss") ?? "", System.Globalization.NumberStyles.Float, inv, out float loss)) LiteNetTransport.SimLossPercent = loss;
            var outage = (Arg("--net-sim-outage") ?? "").Split(':');
            if (outage.Length == 2 && float.TryParse(outage[0], System.Globalization.NumberStyles.Float, inv, out float o0)
                && float.TryParse(outage[1], System.Globalization.NumberStyles.Float, inv, out float o1))
            { LiteNetTransport.SimOutageStart = o0; LiteNetTransport.SimOutageSeconds = o1; }
            if (Flag("--net-host"))
            {
                var s = Ensure();
                s.quitWhenEmpty = Flag("--net-quit-when-empty");
                s.Host(ParsePort(Arg("--net-host"), NetProtocol.DefaultPort));
            }
            else if (Arg("--net-join") != null) Ensure().Join(Arg("--net-join"));
        }

        public static NetSession Ensure()
        {
            if (Instance != null) return Instance;
            var go = new GameObject("SimFlake Net");
            DontDestroyOnLoad(go);
            go.AddComponent<NetCapture>();
            return go.AddComponent<NetSession>();
        }

        void Awake()
        {
            if (Instance != null && Instance != this) { Destroy(gameObject); return; }
            Instance = this;
            SceneManager.sceneLoaded += OnSceneLoaded;
            Footprints.Stamped += OnStamped;
            CombatHook(true);
        }

        void OnDestroy()
        {
            SceneManager.sceneLoaded -= OnSceneLoaded;
            Footprints.Stamped -= OnStamped;
            CombatHook(false);
            StopBrowsing();
            if (transport != null) { transport.Dispose(); transport = null; }
            if (Instance == this) Instance = null;
        }

        void OnApplicationQuit() { if (transport != null) transport.Stop(); }

        static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
        static bool Flag(string n) => Array.IndexOf(Environment.GetCommandLineArgs(), n) >= 0;
        static int ParsePort(string s, int fallback) => int.TryParse(s, out int p) && p > 0 && p < 65536 ? p : fallback;

        static void SplitAddress(string address, out string host, out int port)
        {
            host = (address ?? "").Trim(); port = NetProtocol.DefaultPort;
            if (host.StartsWith("["))                       // [IPv6]:port
            {
                int close = host.IndexOf(']');
                if (close > 0)
                {
                    string rest = host.Substring(close + 1);
                    if (rest.StartsWith(":") && int.TryParse(rest.Substring(1), out int pp)) port = pp;
                    host = host.Substring(1, close - 1);
                    return;
                }
            }
            int colon = host.LastIndexOf(':');
            if (colon > 0 && host.IndexOf(':') == colon && int.TryParse(host.Substring(colon + 1), out int p)) { port = p; host = host.Substring(0, colon); }
        }

        static string BuildId => Application.buildGUID ?? "";

        // ============================================================ host

        /// <summary>Start hosting on UDP <paramref name="port"/>. The current world (or the next one started) is shared.</summary>
        public bool Host(int port = NetProtocol.DefaultPort)
        {
            Leave(false);
            StopBrowsing();
            var t = new LiteNetTransport();
            t.ConnectRequest = OnConnectRequest;
            t.DiscoveryAnswer = DiscoveryAnswer;
            t.Connected += OnConnected;
            t.Disconnected += OnDisconnected;
            t.Received += OnReceived;
            if (!t.StartHost(port))
            {
                t.Dispose();
                LastError = Status = $"can't listen on UDP port {port} (another host on this machine?)";
                Debug.LogWarning("[Net] " + Status);
                return false;
            }
            transport = t; role = Role.Host; Port = port; LastError = null;
            sessionId = (uint)UnityEngine.Random.Range(1, int.MaxValue);
            Chat.Clear();
            Status = $"hosting on UDP port {port}";
            Debug.Log($"[Net] {Status} as '{PlayerName}', protocol {NetProtocol.Version}, build '{BuildId}'");
            if (SceneManager.GetActiveScene().isLoaded) hostWorld = StartCoroutine(HostWorld(SceneManager.GetActiveScene()));
            return true;
        }

        string OnConnectRequest(IPEndPoint from, byte[] hello)
        {
            try
            {
                r.Set(hello, hello.Length);
                if (r.Str() != NetProtocol.HelloMagic) return "not a SimFlake client";
                int protocol = r.U16();
                if (protocol != NetProtocol.Version) return VersionRefusal(protocol);
                return null;
            }
            catch (FormatException) { return "bad hello"; }
        }

        byte[] HelloBytes()
        {
            w.Reset();
            w.Str(NetProtocol.HelloMagic); w.U16(NetProtocol.Version); w.Str(BuildId); w.Str(PlayerName);
            return w.ToArray();
        }

        byte[] DiscoveryAnswer()
        {
            w.Reset();
            w.U16(NetProtocol.Version); w.Str(BuildId); w.Str(PlayerName);
            w.Str(worldReady ? worldScene : ""); w.U8((byte)Mathf.Min(peers.Count + 1, 255)); w.U16(Port);
            w.U32(sessionId); w.Str(Updater.Current);       // v4+: older clients stop reading before these
            return w.ToArray();
        }

        IEnumerator HostWorld(Scene s)
        {
            worldReady = false;
            worldSeq = (worldSeq + 1) & 0xFFFF;
            foreach (var p in peers.Values) { p.Ready = false; DropOwn(p); }
            actorsHost.Clear();
            WorldReset();
            hostSky = null; skyState = -1;
            bool title = FindObjectOfType<TitleScreen>() != null;
            worldScene = title ? "" : s.name;
            if (!title) yield return WorldSettled();
            worldReady = !title;
            if (worldReady) { roverHost.Refresh(); roverHost.DebrisAdded.Clear(); HostWorldReady(); }
            Debug.Log($"[Net] host world {(title ? "(title screen)" : worldScene)} #{worldSeq}" +
                      (worldReady ? $", rover {(roverHost.Root != null ? roverHost.Root.name : "none")} ({roverHost.LinkCount} links)" : ""));
            foreach (var p in peers.Values) SendWelcome(p.Id);
            hostWorld = null;
        }

        /// <summary>A newly loaded world has settled: the title's rover swap and payload are done (PendingRoverSwap).</summary>
        static IEnumerator WorldSettled()
        {
            for (int i = 0; i < 3; i++) yield return null;
            for (int i = 0; i < 300 && FindObjectOfType<PendingRoverSwap>() != null; i++) yield return null;
            yield return null;
        }

        void SendWelcome(int peer)
        {
            var sky = worldReady ? FindObjectOfType<SkyEnvironment>() : null;
            w.Reset();
            w.U8(NetProtocol.Welcome);
            w.U16(worldSeq); w.Str(worldReady ? worldScene : "");
            w.I16(roverHost.Kind); w.U8((byte)roverHost.Config);
            w.U8(sky != null ? (byte)sky.timeOfDay : (byte)255); w.U8(sky != null ? (byte)sky.weather : (byte)255);
            w.Str(PlayerName);
            w.U16(peer);
            w.U8((byte)(SoilWorld.Instance != null ? (int)SoilWorld.Instance.quality : 255));
            w.Str(worldReady ? TaskSite.Current : "");          // which task of a world with several (TaskSite: the scene is shifted per task)
            transport.Send(peer, w.Data, w.Length, NetDelivery.Reliable);
        }

        void HostUpdate()
        {
            float now = Time.unscaledTime;
            ApplyRemotes();
            HostWorldUpdate();
            if (worldReady && now >= nextRefresh) { nextRefresh = now + 0.5f; HostRefresh(); }
            if (now >= nextPlayers) { nextPlayers = now + 2f; SendPlayers(); }
            if (quitWhenEmpty && hadClient && peers.Count == 0) { Debug.Log("[Net] last client left (--net-quit-when-empty)"); Application.Quit(0); quitWhenEmpty = false; }
        }

        void HostRefresh()
        {
            if (roverHost.Refresh())
            {
                Debug.Log($"[Net] rover layout #{roverHost.LayoutId}: {(roverHost.Root != null ? roverHost.Root.name : "none")}, {roverHost.LinkCount} links");
                roverHost.WriteLayout(w, worldSeq); SendToReady(NetDelivery.Reliable);
            }
            gone.Clear(); changed.Clear();
            actorsHost.Refresh(gone, changed);
            SendActorChanges();
            if (hostSky == null) hostSky = FindObjectOfType<SkyEnvironment>();
            int s = hostSky != null ? (int)hostSky.timeOfDay * 16 + (int)hostSky.weather : -1;
            if (s != skyState) { skyState = s; if (s >= 0) { WriteSky(); SendToReady(NetDelivery.Reliable); } }
            HostWorldRefresh();
        }

        void WriteSky()
        {
            w.Reset();
            w.U8(NetProtocol.Sky); w.U8((byte)hostSky.timeOfDay); w.U8((byte)hostSky.weather);
        }

        /// <summary>A client has loaded the world: give it everything (layout, sky, astronauts); snapshots follow.</summary>
        void SendFullState(int peer)
        {
            bool newLayout = roverHost.Refresh();
            roverHost.WriteLayout(w, worldSeq);
            if (newLayout) SendToReady(NetDelivery.Reliable);      // everyone needs a changed layout (this peer is ready already)
            else transport.Send(peer, w.Data, w.Length, NetDelivery.Reliable);
            if (hostSky == null) hostSky = FindObjectOfType<SkyEnvironment>();
            if (hostSky != null) { WriteSky(); transport.Send(peer, w.Data, w.Length, NetDelivery.Reliable); }
            gone.Clear(); changed.Clear();
            actorsHost.Refresh(gone, changed);    // the changes also go to the others
            SendActorChanges();
            foreach (var e in actorsHost.Entries)
                if (!changed.Contains(e) && e.Owner != peer) { NetActorsHost.WriteSpawn(w, worldSeq, e); transport.Send(peer, w.Data, w.Length, NetDelivery.Reliable); }
            SendWorldState(peer);
        }

        /// <summary>Despawns and spawns found by the last actorsHost.Refresh, to every ready client but the astronaut's own player.</summary>
        void SendActorChanges()
        {
            foreach (int id in gone) { NetActorsHost.WriteDespawn(w, worldSeq, id); SendToReady(NetDelivery.Reliable); }
            foreach (var e in changed) { NetActorsHost.WriteSpawn(w, worldSeq, e); SendToReady(NetDelivery.Reliable, e.Owner); }
        }

        /// <summary>Pose the clients' astronauts (each client's clock, interpolated like the host's own on a client).</summary>
        void ApplyRemotes()
        {
            foreach (var peer in peers.Values)
            {
                if (peer.Own.Count == 0) continue;
                double rt = peer.Clock.RenderTime;
                bool late = false;
                foreach (var p in peer.Own.Values) { p.Apply(rt); late |= p.Buffer.LastState == 1; }
                peer.Clock.Report(late);
            }
        }

        void DropOwn(Peer p)
        {
            foreach (var a in p.Own.Values) a.Destroy();     // actorsHost sees them gone at its next Refresh: despawn to the others
            p.Own.Clear();
            p.Clock.Reset();
        }

        void SendPlayers()
        {
            w.Reset();
            w.U8(NetProtocol.Players);
            w.U8((byte)Mathf.Min(peers.Count + 1, 255));
            w.Str(PlayerName); w.U8(0); w.I16(0);
            int n = 0;
            foreach (var p in peers.Values) { if (++n > 254) break; w.Str(p.Name); w.U8(1); w.I16(Mathf.Clamp(transport.RoundTripMs(p.Id), -1, 30000)); }
            foreach (var p in peers.Values) transport.Send(p.Id, w.Data, w.Length, NetDelivery.Reliable);
            Players.Clear();
            Players.Add((PlayerName, true, 0));
            foreach (var p in peers.Values) Players.Add((p.Name, false, transport.RoundTripMs(p.Id)));
        }

        void SendToReady(NetDelivery d, int except = -1)
        {
            foreach (var p in peers.Values)
                if (p.Ready && p.WorldSeq == worldSeq && p.Id != except) transport.Send(p.Id, w.Data, w.Length, d);
        }

        /// <summary>From <see cref="NetCapture"/>, after animation and IK: send the poses (at <see cref="NetProtocol.SnapshotHz"/>).</summary>
        internal void LateCapture()
        {
            if (role == Role.Client) { ClientCapture(); return; }
            if (role != Role.Host || !worldReady || transport == null) return;
            float now = Time.unscaledTime, step = 1f / NetProtocol.SnapshotHz;
            if (now < nextSnap) return;
            nextSnap = Mathf.Max(nextSnap + step, now - step);
            bool any = false;
            foreach (var p in peers.Values) any |= p.Ready && p.WorldSeq == worldSeq;
            double t = NetClock.FrameNow, tp = NetClock.PhysicsNow;       // when people, and when physical things, are where they are now
            SnapshotSent?.Invoke(t);
            if (!any) return;
            if (roverHost.WriteSnap(w, worldSeq, tp)) SendSnap();
            foreach (var e in actorsHost.Entries)
                if (NetActorsHost.WriteSnap(w, NetProtocol.ActorSnap, worldSeq, t, e)) SendSnap(e.Owner);
            HostLimpPoses(t);
            HostWorldCapture(t, tp);
        }

        void SendSnap(int except = -1)
        {
            if (w.Length > transport.MaxUnreliable)
            {
                if (!warnedBig) Debug.LogWarning($"[Net] snapshot of {w.Length} bytes is over the {transport.MaxUnreliable}-byte packet limit: not sent");
                warnedBig = true;
                return;
            }
            if (role == Role.Host) SendToReady(NetDelivery.Unreliable, except);
            else transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Unreliable);
        }

        // ============================================================ client

        /// <summary>Join the host at <paramref name="address"/> ("host" or "host:port"). The client loads whatever world the host is in.</summary>
        public bool Join(string address)
        {
            Leave(false);
            StopBrowsing();
            SplitAddress(address, out string host, out int port);
            var t = new LiteNetTransport();
            t.Connected += OnConnected;
            t.Disconnected += OnDisconnected;
            t.Received += OnReceived;
            if (string.IsNullOrEmpty(host) || !t.StartClient(host, port, HelloBytes()))
            {
                t.Dispose();
                LastError = Status = $"can't reach '{address}'";
                Debug.LogWarning("[Net] " + Status);
                return false;
            }
            transport = t; role = Role.Client; HostAddress = $"{host}:{port}"; LastError = null;
            Chat.Clear();
            Status = $"connecting to {HostAddress}...";
            SimFlake.Ros.RosConnection.SetOffline(true);      // the host is the one that talks to ROS
            Debug.Log($"[Net] joining {HostAddress} as '{PlayerName}'");
            return true;
        }

        void ClientWelcome()
        {
            int seq = r.U16(); string scene = r.Str(); int kind = r.I16(), config = r.U8(), tod = r.U8(), weather = r.U8();
            HostName = r.Str();
            myPeerId = r.U16();
            int soilQ = r.U8();
            string task = r.Str();
            if (scene == "")
            {
                Status = $"connected to {HostName}: waiting for the host to start a world";
                // the host went back to the title: so do we (our world was the host's)
                if (clientSeq != -1 && seq != clientSeq)
                {
                    clientSeq = seq; clientReady = false; swapping = false; loadingScene = null;
                    ClearPuppets(); rover.Buffer.Clear(); clock.Reset(); ownActors.Clear(); OwnAstronaut = null; WorldReset();
                    Physics.simulationMode = SimulationMode.FixedUpdate;
                    if (FindObjectOfType<TitleScreen>() == null && SceneManager.sceneCountInBuildSettings > 0) SceneManager.LoadScene(0);
                }
                return;
            }
            if (seq == clientSeq) return;
            if (!Application.CanStreamedLevelBeLoaded(scene))
            {
                pendingLeave = $"the host is in world '{scene}', which this build doesn't have: use the same SimFlake version";
                return;
            }
            clientSeq = seq; clientReady = false; swapping = false;
            ClearPuppets();
            ownActors.Clear(); OwnAstronaut = null;
            WorldReset();
            if (soilQ < 5) SoilWorld.PendingQuality = (SoilQuality)soilQ;     // the soil grids must match (tiles)
            TaskSite.Pending = task != "" ? task : null;                        // same task = same shift: positions in snapshots match
            rover.Buffer.Clear();
            clock.Reset();
            Physics.simulationMode = SimulationMode.Script;      // nothing simulates here: every pose comes from the host
            TitleScreen.PendingRover = kind;
            TitleScreen.PendingConfig = config;
            if (tod < 4) SkyEnvironment.Pending = (SkyEnvironment.TimeOfDay)tod;
            loadingScene = scene;
            Status = $"loading {scene} (host {HostName})";
            Debug.Log($"[Net] host {HostName} is in {scene} #{seq}: loading it");
            if (SimMenu.Instance != null) SimMenu.Instance.NetLoadWorld(scene);
            else SceneManager.LoadScene(scene);
        }

        IEnumerator ClientWorld()
        {
            yield return WorldSettled();
            if (role != Role.Client) yield break;
            // the world's own astronauts are the host's to show: they come back as puppets
            foreach (var a in FindObjectsOfType<Actor>()) a.gameObject.SetActive(false);
            NetPuppetTag.Freeze(NetRover.FindRoot());
            ClientWorldReady();
            clientReady = true;
            Status = $"in {loadingScene} with {HostName}";
            w.Reset(); w.U8(NetProtocol.Ready); w.U16(clientSeq);
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
            Debug.Log($"[Net] ready in {loadingScene} #{clientSeq}");
            // our own astronaut: simulated here against the frozen world, sent to the host (OwnSpawn at the next refresh)
            OwnAstronaut = SpawnOwnAstronaut();
            nextOwnRefresh = 0;
            if (OwnAstronaut != null && SimMenu.Instance != null && (!Application.isBatchMode || Flag("--net-test-menu"))) SimMenu.Instance.NetControl(OwnAstronaut);
        }

        /// <summary>This client's astronaut (its saved look, the player's name), next to the rover's right side; each
        /// client a little further back so they don't start inside each other.</summary>
        Actor SpawnOwnAstronaut()
        {
            var prefab = Resources.Load<GameObject>("Actors/Astronaut");
            if (prefab == null) { Debug.LogWarning("[Net] no astronaut prefab: spectating only"); return null; }
            var rootGo = NetRover.FindRoot();
            var body = rootGo != null ? RoverSwap.Body(rootGo) : null;
            Vector3 p, fwd;
            if (body != null)
            {
                fwd = Vector3.ProjectOnPlane(body.forward, Vector3.up).normalized;
                Vector3 right = Vector3.Cross(Vector3.up, fwd);
                p = body.position + right * 3.5f - fwd * (1.5f * (Mathf.Max(0, myPeerId) % 8));
            }
            else
            {
                var cam = Camera.main;
                fwd = cam != null ? Vector3.ProjectOnPlane(cam.transform.forward, Vector3.up).normalized : Vector3.forward;
                p = (cam != null ? cam.transform.position : Vector3.zero) + fwd * 3f;
            }
            if (fwd.sqrMagnitude < 1e-4f) fwd = Vector3.forward;
            if (Physics.Raycast(p + Vector3.up * 50f, Vector3.down, out var hit, 200f, ~0, QueryTriggerInteraction.Ignore)) p.y = hit.point.y + 0.05f;
            var go = Instantiate(prefab, p, Quaternion.LookRotation(fwd));
            go.name = "Astronaut (you)";
            var a = go.GetComponent<Actor>();
            if (a != null) a.displayName = PlayerName;
            Debug.Log($"[Net] your astronaut '{PlayerName}' at {p:F1}");
            return a;
        }

        void ClientCapture()
        {
            if (!clientReady || transport == null || hostPeer < 0) return;
            float now = Time.unscaledTime, step = 1f / NetProtocol.SnapshotHz;
            if (now < nextOwnSnap) return;
            nextOwnSnap = Mathf.Max(nextOwnSnap + step, now - step);
            double t = NetClock.FrameNow;
            foreach (var e in ownActors.Entries)
                if (NetActorsHost.WriteSnap(w, NetProtocol.OwnSnap, clientSeq, t, e)) SendSnap();
        }

        void ClientOwnRefresh()
        {
            if (YouAreDead) return;                     // nothing of ours goes out any more (no respawn)
            gone.Clear(); changed.Clear();
            ownActors.Refresh(gone, changed);
            foreach (int id in gone) { NetActorsHost.WriteDespawn(w, clientSeq, id, NetProtocol.OwnDespawn); transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable); }
            foreach (var e in changed)
            {
                NetActorsHost.WriteOwnSpawn(w, clientSeq, e); transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
                Debug.Log($"[Net] sent your astronaut '{e.Actor.displayName}' ({e.Bones.Length} bones) to the host");
            }
        }

        IEnumerator ClientSwapRover()
        {
            swapping = true;
            // loop: a layout that came in during the swap may want yet another rover
            for (int tries = 0; tries < 3 && rover.NeedsSwap(out var local); tries++)
            {
                if (NetRoverPuppet.SetArticulations(local, true) > 0) yield return null;
                if (rover.Kind >= 0 && NetRover.KindOf(local) != rover.Kind)
                {
                    var n = RoverSwap.Swap(local, rover.Kind);
                    if (n != null) local = n;
                    yield return null;
                }
                var payload = local != null ? local.GetComponent<RoverPayload>() : null;
                if (payload != null && (int)payload.configuration != rover.Config)
                {
                    payload.Apply((RoverPayload.Configuration)rover.Config);
                    yield return null;
                }
                yield return null;
                if (SimMenu.Instance != null) SimMenu.Instance.RoverReplaced();
            }
            rover.Resolve();
            soundClient.Rebuild(RoverRoot);
            swapping = false;
        }

        void ClientUpdate()
        {
            if (!clientReady) return;
            double rt = clock.RenderTime;
            if (!swapping) { rover.Apply(rt); clock.Report(rover.Buffer.LastState == 1); }
            foreach (var p in puppets.Values) p.Apply(rt);
            ClientWorldUpdate(rt);
            // our astronaut walks against the rover where it is shown: move its colliders there before it moves (Update order 50)
            Physics.SyncTransforms();
            if (Time.unscaledTime >= nextOwnRefresh) { nextOwnRefresh = Time.unscaledTime + 0.5f; ClientOwnRefresh(); }
            if (Time.unscaledTime > nextFreeze)
            {
                nextFreeze = Time.unscaledTime + 2f;
                if (!swapping) NetPuppetTag.Freeze(rover.Root);      // sound emitters and the like are added after Awake
            }
        }

        void ClearPuppets()
        {
            foreach (var p in puppets.Values) p.Destroy();
            puppets.Clear();
        }

        // ============================================================ events

        void OnConnected(int peer, byte[] hello)
        {
            if (role == Role.Host)
            {
                string name = "player", build = "";
                try { r.Set(hello, hello.Length); r.Str(); r.U16(); build = r.Str(); name = r.Str(); } catch (FormatException) { }
                peers[peer] = new Peer { Id = peer, Name = name, Build = build };
                LinkOpen(peer);
                hadClient = true;
                if (build != BuildId) Debug.LogWarning($"[Net] {name} runs another build ('{build}' vs '{BuildId}'): fine if it is the same commit");
                Debug.Log($"[Net] {name} joined ({peers.Count} client{(peers.Count == 1 ? "" : "s")})");
                SimMenu.NetToast($"{name.ToUpperInvariant()} JOINED");
                SendWelcome(peer);
                SendChatHistory(peer);
                Notice($"{name} joined");
                nextPlayers = 0;
            }
            else
            {
                hostPeer = peer; joined = true;
                LinkOpen(peer);
                Status = $"connected to {HostAddress}, waiting for the world";
                Debug.Log("[Net] connected to " + HostAddress);
            }
        }

        void OnDisconnected(int peer, string reason)
        {
            var link = LinkClose(peer, reason);
            if (role == Role.Host)
            {
                if (peers.TryGetValue(peer, out var p))
                {
                    Debug.Log($"[Net] {p.Name} left ({reason})");
                    SimMenu.NetToast($"{p.Name.ToUpperInvariant()} {(p.Kicked ? "REMOVED" : "LEFT")}");
                    DropPeerWorld(p);
                    DropOwn(p);
                }
                peers.Remove(peer);
                if (p != null && !p.Kicked) Notice($"{p.Name} left");
                nextPlayers = 0;
            }
            else if (!joined) pendingLeave = $"couldn't join {HostAddress}: {reason}";
            else if (reason == "Timeout" && link != null)
                pendingLeave = $"disconnected from {HostAddress}: nothing came from the host for {link.SilenceNow:0} s, a network problem " +
                               $"(before it: loss {Pct(link.LossIn)} in / {Pct(link.LossOut)} out, worst {link.LossWorst:0.#} %; " +
                               "see the [Net] link lines in Player.log)";
            else pendingLeave = $"disconnected from {HostAddress}: {reason}";
        }

        void OnReceived(int peer, byte[] data, int length)
        {
            if (length < 1) return;
            r.Set(data, length);
            try
            {
                byte id = r.U8();
                if (id == NetProtocol.LinkReport) { LinkReceive(peer); return; }
                if (role == Role.Host) HostReceive(peer, id);
                else if (role == Role.Client && peer == hostPeer) ClientReceive(id);
            }
            catch (FormatException e) { Debug.LogWarning($"[Net] bad message {data[0]} ({length} bytes): {e.Message}"); }
        }

        void HostReceive(int peer, byte id)
        {
            if (!peers.TryGetValue(peer, out var p)) return;
            if (HostLobbyReceive(p, id)) return;
            if (id == NetProtocol.Ready)
            {
                int seq = r.U16();
                if (seq != worldSeq || !worldReady) return;     // an old world's: its Welcome for the current one is on the way
                p.Ready = true; p.WorldSeq = seq;
                SendFullState(peer);
                Debug.Log($"[Net] {p.Name} is in {worldScene}");
                return;
            }
            if (!p.Ready || p.WorldSeq != worldSeq) return;
            if (HostWorldReceive(p, id)) return;
            switch (id)
            {
                case NetProtocol.OwnSpawn:
                {
                    if (r.U16() != worldSeq) return;
                    int own = r.U16();
                    bool isNew = !p.Own.TryGetValue(own, out var a);
                    if (isNew) p.Own[own] = a = new NetActorPuppet(own, forHost: true);
                    a.Spawn(r);
                    actorsHost.AddRemote(a, p.Id);
                    nextRefresh = 0;                                  // relay the spawn now
                    Debug.Log($"[Net] {p.Name}'s astronaut '{a.Name}' {(isNew ? "joined" : "changed")}" +
                              (a.RosPrefix != null ? $", suit camera on {a.RosPrefix}/camera/..." : "") +
                              (a.MissingBones > 0 ? $", {a.MissingBones} bones not found" : ""));
                    return;
                }
                case NetProtocol.OwnDespawn:
                {
                    if (r.U16() != worldSeq) return;
                    int own = r.U16();
                    if (p.Own.TryGetValue(own, out var a)) { a.Destroy(); p.Own.Remove(own); }
                    return;
                }
                case NetProtocol.OwnSnap:
                {
                    if (r.U16() != worldSeq) return;
                    int own = r.U16(), layout = r.U8(); double t = r.F64();
                    p.Clock.Sample(t);
                    if (p.Own.TryGetValue(own, out var a)) a.ReadSnap(r, layout, t);
                    return;
                }
            }
        }

        void ClientReceive(byte id)
        {
            switch (id)
            {
                case NetProtocol.Welcome: ClientWelcome(); return;
                case NetProtocol.ChatLine: ClientLobbyReceive(id); return;
                case NetProtocol.Players:
                {
                    int n = r.U8();
                    Players.Clear();
                    for (int i = 0; i < n; i++) { string name = r.Str(); bool host = r.U8() == 0; Players.Add((name, host, r.I16())); }
                    return;
                }
            }
            if (ClientWorldReceive(id)) return;
            if (!clientReady) return;
            switch (id)
            {
                case NetProtocol.RoverLayout:
                {
                    if (r.U16() != clientSeq) return;
                    rover.SetLayout(r);
                    if (swapping) return;                               // the running swap resolves the newest layout when done
                    if (rover.NeedsSwap(out _)) StartCoroutine(ClientSwapRover());
                    else { rover.Resolve(); soundClient.Rebuild(RoverRoot); }
                    return;
                }
                case NetProtocol.Sky:
                {
                    int tod = r.U8(), weather = r.U8();
                    var sky = FindObjectOfType<SkyEnvironment>();
                    if (sky != null && (tod != (int)sky.timeOfDay || weather != (int)sky.weather))
                        sky.Blend((SkyEnvironment.TimeOfDay)tod, (SkyEnvironment.Weather)weather, 1.2f);
                    return;
                }
                case NetProtocol.ActorSpawn:
                {
                    if (r.U16() != clientSeq) return;
                    int aid = r.U16(), owner = r.U16(), flags = r.U8();
                    if (owner == myPeerId) return;                      // ours (the host doesn't send these)
                    if (!puppets.TryGetValue(aid, out var p)) puppets[aid] = p = new NetActorPuppet(aid);
                    p.SpawnFlags(flags);
                    p.Spawn(r);
                    Debug.Log($"[Net] astronaut #{aid} '{p.Name}': {(p.Go != null ? p.Go.name : "not built")}" +
                              (p.MissingBones > 0 ? $", {p.MissingBones} bones not found" : ""));
                    return;
                }
                case NetProtocol.ActorDespawn:
                {
                    if (r.U16() != clientSeq) return;
                    int aid = r.U16();
                    if (puppets.TryGetValue(aid, out var p)) { p.Destroy(); puppets.Remove(aid); }
                    return;
                }
                case NetProtocol.RoverSnap:
                {
                    if (r.U16() != clientSeq) return;
                    int layout = r.U16(); double t = r.F64();
                    clock.Sample(t);
                    rover.ReadSnap(r, layout, t);
                    return;
                }
                case NetProtocol.ActorSnap:
                {
                    if (r.U16() != clientSeq) return;
                    int aid = r.U16(), layout = r.U8(); double t = r.F64();
                    clock.Sample(t);
                    if (puppets.TryGetValue(aid, out var p)) p.ReadSnap(r, layout, t);
                    return;
                }
            }
        }

        void OnSceneLoaded(Scene s, LoadSceneMode mode)
        {
            if (mode != LoadSceneMode.Single) return;
            if (role == Role.Host)
            {
                if (hostWorld != null) StopCoroutine(hostWorld);
                hostWorld = StartCoroutine(HostWorld(s));
            }
            else if (role == Role.Client && loadingScene != null && s.name == loadingScene) StartCoroutine(ClientWorld());
        }

        // ============================================================ every frame

        void Update()
        {
            if (browser != null)
            {
                browser.Poll();
                if (Time.unscaledTime > browseUntil) StopBrowsing();
                else if (Time.unscaledTime > nextBrowse) { nextBrowse = Time.unscaledTime + 2f; browser.Discover(NetProtocol.DefaultPort); }
            }
            Discovered.RemoveAll(f => Time.unscaledTime - f.Seen > 6f);
            if (transport == null) return;
            transport.Poll();
            if (pendingLeave != null)
            {
                string why = pendingLeave; pendingLeave = null;
                Debug.Log("[Net] " + why);
                LastError = why;
                SimMenu.NetToast(why.ToUpperInvariant());
                Leave(true);
                Status = why;
                return;
            }
            LinkUpdate();
            if (role == Role.Host) HostUpdate();
            else if (role == Role.Client) ClientUpdate();
        }

        /// <summary>End the session. A client goes back to the title screen (its world was the host's) when <paramref name="toTitle"/>.</summary>
        public void Leave(bool toTitle = true)
        {
            var was = role;
            LinkCloseAll("left");
            if (transport != null) { transport.Stop(); transport.Dispose(); transport = null; }
            role = Role.Off;
            foreach (var p in peers.Values) { DropPeerWorld(p); DropOwn(p); }
            WorldReset();
            peers.Clear(); actorsHost.Clear(); worldReady = false; hadClient = false;
            ownActors.Clear(); OwnAstronaut = null; myPeerId = -1;
            if (hostWorld != null) { StopCoroutine(hostWorld); hostWorld = null; }
            ClearPuppets();
            rover.Buffer.Clear();
            Players.Clear();
            hostPeer = -1; joined = false; clientReady = false; clientSeq = -1; loadingScene = null; swapping = false;
            Status = "";
            if (was == Role.Client)
            {
                Physics.simulationMode = SimulationMode.FixedUpdate;
                SimFlake.Ros.RosConnection.SetOffline(false);
                if (toTitle && FindObjectOfType<TitleScreen>() == null && SceneManager.sceneCountInBuildSettings > 0) SceneManager.LoadScene(0);
            }
            if (was != Role.Off) Debug.Log($"[Net] left ({was})");
        }

        // ============================================================ LAN browsing

        /// <summary>Look for hosts on the local networks (a query every 2 s). Call it every frame a host list is shown:
        /// browsing stops 3 s after the last call, or when a session starts.</summary>
        public void Browse()
        {
            browseUntil = Time.unscaledTime + 3f;
            if (role != Role.Off || browser != null) return;
            var t = new LiteNetTransport();
            t.Discovered += OnDiscovered;
            browser = t;
            nextBrowse = 0;
        }

        public void StopBrowsing()
        {
            if (browser == null) return;
            browser.Dispose();
            browser = null;
        }

        public bool Browsing => browser != null;

        void OnDiscovered(IPEndPoint from, byte[] answer)
        {
            try
            {
                var rd = new NetReader(answer, answer.Length);
                var f = new Found { Protocol = rd.U16(), Build = rd.Str(), Host = rd.Str(), World = rd.Str(), Players = rd.U8(), Port = rd.U16(), Seen = Time.unscaledTime };
                if (rd.Remaining >= 4) { f.Session = rd.U32(); if (rd.Remaining > 0) f.Version = rd.Str(); }
                AddFound(f, from.Address);
            }
            catch (FormatException) { }
        }

        /// <summary>This machine's IPv4 addresses others can join (ZeroTier ones marked). Loopback and container / VM bridges
        /// (docker*, br-*, veth*, virbr*) are left out. ZeroTier interfaces report their state as Unknown, not Up: only Down is skipped.</summary>
        public static List<string> LocalAddresses()
        {
            var list = new List<string>();
            try
            {
                foreach (var nic in System.Net.NetworkInformation.NetworkInterface.GetAllNetworkInterfaces())
                {
                    if (nic.OperationalStatus == System.Net.NetworkInformation.OperationalStatus.Down) continue;
                    string n = nic.Name ?? "";
                    if (n.StartsWith("docker") || n.StartsWith("br-") || n.StartsWith("veth") || n.StartsWith("virbr")) continue;
                    foreach (var ua in nic.GetIPProperties().UnicastAddresses)
                        if (ua.Address.AddressFamily == System.Net.Sockets.AddressFamily.InterNetwork && !IPAddress.IsLoopback(ua.Address))
                            list.Add(ua.Address + (n.StartsWith("zt") ? " (ZeroTier)" : ""));
                }
            }
            catch (Exception) { }
            return list;
        }
    }
}
