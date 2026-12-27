using System;
using System.Collections;
using System.Globalization;
using System.IO;
using System.Text;
using SimFlake.Net;
using UnityEngine;

/// <summary>
/// Multiplayer test (see <c>claude/multiplayer.md</c>, "Testing"). Host side:
/// <c>--net-host --world UrcAutonomySite --net-test-drive 1 --net-test-log host.csv --net-quit-when-empty</c> drives the rover
/// in a gentle curve and logs the true rover body and astronaut positions at every snapshot. Client side:
/// <c>--net-join addr --net-test dir [--net-test-seconds 15]</c> waits until it is in the host's world, logs what it shows
/// (host time it is showing, rover body, first astronaut) every frame to <c>dir/client.csv</c>, checks snapshot rates, link and
/// bone mapping and how often it had to hold instead of interpolate, takes pictures if it has graphics, then leaves
/// (exit 0 = PASS). <c>tools/net_compare.py host.csv dir/client.csv</c> then gives the position error of what was shown.
/// Phase 2: <c>--net-test-walk</c> makes the client's own astronaut walk a circle holding the sign raised (tag 7) and logs it
/// (<c>dir/own.csv</c>, client clock); the host log then has the client's astronaut as the host shows it (<c>--own dir/own.csv</c>
/// for net_compare.py). <c>--net-test-astronauts N</c>: the client must see N astronauts (a second client sees the first's).
/// <c>--net-test-host-shots dir</c> (host with graphics): pictures of a client's astronaut as the host sees it, through the
/// rover's camera and through that astronaut's suit camera.
/// </summary>
public class NetTestRunner : MonoBehaviour
{
    static readonly CultureInfo IC = CultureInfo.InvariantCulture;
    string dir, hostLog;
    float drive = -1;
    StreamWriter hostCsv;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Create()
    {
        string d = Arg("--net-test"), log = Arg("--net-test-log"), drv = Arg("--net-test-drive");
        bool discover = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-discover") >= 0;
        if (d == null && log == null && drv == null && !discover) return;
        var go = new GameObject("Net Test");
        DontDestroyOnLoad(go);
        var t = go.AddComponent<NetTestRunner>();
        t.dir = d; t.hostLog = log;
        if (drv != null && float.TryParse(drv, NumberStyles.Float, IC, out float v)) t.drive = v;
        if (float.TryParse(Arg("--net-test-swap"), NumberStyles.Float, IC, out float sw)) t.swapAt = sw;
        t.worldAfter = Arg("--net-test-world");
        t.discover = discover;
        t.walk = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-test-walk") >= 0;
        t.chase = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-test-chase") >= 0;
        if (int.TryParse(Arg("--net-test-astronauts"), out int na)) t.expectAstronauts = na;
        t.hostShots = Arg("--net-test-host-shots");
        t.props = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-test-props") >= 0;
        t.clientDrive = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-test-client-drive") >= 0;
        t.expectDrive = Arg("--net-test-expect-drive");
        if (float.TryParse(Arg("--net-test-break"), NumberStyles.Float, IC, out float br)) t.breakAt = br;
        if (float.TryParse(Arg("--net-test-kick"), NumberStyles.Float, IC, out float kk)) t.kickAt = kk;
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "--net-test-mute") >= 0) AudioListener.volume = 0;   // sound runs, nobody hears it
        if (float.TryParse(Arg("--net-test-traffic"), NumberStyles.Float, IC, out float tp)) t.trafficPeriod = tp;
        // phase 4
        t.say = Arg("--net-test-chat");
        t.expectChat = Arg("--net-test-expect-chat");
        t.expectKick = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-test-expect-kick") >= 0;
        var kp = Arg("--net-test-kick-player");
        if (kp != null && kp.LastIndexOf(':') > 0 && float.TryParse(kp.Substring(kp.LastIndexOf(':') + 1), NumberStyles.Float, IC, out float ka))
        { t.kickName = kp.Substring(0, kp.LastIndexOf(':')); t.kickAfter = ka; }
        NetSession.ChatAdded += t.OnChat;
        // phase 5
        t.gun = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-test-gun") >= 0;
        t.expectDeath = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-test-expect-death") >= 0;
        t.hostName = Arg("--net-test-host-name") ?? "Rowan";
        t.hostControl = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-test-control") >= 0;
        t.limpTest = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-test-limp") >= 0;
        t.soilFrom = Arg("--net-test-soil");
    }

    // ragdoll (K): client --net-test-limp; the host logs how its puppets of limp players lie
    bool limpTest;
    readonly System.Collections.Generic.Dictionary<NetActorPuppet, (bool limp, float since, bool logged)> hostLimp =
        new System.Collections.Generic.Dictionary<NetActorPuppet, (bool, float, bool)>();

    /// <summary>Host: 2.5 s after a player goes limp (or gets up) log how high its puppet's hips are (the host's ragdoll, then
    /// the client's getting up through the snapshots).</summary>
    void HostLimpTick()
    {
        foreach (var (player, p, _) in NetSession.Instance.RemoteAstronauts)
        {
            if (p.Go == null || p.Dead) continue;
            if (!hostLimp.TryGetValue(p, out var st) || st.limp != p.Limp) st = (p.Limp, Time.realtimeSinceStartup, false);
            if (!st.logged && Time.realtimeSinceStartup - st.since > (p.Limp ? 2.5f : 4f) && hostLimp.ContainsKey(p))
            {
                st.logged = true;
                bool lying = Lying(p.Go, out float hh);
                Debug.Log($"[NetTest] host: {player}'s astronaut {(p.Limp ? "limp" : "not limp")}, hips {hh:0.00} m above the ground ({(lying ? "lying" : "up")})");
            }
            hostLimp[p] = st;
        }
    }

    /// <summary>Client --net-test-limp: go limp (the host's ragdoll must lay our astronaut down here), get up (it must stand
    /// and walk again).</summary>
    IEnumerator LimpTest(NetSession net, bool[] result)
    {
        result[0] = false;
        var me = net.OwnAstronaut as AstronautController;
        if (me == null) { Debug.Log("[NetTest] limp: no own astronaut"); yield break; }
        me.scripted = true; me.scriptMove = Vector2.zero;
        yield return new WaitForSecondsRealtime(1f);
        bool went = me.GoLimp();
        float t0 = Time.realtimeSinceStartup, hh = 0; bool lying = false;
        while (went && Time.realtimeSinceStartup - t0 < 5f) { if (Time.realtimeSinceStartup - t0 > 1.5f && (lying = Lying(me.gameObject, out hh))) break; yield return null; }
        Lying(me.gameObject, out hh);
        Debug.Log($"[NetTest] limp: went limp {went}; lies {(lying ? "yes" : "NO")} (hips {hh:0.00} m) {Time.realtimeSinceStartup - t0:0.0} s later");
        yield return new WaitForSecondsRealtime(2.5f);       // the host logs its puppet lying
        me.GetUp();
        t0 = Time.realtimeSinceStartup;
        while (me.IsLimp && Time.realtimeSinceStartup - t0 < 8f) yield return null;
        bool up = !me.IsLimp;
        yield return new WaitForSecondsRealtime(0.5f);
        bool stillLying = Lying(me.gameObject, out float hh2);
        Debug.Log($"[NetTest] limp: got up {(up ? "yes" : "NO")} in {Time.realtimeSinceStartup - t0:0.0} s ({(me.GetUpFaceUp ? "from the back" : "face down")}), hips {hh2:0.00} m");
        Vector3 p0 = me.transform.position;
        me.scriptMove = new Vector2(0, 1);
        yield return new WaitForSecondsRealtime(1f);
        me.scriptMove = Vector2.zero;
        float walked = Vector3.ProjectOnPlane(me.transform.position - p0, Vector3.up).magnitude;
        Debug.Log($"[NetTest] limp: walked {walked:0.00} m in 1 s after");
        yield return new WaitForSecondsRealtime(4.5f);       // the host logs its puppet standing
        result[0] = went && lying && up && !stillLying && hh2 > 0.75f && walked > 0.5f;
        Debug.Log($"[NetTest] limp: {(result[0] ? "PASS" : "FAIL")}");
    }

    // phase 5: weapons, health, death
    bool gun, expectDeath, hostControl, hostControlled, hostViewChecked;
    string hostName;

    // phase 4: chat and kick
    string say, expectChat, kickName;
    bool expectKick, said, heardChat, hostLobbyShot;
    float kickAfter = -1, kickSeen = -1, sayAt = -1;

    void OnChat(NetSession.ChatEntry e)
    {
        if (expectChat != null && !e.Notice && e.Name != NetSession.PlayerName && e.Text.Contains(expectChat))
        {
            heardChat = true;
            Debug.Log($"[NetTest] chat: heard '{e.Text}' from {e.Name}");
        }
    }

    void OnDestroy() { NetSession.ChatAdded -= OnChat; }

    /// <summary>Host, windowed, <c>--net-test-control</c>: play its own astronaut once a player is in; when it dies, the death
    /// view must follow its body down (host_death_view_*.jpg in the --net-test-log folder).</summary>
    void HostControlTick()
    {
        var net = NetSession.Instance;
        AstronautController mine = null;
        foreach (var a in Actor.All) if (a is AstronautController ac) { mine = ac; break; }
        if (mine == null) return;
        if (!hostControlled && net.ClientCount > 0 && !mine.Dead) { hostControlled = true; SimMenu.Instance.NetControl(mine); Debug.Log("[NetTest] host plays its astronaut"); }
        if (hostControlled && mine.Dead && !hostViewChecked)
        {
            hostViewChecked = true;
            dir = Path.GetDirectoryName(Path.GetFullPath(hostLog));
            StartCoroutine(HostView());
        }
    }

    IEnumerator HostView()
    {
        var res = new bool[1];
        yield return DeathViewCheck("host_death", res);
        Debug.Log($"[NetTest] host death view: {(res[0] ? "PASS" : "FAIL")}");
    }

    /// <summary>Host or client: say <c>--net-test-chat</c> once (a client 2 s after it is in the world, the host 4 s after the
    /// first player joined); host: kick <c>--net-test-kick-player name:seconds</c> that long after they joined.</summary>
    void LobbyTick()
    {
        var net = NetSession.Instance;
        if (net == null) return;
        bool ready = NetSession.IsHost ? net.ClientCount > 0 : net.ClientReady;
        if (say != null && !said && ready)
        {
            if (sayAt < 0) sayAt = Time.realtimeSinceStartup + (NetSession.IsHost ? 4f : 2f);
            else if (Time.realtimeSinceStartup > sayAt) { said = true; net.Say(say); Debug.Log($"[NetTest] said '{say}'"); }
        }
        // host with --net-test-host-shots: its chat line and NETWORK tab (players with KICK, downloads) 3 s after it spoke
        if (said && !hostLobbyShot && NetSession.IsHost && hostShots != null && !Application.isBatchMode && SimMenu.Instance != null && Time.realtimeSinceStartup > sayAt + 3f)
        {
            hostLobbyShot = true;
            Directory.CreateDirectory(hostShots);
            StartCoroutine(SimMenu.Instance.NetLobbyShots(hostShots));
        }
        if (kickName != null && NetSession.IsHost)
        {
            foreach (var (id, name, _) in net.Clients)
            {
                if (name != kickName) continue;
                if (kickSeen < 0) kickSeen = Time.realtimeSinceStartup;
                else if (Time.realtimeSinceStartup - kickSeen > kickAfter) { Debug.Log($"[NetTest] host kicks {name}"); net.Kick(id); kickName = null; }
                break;
            }
        }
    }

    // bandwidth: every trafficPeriod s, the traffic of the last period by message id and on the wire
    float trafficPeriod = -1, trafficAt = -1;
    NetTraffic trafficBefore;
    (long bs, long br, long ps, long pr) wireBefore;

    void TrafficTick()
    {
        var net = NetSession.Instance;
        var tr = net != null ? net.Traffic : null;
        if (tr == null || (NetSession.IsHost ? net.ClientCount == 0 : !net.ClientReady)) { trafficAt = -1; return; }
        float now = Time.realtimeSinceStartup;
        if (trafficAt < 0) { trafficAt = now; trafficBefore = tr.Copy(); wireBefore = net.Wire; return; }
        float dt = now - trafficAt;
        if (dt < trafficPeriod) return;
        var w = net.Wire;
        double bs = (w.bytesSent - wireBefore.bs) / dt, br = (w.bytesReceived - wireBefore.br) / dt;
        double ps = (w.packetsSent - wireBefore.ps) / dt, pr = (w.packetsReceived - wireBefore.pr) / dt;
        Debug.Log($"[NetTest] traffic over {dt:0.0} s as {(NetSession.IsHost ? $"host with {net.ClientCount} client(s)" : "client")}, " +
                  $"{net.ActorCount} astronaut(s):\n{tr.Report(trafficBefore, dt)}" +
                  $"  wire (LiteNetLib)   sent {bs,9:0} B/s ({ps:0}/s packets)  received {br,9:0} B/s ({pr:0}/s packets)\n" +
                  $"  + IP/UDP 28 B/pkt   sent {bs + 28 * ps,9:0} B/s                received {br + 28 * pr,9:0} B/s");
        trafficAt = now; trafficBefore = tr.Copy(); wireBefore = w;
    }

    // phase 3
    bool props, clientDrive;
    string expectDrive;
    float breakAt = -1, nextStatus, kickAt = -1, kickedAt = -1;
    readonly System.Collections.Generic.List<(long cell, int index, Transform t)> kicked = new System.Collections.Generic.List<(long, int, Transform)>();

    bool walk, chase;
    int expectAstronauts = -1;
    string hostShots;
    float remoteSince = -1;

    bool discover;
    float swapAt = -1, hostStart = -1;
    string worldAfter;

    /// <summary><c>--net-discover</c>: look for hosts on the local networks for 6 s, log them, exit 0 if any answered.</summary>
    IEnumerator Discover()
    {
        var s = NetSession.Ensure();
        for (float t0 = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t0 < 6f;) { s.Browse(); yield return null; }
        foreach (var f in s.Discovered)
            Debug.Log($"[NetTest] found host '{f.Host}' at {f.Address}:{f.Port} ({f.Kind}), world '{f.World}', {f.Players} in, protocol {f.Protocol}, " +
                      $"session {f.Session:X8}, version {f.Version}; answered from {string.Join(", ", f.Via.ConvertAll(v => $"{v.addr} ({v.kind})"))}");
        Debug.Log($"[NetTest] discovery: {s.Discovered.Count} host(s) answered");
        Application.Quit(s.Discovered.Count > 0 ? 0 : 1);
    }

    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }

    IEnumerator Start()
    {
        if (hostLog != null)
        {
            hostCsv = new StreamWriter(hostLog) { AutoFlush = false };
            hostCsv.WriteLine("host_time,rover_x,rover_y,rover_z,rover_yaw,astro_x,astro_y,astro_z,remote_time,remote_x,remote_y,remote_z,remote_player,rover_time");
            while (NetSession.Instance == null) yield return null;
            NetSession.Instance.SnapshotSent += LogHost;
        }
        if (discover) { yield return Discover(); yield break; }
        if (dir != null) yield return ClientTest();
    }

    void Update()
    {
        if (trafficPeriod > 0) TrafficTick();
        if (say != null || kickName != null) LobbyTick();
        if (hostControl && NetSession.IsHost && SimMenu.Instance != null) HostControlTick();
        if ((walk || chase) && NetSession.IsClient && NetSession.Instance.OwnAstronaut is AstronautController own) WalkOwn(own);
        if (hostShots != null && NetSession.IsHost) HostShotsTick();
        if (NetSession.IsHost && hostLog != null) { HostPhase3(); HostLimpTick(); }
        if (drive < 0 || !NetSession.IsHost) return;
        // the astronaut walks in a circle (real walk animation: the bones move), the rover drives a curve
        foreach (var act in Actor.All)
            if (act is AstronautController ac) { ac.scripted = true; ac.scriptMove = new Vector2(0, 1); ac.scriptYawRate = 25f; break; }
        if (hostStart < 0 && NetSession.Instance != null && NetSession.Instance.ClientCount > 0) hostStart = Time.realtimeSinceStartup;
        if (swapAt >= 0 && hostStart >= 0 && Time.realtimeSinceStartup - hostStart > swapAt)
        {
            swapAt = -1;
            if (worldAfter != null)
            {
                // a world change takes every client along (NetSession sends a new Welcome)
                Debug.Log($"[NetTest] host loads {worldAfter}");
                SimFlake.Ros.RosConnection.ResetForSceneChange();
                UnityEngine.SceneManagement.SceneManager.LoadScene(worldAfter);
                return;
            }
            var cur = NetRover.FindRoot();
            int mini = TitleScreen.RoverByName("mini");
            if (cur != null && mini >= 0)
            {
                var n = RoverSwap.Swap(cur, mini);
                Debug.Log($"[NetTest] host swapped the rover for {(n != null ? n.name : "nothing")} (catalog {mini})");
                if (SimMenu.Instance != null) SimMenu.Instance.RoverReplaced();
            }
        }
        var root = NetRover.FindRoot();
        var mc = root != null ? root.GetComponentInChildren<MotorController>() : null;
        if (mc == null) return;
        var cmd = new geometry_msgs.msg.Twist();
        cmd.linear.x = drive; cmd.angular.z = 0.15;
        mc.CmdVelCallback(cmd);
    }

    /// <summary>Host, phase 3: break a wheel off when asked (debris), and every 5 s a line of world state for the log.</summary>
    void HostPhase3()
    {
        var net = NetSession.Instance;
        if (net.ClientCount > 0 && hostStart < 0) hostStart = Time.realtimeSinceStartup;
        if (breakAt >= 0 && hostStart >= 0 && Time.realtimeSinceStartup - hostStart > breakAt)
        {
            breakAt = -1;
            var root = NetRover.FindRoot();
            var cb = root != null ? root.GetComponentInChildren<ChassisBreakage>() : null;
            ChassisBreakage.Joint j = null;
            if (cb != null) foreach (var x in cb.joints) if (x.part == ChassisBreakage.Part.Wheel && !x.broken) { j = x; break; }
            if (j != null) { cb.Break(j, "net test"); Debug.Log($"[NetTest] host broke {j.label} off"); }
        }
        if (kickAt >= 0 && hostStart >= 0 && Time.realtimeSinceStartup - hostStart > kickAt)
        {
            // three loose stones nearest the rover fly up and off (as if kicked): the clients must see them land where ours do
            kickAt = -1; kickedAt = Time.realtimeSinceStartup;
            var f = FindObjectOfType<StoneField>();
            var root = NetRover.FindRoot();
            if (f != null && root != null)
            {
                var all = new System.Collections.Generic.List<(long, int, Transform)>();
                var at = RoverSwap.Body(root).position;
                foreach (var st in FindObjectsOfType<LooseStone>())
                {
                    var rb = st.GetComponent<Rigidbody>();
                    if (rb == null || !st.gameObject.activeInHierarchy) continue;
                    all.Add((0, 0, st.transform));
                }
                all.Sort((a, b) => Vector3.Distance(a.Item3.position, at).CompareTo(Vector3.Distance(b.Item3.position, at)));
                foreach (var (_, _, t) in all)
                {
                    if (kicked.Count >= 3) break;
                    var rb = t.GetComponent<Rigidbody>();
                    rb.isKinematic = false; rb.WakeUp();
                    rb.velocity = new Vector3(1.5f, 3f, 0.5f); rb.angularVelocity = new Vector3(3, 1, 2);
                    kicked.Add((0, 0, t));
                }
                Debug.Log($"[NetTest] host kicked {kicked.Count} loose stones");
            }
        }
        if (kickedAt > 0 && Time.realtimeSinceStartup - kickedAt > 4f)
        {
            kickedAt = -1;
            var f = FindObjectOfType<StoneField>();
            var moving = new System.Collections.Generic.List<(long cell, int index, Vector3 p, Quaternion r)>();
            if (f != null) f.NetMovedStones(moving);
            foreach (var m in moving)
                foreach (var (_, _, t) in kicked)
                    if (t != null && (t.position - m.p).sqrMagnitude < 1e-6f) Debug.Log($"[NetTest] host stone {m.cell}/{m.index} at {m.p:F3}");
        }
        if (Time.realtimeSinceStartup < nextStatus) return;
        nextStatus = Time.realtimeSinceStartup + 5f;
        string typed = "";
        foreach (var k in FindObjectsOfType<KeyboardProp>()) typed += $"'{k.Typed}' ";
        string hammers = "";
        foreach (var h in FindObjectsOfType<RockPickHammer>()) hammers += $"{h.name} {(h.Held ? "held" : "free")} at {h.transform.position:F2}; ";
        int shellsHere = 0, shellsDown = 0;
        foreach (var c in FindObjectsOfType<CapsuleCollider>())
            if (c.name == "Spent shell") { shellsHere++; if (c.attachedRigidbody != null && c.attachedRigidbody.IsSleeping()) shellsDown++; }
        Debug.Log($"[NetTest] host spent shells: {shellsHere} ({shellsDown} at rest)");
        Debug.Log($"[NetTest] host world: soil tiles sent {net.SoilTilesSent} ({net.SoilBytesSent / 1024} kB to each), bodies {net.BodiesTracked}, sounds {net.SoundsShared}, debris {net.DebrisShown}, " +
                  $"prints from clients {net.PrintsIn}, keyboards typed {typed}, hammers {hammers}");
    }

    void LogHost(double t)
    {
        var root = NetRover.FindRoot();
        if (root == null || hostCsv == null) return;
        var body = RoverSwap.Body(root);
        Vector3 a = Vector3.positiveInfinity, rp = Vector3.positiveInfinity;
        double rt = double.PositiveInfinity;
        string who = "";
        foreach (var act in Actor.All) if (act != null) { a = act.transform.position; break; }
        // the first client's astronaut (by join order), while it is interpolated
        foreach (var (player, p, clock) in NetSession.Instance.RemoteAstronauts)
        {
            if (p.Go != null && p.Buffer.LastState == 0) { rp = p.Go.transform.position; rt = clock.RenderTime; who = player; }
            break;
        }
        hostCsv.WriteLine(string.Format(IC, "{0:F4},{1:F4},{2:F4},{3:F4},{4:F2},{5:F4},{6:F4},{7:F4},{8:F4},{9:F4},{10:F4},{11:F4},{12},{13:F4}", t,
            body.position.x, body.position.y, body.position.z, body.eulerAngles.y, a.x, a.y, a.z, rt, rp.x, rp.y, rp.z, who, NetClock.PhysicsNow));
    }

    // ------------------------------------------------------------ phase 2: the client's own astronaut

    void WalkOwn(AstronautController own)
    {
        own.scripted = true; own.scriptMove = new Vector2(0, 1); own.scriptYawRate = -25f;
        var rr = NetSession.Instance.RoverPuppet.Root;
        if (chase && rr != null)
        {
            // straight at the rover's body: the rover (as shown here) must stop us
            var to = RoverSwap.Body(rr).position - own.transform.position;
            float want = Mathf.Atan2(to.x, to.z) * Mathf.Rad2Deg;
            own.scriptYawRate = Mathf.Clamp(Mathf.DeltaAngle(own.Yaw, want) * 4f, -180f, 180f);
            own.scriptRun = true;
        }
        var hb = own.Hotbar;
        if (hb == null || hb.items.Count == 0) return;
        int sign = hb.items.FindIndex(i => i is SignItem);
        if (sign < 0) return;
        if (hb.selected != sign) hb.Select(sign);
        var s = (SignItem)hb.items[sign];
        s.NetState = 7; s.raised = true;      // the tag id (and its texture), as RMB would
    }

    void HostShotsTick()
    {
        NetActorPuppet remote = null;
        foreach (var (_, p, _) in NetSession.Instance.RemoteAstronauts) if (p.Go != null && p.Buffer.Received > 0) { remote = p; break; }
        if (remote == null) { remoteSince = -1; return; }
        if (remoteSince < 0) remoteSince = Time.realtimeSinceStartup;
        if (Time.realtimeSinceStartup - remoteSince < 8f || SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) return;
        string d = hostShots; hostShots = null;
        StartCoroutine(HostPictures(remote, d));
    }

    IEnumerator HostPictures(NetActorPuppet p, string d)
    {
        dir = d; Directory.CreateDirectory(d);
        var held = p.HeldItem;
        Debug.Log($"[NetTest] host shows '{p.Name}': holding {(held != null ? held.itemName : "nothing")}" +
                  (held is SignItem s ? $" tag {s.tagId}, model at {(held.WorldModel != null ? held.WorldModel.transform.position.ToString("F2") : "-")}" : "") +
                  $", suit camera {(p.RosPrefix ?? "none")}");
        yield return null;
        // the rover's first sensor camera, as RoverFlake2 would get it
        var root = NetRover.FindRoot();
        Camera rc = null;
        if (root != null) foreach (var cap in root.GetComponentsInChildren<RGBCameraCapture>(true)) if (cap.rgbCamera != null) { rc = cap.rgbCamera; break; }
        if (rc != null) Shot(rc, "host_rover_camera");
        var sc = p.SuitCamera;
        if (sc != null) Shot(sc, "host_remote_suit_camera");
        var cam = Camera.main;
        if (cam != null)
        {
            var at = p.Go.transform;
            cam.transform.position = at.position + at.forward * 2.6f + Vector3.up * 1.4f;
            cam.transform.LookAt(at.position + Vector3.up * 1.0f);
            Shot(cam, "host_remote_astronaut");
        }
    }

    void OnApplicationQuit() { if (hostCsv != null) { hostCsv.Flush(); hostCsv.Dispose(); hostCsv = null; } }

    // ------------------------------------------------------------ client

    IEnumerator ClientTest()
    {
        Directory.CreateDirectory(dir);
        float seconds = float.TryParse(Arg("--net-test-seconds"), NumberStyles.Float, IC, out float s) ? s : 15f;
        // a real frame rate: headless runs reach 1500 fps, where a walking step per frame is under the CharacterController's
        // minimum move (1 mm) and the astronaut doesn't move
        QualitySettings.vSyncCount = 0; Application.targetFrameRate = 60;
        float t0 = Time.realtimeSinceStartup;
        NetSession net = null;
        // in the host's world, rover resolved and posed
        while (true)
        {
            net = NetSession.Instance;
            if (net == null || !NetSession.IsClient)
            {
                if (Time.realtimeSinceStartup - t0 > 5f) { Fail("not a client (no --net-join?) or the session ended: " + NetSession.LastError); yield break; }
            }
            else if (net.ClientReady && net.RoverPuppet.Root != null && net.RoverPuppet.Buffer.Received > 10) break;
            if (Time.realtimeSinceStartup - t0 > 120f) { Fail("timed out joining: " + (net != null ? net.Status : "no session")); yield break; }
            yield return null;
        }
        Debug.Log($"[NetTest] in {UnityEngine.SceneManagement.SceneManager.GetActiveScene().name} after {Time.realtimeSinceStartup - t0:F1} s; recording {seconds:F0} s");

        var csv = new StringBuilder("render_host_time,rover_x,rover_y,rover_z,rover_yaw,astro_x,astro_y,astro_z,rover_state\n");
        var ownCsv = new StringBuilder("local_time,own_x,own_y,own_z\n");
        int colliderChecks = 0, colliderHits = 0;
        float closest = float.PositiveInfinity;
        int maxAstronauts = 0, insideFrames = 0;
        int frames = 0, interp = 0, held = 0;
        int rover0 = net.RoverPuppet.Buffer.Received;
        long bytes0 = net.BytesReceived;
        float r0 = Time.realtimeSinceStartup;
        Vector3 start = RoverSwap.Body(net.RoverPuppet.Root).position;
        double lagSum = 0;
        long bytes1 = bytes0; int rtt = -1;
        while (Time.realtimeSinceStartup - r0 < seconds && NetSession.IsClient)
        {
            bytes1 = net.BytesReceived; rtt = net.RoundTripMs;       // before the session can end under us
            yield return null;
            var root = net.RoverPuppet.Root;
            if (root == null) continue;
            var body = RoverSwap.Body(root);
            Vector3 a = Vector3.positiveInfinity;
            foreach (var p in net.Puppets.Values) if (p.Go != null) { a = p.Go.transform.position; break; }
            int st = net.RoverPuppet.Buffer.LastState;
            frames++;
            if (st == 0) interp++; else if (st == 1) held++;
            lagSum += net.Clock.HostNow - net.Clock.RenderTime;
            csv.AppendFormat(IC, "{0:F4},{1:F4},{2:F4},{3:F4},{4:F2},{5:F4},{6:F4},{7:F4},{8}\n", net.Clock.RenderTime,
                body.position.x, body.position.y, body.position.z, body.eulerAngles.y, a.x, a.y, a.z, st);
            int shown = 0;
            foreach (var p in net.Puppets.Values) if (p.Go != null) shown++;
            maxAstronauts = Mathf.Max(maxAstronauts, shown);
            if (net.OwnAstronaut != null)
            {
                var op = net.OwnAstronaut.transform.position;
                ownCsv.AppendFormat(IC, "{0:F4},{1:F4},{2:F4},{3:F4}\n", NetClock.FrameNow, op.x, op.y, op.z);
                float dxz = Vector2.Distance(new Vector2(op.x, op.z), new Vector2(body.position.x, body.position.z));
                closest = Mathf.Min(closest, dxz);
                // our astronaut's body (a slimmer capsule than its controller's) inside one of the rover's colliders
                int no = Physics.OverlapCapsuleNonAlloc(op + Vector3.up * 0.35f, op + Vector3.up * 1.45f, 0.2f, overlap, ~0, QueryTriggerInteraction.Ignore);
                for (int i = 0; i < no; i++) if (overlap[i].transform.IsChildOf(root.transform)) { insideFrames++; break; }
            }
            // the rover's colliders must follow the shown rover (our astronaut walks against them; with the articulation on they
            // stayed where the rover spawned): rays straight down over the chassis as drawn (renderer bounds follow the transforms,
            // not physics) must hit the rover about as often as at the start
            if (frames % 10 == 0)
            {
                float f = ChassisRayHits(root.transform, body);
                if (colliderChecks == 0) firstRayHits = f;
                colliderChecks++;
                if (f >= firstRayHits * 0.7f && f > 0) colliderHits++;
                if (colliderChecks == 1 || colliderChecks == 50) Debug.Log($"[NetTest] collider check {colliderChecks}: {f:P0} of the rays over the drawn chassis hit the rover");
            }
        }
        float dur = Time.realtimeSinceStartup - r0;
        if (expectKick)
        {
            // the host removes us: we must be out, back on the title (in batchmode the title then loads a world by itself), with its reason
            bool onTitle = false;
            UnityEngine.Events.UnityAction<UnityEngine.SceneManagement.Scene, UnityEngine.SceneManagement.LoadSceneMode> seen = (sc, m) => { if (sc.buildIndex == 0) onTitle = true; };
            UnityEngine.SceneManagement.SceneManager.sceneLoaded += seen;
            for (float tk = Time.realtimeSinceStartup; NetSession.IsClient && Time.realtimeSinceStartup - tk < 20f;) yield return null;
            yield return new WaitForSecondsRealtime(2f);
            UnityEngine.SceneManagement.SceneManager.sceneLoaded -= seen;
            bool kicked = !NetSession.IsClient && (NetSession.LastError ?? "").Contains(NetSession.KickReason);
            Debug.Log($"[NetTest] kick: {(kicked ? "removed by the host" : "not removed")} ('{NetSession.LastError}'), title page {(onTitle ? "shown" : "not shown")}");
            Debug.Log($"[NetTest] {(kicked && onTitle ? "PASS" : "FAIL")}");
            Application.Quit(kicked && onTitle ? 0 : 1);
            yield break;
        }
        File.WriteAllText(Path.Combine(dir, "client.csv"), csv.ToString());
        if (net.OwnAstronaut != null) File.WriteAllText(Path.Combine(dir, "own.csv"), ownCsv.ToString());

        var rover = net.RoverPuppet;
        float rate = (rover.Buffer.Received - rover0) / dur;
        float kbps = (bytes1 - bytes0) / dur / 1024f;
        float moved = rover.Root != null ? Vector3.Distance(start, RoverSwap.Body(rover.Root).position) : 0;
        int missingBones = 0, astronauts = 0;
        foreach (var p in net.Puppets.Values) { astronauts++; missingBones += p.MissingBones; }
        float interpShare = frames > 0 ? (float)interp / frames : 0;
        Debug.Log($"[NetTest] {frames} frames in {dur:F1} s ({frames / dur:F0} fps): interpolated {interpShare:P0}, held {held}, " +
                  $"rover snapshots {rate:F1}/s, {kbps:F1} KB/s down, round trip {rtt} ms, shown {lagSum / Math.Max(1, frames) * 1000:F0} ms behind the host");
        bool sameKind = rover.Root != null && (rover.Kind < 0 || NetRover.KindOf(rover.Root) == rover.Kind);
        Debug.Log($"[NetTest] rover {(rover.Root != null ? rover.Root.name : "none")} (host kind {rover.Kind}, ours {NetRover.KindOf(rover.Root)}), " +
                  $"links {rover.LinkCount - rover.Missing}/{rover.LinkCount}, moved {moved:F2} m; astronauts {astronauts}, bones not found {missingBones}");

        bool phase3 = true;
        if (gun) { var res = new bool[1]; yield return GunTest(net, res); phase3 &= res[0]; }
        if (expectDeath) { var res = new bool[1]; yield return DeathTest(net, res); phase3 &= res[0]; }
        if (limpTest) { var res = new bool[1]; yield return LimpTest(net, res); phase3 &= res[0]; }
        if (expectChat != null)
        {
            for (float tc = Time.realtimeSinceStartup; !heardChat && Time.realtimeSinceStartup - tc < 10f;) yield return null;
            Debug.Log($"[NetTest] chat: {(heardChat ? "heard" : "never heard")} '{expectChat}'; this client's chat log has {net.Chat.Count} lines: " +
                      string.Join(" | ", net.Chat.ConvertAll(e => e.Notice ? "* " + e.Text : $"<{e.Name}> {e.Text}")));
            phase3 &= heardChat;
            if (!Application.isBatchMode && SimMenu.Instance != null)
            {
                var g = SimMenu.Instance.NetLobbyShots(dir);
                for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 6f && g.MoveNext();) yield return g.Current;
                Debug.Log("[NetTest] pictures net_chat.png, net_menu.png");
            }
        }
        if (props) { var res = new bool[1]; yield return PropsTest(net, res); phase3 &= res[0]; }
        if (clientDrive) { var res = new bool[1]; yield return DriveTest(net, res); phase3 &= res[0]; }
        if (soilFrom != null) { var res = new bool[1]; yield return SoilTest(net, res); phase3 &= res[0]; }
        var sf = FindObjectOfType<StoneField>();
        if (sf != null) foreach (var (cell, index) in net.StonesHeardOf) { var st = sf.NetStone(cell, index); Debug.Log($"[NetTest] client stone {cell}/{index} at {(st != null ? st.position.ToString("F3") : "(patch not built here)")}"); }
        Debug.Log($"[NetTest] world here: soil tiles applied {NetSoilClient.Applied} ({NetSoilClient.Bytes / 1024} kB, dropped {NetSoilClient.Dropped}), bodies {net.BodiesTracked} " +
                  $"(unknown ids {net.BodiesUnknown}), sounds {net.SoundsShared} ({net.SoundsAudible} audible), debris {net.DebrisShown}, other people's prints {net.PrintsIn}");

        if (SystemInfo.graphicsDeviceType != UnityEngine.Rendering.GraphicsDeviceType.Null) yield return Pictures(net);

        float colliderShare = colliderChecks > 0 ? (float)colliderHits / colliderChecks : 0;
        Debug.Log($"[NetTest] rover colliders following the shown rover: {colliderHits}/{colliderChecks}; own astronaut " +
                  (net.OwnAstronaut != null ? $"'{net.OwnAstronaut.displayName}' at {net.OwnAstronaut.transform.position:F1}" : "none"));
        if (chase) Debug.Log($"[NetTest] chasing the rover: closest our astronaut got to the rover body's centre {closest:F2} m (horizontally); " +
                             $"frames with our astronaut inside a rover collider: {insideFrames}");
        bool astronautsOk = expectAstronauts < 0 || maxAstronauts >= expectAstronauts;
        Debug.Log($"[NetTest] most astronauts shown at once: {maxAstronauts}" + (expectAstronauts >= 0 ? $" (expected {expectAstronauts})" : ""));
        bool pass = sameKind && rover.Missing == 0 && rover.LinkCount > 0 && rate > NetProtocol.SnapshotHz * 0.8f && interpShare > 0.9f && missingBones == 0
                    && astronautsOk && colliderShare > 0.9f && (net.OwnAstronaut != null || expectDeath) && (!chase || insideFrames < frames * 0.05f) && phase3;   // the rover's colliders jump into us each frame; we step out on the next move
        Debug.Log($"[NetTest] {(pass ? "PASS" : "FAIL")}");
        net.Leave(false);
        yield return null;
        Application.Quit(pass ? 0 : 1);
    }

    readonly Collider[] overlap = new Collider[64];

    // ------------------------------------------------------------ arm in soil (client --net-test-soil dir, host --arm-soil dir --arm-soil-net)
    string soilFrom;

    static float NearestWheel(NetSession net, float x, float z)
    {
        float best = float.PositiveInfinity;
        if (net.RoverPuppet.Root != null) foreach (var w in net.RoverPuppet.Root.GetComponentsInChildren<DriveWheel>()) best = Mathf.Min(best, Vector2.Distance(new Vector2(w.transform.position.x, w.transform.position.z), new Vector2(x, z)));
        return best;
    }

    /// <summary>
    /// The host's arm pushes, drags and picks in the soil (<see cref="ArmSoilRun"/>); when it is done it writes its soil round the spot and
    /// where the props lie to <c>dir/net_soil_host.txt</c> (same machine). Here: the soil's own work (tools, push back, props sinking) must
    /// not run, and once the file is there our soil (from the host's tiles) must match the host's, and the props must lie where the host's do.
    /// </summary>
    IEnumerator SoilTest(NetSession net, bool[] result)
    {
        string file = Path.Combine(soilFrom, "net_soil_host.txt");
        long steps0 = SoilTools.Steps, awake0 = SoilProp.AwakeSteps; int frames = 0, onSoil = 0, pushed = 0;
        float most = 0;
        long b0 = NetSoilClient.Bytes; int a0 = NetSoilClient.Applied; float t0 = Time.realtimeSinceStartup, next = t0 + 10;
        long bPrev = b0; float tPrev = t0, peakRate = 0;
        Debug.Log($"[NetTest] soil: waiting for the host's arm run ({file})");
        while (!File.Exists(file))
        {
            if (!NetSession.IsClient) { Debug.Log("[NetTest] soil: FAIL, the session ended before the host wrote its soil"); result[0] = false; yield break; }
            if (Time.realtimeSinceStartup - t0 > 1200) { Debug.Log("[NetTest] soil: FAIL, no host soil file in 1200 s"); result[0] = false; yield break; }
            yield return null; frames++;
            foreach (var p in SoilProp.All) if (p != null && p.OnSoil) { onSoil++; break; }
            foreach (var a in FindObjectsOfType<ArmInSoil>()) { float sf = a.SoilForce.magnitude; most = Mathf.Max(most, sf); if (sf > 0) { pushed++; break; } }
            if (Time.realtimeSinceStartup > next)
            {
                float r = (NetSoilClient.Bytes - bPrev) / 1024f / (Time.realtimeSinceStartup - tPrev); peakRate = Mathf.Max(peakRate, r);
                Debug.Log($"[NetTest] soil: {NetSoilClient.Applied - a0} tiles in, {r:0.00} KB/s soil over the last {Time.realtimeSinceStartup - tPrev:0} s");
                bPrev = NetSoilClient.Bytes; tPrev = Time.realtimeSinceStartup; next = tPrev + 10;
            }
        }
        yield return new WaitForSecondsRealtime(3);      // the host waited 3 s before writing; anything still on the way
        float dur = Time.realtimeSinceStartup - t0;
        Debug.Log($"[NetTest] soil: {NetSoilClient.Applied - a0} tiles in while the host's arm worked, {(NetSoilClient.Bytes - b0) / 1024f:0.0} kB in {dur:0} s " +
                  $"({(NetSoilClient.Bytes - b0) / 1024f / dur:0.00} KB/s on average, at most {peakRate:0.00} KB/s over 10 s), dropped {NetSoilClient.Dropped}");
        bool local = SoilTools.Steps == steps0 && SoilTools.Steps == 0 && SoilProp.AwakeSteps == awake0 && onSoil == 0 && pushed == 0;
        Debug.Log($"[NetTest] soil: {(local ? "ok  " : "FAIL")} nothing of the soil's own runs here: tool steps {SoilTools.Steps}, prop steps awake {SoilProp.AwakeSteps}, " +
                  $"frames with a prop on its own soil {onSoil}, with the soil pushing on an arm {pushed} (most {most:0.0} N) of {frames}");

        // compare
        var f = SoilWorld.Instance != null ? SoilWorld.Instance.Field : null;
        if (f == null) { Debug.Log("[NetTest] soil: FAIL, no soil here"); result[0] = false; yield break; }
        var lines = File.ReadAllLines(file);
        // a tile the host never changed isn't sent: each machine makes it from its terrain when something needs it, with its own
        // stones stamped in (the same stones: built the same everywhere). Make those this client hasn't needed yet, as drawing would.
        var scratch = new SoilField.Patch(); int made = 0;
        foreach (var line in lines)
        {
            var c = line.Split('\t');
            if (c[0] != "t") continue;
            int tx = int.Parse(c[1]), tz = int.Parse(c[2]);
            if (f.Find(tx, tz) != null) continue;
            f.Height((tx + 0.5f) * SoilField.TileSize * f.cell, (tz + 0.5f) * SoilField.TileSize * f.cell, scratch); made++;
        }
        var tiles = new System.Collections.Generic.Dictionary<(int, int), SoilField.Tile>();
        foreach (var t in f.Tiles) tiles[(t.tx, t.tz)] = t;
        var regions = new System.Collections.Generic.List<(string name, float x, float z, float r)>();
        var cells = new System.Collections.Generic.List<(float x, float z, float host, float here)>();
        var propLines = new System.Collections.Generic.List<string[]>();
        int rocks = 0, rocksOff = 0, missing = 0;
        float hostCell = 0; bool ok = local;
        foreach (var line in lines)
        {
            var c = line.Split('\t');
            if (c[0] == "cell") hostCell = float.Parse(c[1], IC);
            else if (c[0] == "region") regions.Add((c[1], float.Parse(c[2], IC), float.Parse(c[3], IC), float.Parse(c[4], IC)));
            else if (c[0] == "c")
            {
                int tx = int.Parse(c[1]), tz = int.Parse(c[2]), k = int.Parse(c[3]);
                if (!tiles.TryGetValue((tx, tz), out var t)) { missing++; continue; }
                float host = float.Parse(c[4], IC), here = t.d[k];
                if (c.Length > 5 && c[5] == "1" || SoilField.IsRock(t.sy[k])) { rocks++; if (Mathf.Abs(here - host) > 0.001f) rocksOff++; }
                cells.Add(((tx * SoilField.TileSize + k % SoilField.TileSize + 0.5f) * f.cell, (tz * SoilField.TileSize + k / SoilField.TileSize + 0.5f) * f.cell, host, here));
            }
            else if (c[0] == "p") propLines.Add(c);
        }
        // the ruts under the wheels: the parked rover still settles (and rocks while the arm works), so they change after the host wrote them
        int rut = 0, rutOff = 0; float rutMax = 0;
        cells.RemoveAll(c => { if (NearestWheel(net, c.x, c.z) > 0.2f) return false; rut++; float e = Mathf.Abs(c.here - c.host); rutMax = Mathf.Max(rutMax, e); if (e > 0.001f) rutOff++; return true; });
        if (Mathf.Abs(hostCell - f.cell) > 1e-6f) { Debug.Log($"[NetTest] soil: FAIL, cells {f.cell * 1000:0.0} mm here, {hostCell * 1000:0.0} mm on the host"); result[0] = false; yield break; }
        ok &= missing == 0;
        Debug.Log($"[NetTest] soil: {(missing == 0 ? "ok  " : "FAIL")} {made} tile(s) the host made but never changed made here too (with their stones), {missing} cells without a tile here; {rocks} stone cells counted, {rocksOff} of them differ by > 1 mm");
        foreach (var (name, x, z, r) in regions)
        {
            float maxD = 0, sum = 0, hostLow = 0, hereLow = 0, hostHigh = 0, hereHigh = 0; int n = 0, moved = 0, off = 0; (float x, float z, float host, float here) bad = default;
            foreach (var c in cells)
            {
                if ((c.x - x) * (c.x - x) + (c.z - z) * (c.z - z) > r * r) continue;
                float e = Mathf.Abs(c.here - c.host); if (e > maxD) { maxD = e; bad = c; } sum += e; n++; if (e > 0.001f) off++;
                if (Mathf.Abs(c.host) > 0.001f) moved++;
                hostLow = Mathf.Min(hostLow, c.host); hereLow = Mathf.Min(hereLow, c.here); hostHigh = Mathf.Max(hostHigh, c.host); hereHigh = Mathf.Max(hereHigh, c.here);
            }
            // tiles travel as 0.1 mm steps
            bool good = n > 0 && maxD < 0.0006f;
            if (name == "furrow") good &= hostLow < -0.002f;       // there is a furrow to see
            ok &= good;
            Debug.Log(string.Format(IC, "[NetTest] soil: {0} {1,-6} r {2:0.00} m, {3} cells ({4} moved > 1 mm on the host): host {5:0.0} .. +{6:0.0} mm, here {7:0.0} .. +{8:0.0} mm; difference max {9:0.00} mm, mean {10:0.000} mm, {11} cells off by > 1 mm{12}",
                good ? "ok  " : "FAIL", name, r, n, moved, hostLow * 1000, hostHigh * 1000, hereLow * 1000, hereHigh * 1000, maxD * 1000, n > 0 ? sum / n * 1000 : 0, off,
                maxD > 0.0006f ? string.Format(IC, " (worst at {0:0.000}, {1:0.000}: host {2:0.0} mm, here {3:0.0} mm; nearest wheel {4:0.00} m)", bad.x, bad.z, bad.host * 1000, bad.here * 1000, NearestWheel(net, bad.x, bad.z)) : ""));
        }
        Debug.Log($"[NetTest] soil: left out of that: {rut} cells within 20 cm of a wheel, {rutOff} of them differ by > 1 mm (at most {rutMax * 1000:0.0} mm)");
        float worst = 0; int found = 0;
        foreach (var c in propLines)
        {
            var tr = SimFlake.Net.NetPaths.Find(c[1]);
            var host = new Vector3(float.Parse(c[2], IC), float.Parse(c[3], IC), float.Parse(c[4], IC));
            if (tr == null) { Debug.Log($"[NetTest] soil: prop {c[1]} not found here"); continue; }
            found++;
            var rb = tr.GetComponent<Rigidbody>(); Vector3 here = rb != null ? rb.position : tr.position;
            float e = (here - host).magnitude; worst = Mathf.Max(worst, e);
            float ground = SoilWorld.Instance.SurfaceHeight(here);
            Debug.Log(string.Format(IC, "[NetTest] soil: prop {0}: {1:0.0} mm from the host's (on the host's soil {2}), here its origin {3:0.0} mm over our surface",
                c[1], e * 1000, c[5], (here.y - ground) * 1000));
        }
        bool propsOk = found == propLines.Count && worst < 0.01f;
        ok &= propsOk;
        Debug.Log($"[NetTest] soil: {(propsOk ? "ok  " : "FAIL")} {found}/{propLines.Count} props found, the furthest {worst * 1000:0.0} mm from where the host has it");
        result[0] = ok;
    }

    static Transform BoneOf(GameObject go, string name)
    {
        if (go == null) return null;
        foreach (var t in go.GetComponentsInChildren<Transform>(true)) if (t.name == name) return t;
        return null;
    }

    static NetActorPuppet PuppetNamed(NetSession net, string name)
    {
        foreach (var p in net.Puppets.Values) if (p.Go != null && p.Name == name) return p;
        return null;
    }

    /// <summary>A body lies: its hips less than 0.5 m above the ground under them.</summary>
    static bool Lying(GameObject go, out float hipsHeight)
    {
        hipsHeight = float.PositiveInfinity;
        var hips = BoneOf(go, "Hips") ?? BoneOf(go, "Body");
        if (hips == null) return false;
        float ground = hips.position.y - 2f;
        var hits = Physics.RaycastAll(hips.position + Vector3.up * 0.5f, Vector3.down, 5f, ~0, QueryTriggerInteraction.Ignore);
        foreach (var h in hits) if (!h.collider.transform.IsChildOf(go.transform) && h.point.y > ground) ground = h.point.y;
        hipsHeight = hips.position.y - ground;
        return hipsHeight < 0.5f;
    }

    /// <summary>Phase 5, client: call up the shotgun (the host drops it), pick it up, shoot the host's astronaut in the shin
    /// (it must live), then in the chest (it must die and fall), another player in the head (dies), and the rover.</summary>
    IEnumerator GunTest(NetSession net, bool[] result)
    {
        bool ok = true;
        var me = net.OwnAstronaut as AstronautController;
        if (me == null) { Debug.Log("[NetTest] gun: no own astronaut"); result[0] = false; yield break; }
        me.scripted = false;
        // others in: the host's astronaut and the other player
        for (float t0 = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t0 < 30f && net.Puppets.Count < 2;) yield return null;
        ShotgunItem.DropFor(me);
        ItemPickup k = null;
        for (float t0 = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t0 < 6f && k == null;)
        {
            foreach (var x in ItemPickup.All) if (x != null && x.NetId != 0 && x.label == ShotgunItem.Label) k = x;
            yield return null;
        }
        if (k == null) { Debug.Log("[NetTest] gun: the host never dropped a shotgun"); result[0] = false; yield break; }
        yield return new WaitForSecondsRealtime(1.5f);       // it lands
        Debug.Log($"[NetTest] gun: shotgun #{k.NetId} lies at {k.transform.position:F2}, {Vector3.Distance(k.transform.position, me.transform.position):0.0} m from us");
        net.RequestPickup(k);
        ShotgunItem g = null;
        for (float t0 = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t0 < 5f && g == null;) { g = me.GetComponentInChildren<ShotgunItem>(); yield return null; }
        if (g == null) { Debug.Log("[NetTest] gun: didn't get the shotgun"); result[0] = false; yield break; }
        Debug.Log($"[NetTest] gun: got the shotgun (slot {me.Hotbar.selected})");
        yield return new WaitForSecondsRealtime(1f);          // the host shows it in our hands

        var hostA = PuppetNamed(net, hostName);
        if (hostA == null) { Debug.Log($"[NetTest] gun: no astronaut named '{hostName}' here"); result[0] = false; yield break; }
        // at the foot: the LowerLeg bone starts at the knee, and a spread round it reaches the thigh (it killed once: 4 x 14 + 3 x 9 + hips)
        yield return ShootAt(me, g, BoneOf(hostA.Go, "Foot.L"), "the host's shin and foot");
        yield return new WaitForSecondsRealtime(2f);
        bool aliveAfterShin = !hostA.Dead;
        Debug.Log($"[NetTest] gun: after the shin shot the host's astronaut is {(aliveAfterShin ? "alive" : "DEAD")}");
        ok &= aliveAfterShin;
        yield return ShootAt(me, g, BoneOf(hostA.Go, "Chest"), "the host's chest");
        for (float t0 = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t0 < 3f && !hostA.Dead;) yield return null;
        Debug.Log($"[NetTest] gun: after the chest shot the host's astronaut is {(hostA.Dead ? "dead" : "ALIVE")}");
        ok &= hostA.Dead;
        g.Reload();
        yield return new WaitForSecondsRealtime(g.reloadTime + 2f);
        // the cases that popped out fell to the ground here (physics doesn't run on a client: ShellFall)
        int shells = 0, down = 0;
        foreach (var c in FindObjectsOfType<CapsuleCollider>())
        {
            if (c.name != "Spent shell") continue;
            shells++;
            float above = float.PositiveInfinity;
            foreach (var h in Physics.RaycastAll(c.transform.position + Vector3.up * 0.3f, Vector3.down, 2f, ~0, QueryTriggerInteraction.Ignore))
                if (h.collider != c && !(h.collider is CharacterController)) above = Mathf.Min(above, c.transform.position.y - h.point.y);
            bool ok2 = above < 0.04f && c.TryGetComponent(out ShellFall sf) && sf.Resting;
            if (ok2) down++;
            Debug.Log($"[NetTest] gun: spent shell at {c.transform.position:F2}, {above:0.000} m above the ground{(ok2 ? "" : " (NOT DOWN)")}");
        }
        Debug.Log($"[NetTest] gun: {down}/{shells} spent shells lie on the ground");
        ok &= shells > 0 && down == shells;

        NetActorPuppet other = null;
        foreach (var p in net.Puppets.Values) if (p.Go != null && p.Name != hostName && !p.Dead) other = p;
        if (other != null)
        {
            yield return ShootAt(me, g, BoneOf(other.Go, "Head"), other.Name + "'s head");
            for (float t0 = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t0 < 4f && PuppetNamed(net, other.Name) is NetActorPuppet op && !op.Dead;) yield return null;
            var body = PuppetNamed(net, other.Name);
            bool dead = body != null && body.Dead;
            Debug.Log($"[NetTest] gun: after the head shot {other.Name} is {(dead ? "dead" : "ALIVE")}");
            ok &= dead;
        }
        else { Debug.Log("[NetTest] gun: no other player to shoot"); ok = false; }
        var rr = net.RoverPuppet.Root;
        if (rr != null) yield return ShootAt(me, g, RoverSwap.Body(rr), "the rover");
        yield return new WaitForSecondsRealtime(3f);          // the bodies fall
        foreach (var p in net.Puppets.Values)
        {
            if (p.Go == null || !p.Dead) continue;
            bool lying = Lying(p.Go, out float hh);
            Debug.Log($"[NetTest] gun: {p.Name}'s body: hips {hh:0.00} m above the ground ({(lying ? "lying" : "NOT LYING")})");
            ok &= lying;
        }

        // the item menu on a client: the Mossberg straight into the hand (fire, pump: the case flies out here and on the host),
        // then a hammer (the host makes it, tells everyone, we pick it up)
        SimMenu.GiveGun(me, ShotgunItem.PumpLabel);
        var mg = me.Hotbar.Current as ShotgunItem;
        if (mg != null && mg.pump)
        {
            yield return new WaitForSecondsRealtime(1f);
            int e0 = mg.ShellsEjected;
            mg.FireAt(me.transform.position + me.transform.forward * 5f - Vector3.up * 1.2f);
            yield return new WaitForSecondsRealtime(0.4f);
            mg.StartPump();
            yield return new WaitForSecondsRealtime(mg.pumpTime + 1.5f);
            Debug.Log($"[NetTest] gun: Mossberg from the item menu: chamber {mg.Chambered}, tube {mg.Tube}, cases out {mg.ShellsEjected - e0} (want Live, 4, 1)");
            ok &= mg.Chambered == ShotgunItem.Chamber.Live && mg.Tube == 4 && mg.ShellsEjected - e0 == 1;
        }
        else { Debug.Log("[NetTest] gun: no Mossberg from the item menu"); ok = false; }
        HammerItem.GiveNew(me);
        HammerItem hi = null;
        for (float t0 = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t0 < 6f && hi == null;) { hi = me.GetComponentInChildren<HammerItem>(); yield return null; }
        Debug.Log($"[NetTest] gun: hammer from the item menu: {(hi != null ? $"in hand ({hi.Hammer?.name})" : "NOT GOT")}");
        ok &= hi != null;
        yield return new WaitForSecondsRealtime(2f);          // the host sees it carried
        result[0] = ok;
    }

    /// <summary>Stand 4 m from the target (on the far side from the rover), look at it, fire one barrel at it.</summary>
    IEnumerator ShootAt(AstronautController me, ShotgunItem g, Transform target, string what)
    {
        if (target == null) { Debug.Log($"[NetTest] gun: {what}: no such bone"); yield break; }
        var rr = NetSession.Instance.RoverPuppet.Root;
        Vector3 away = rr != null && what != "the rover" ? target.position - RoverSwap.Body(rr).position : -target.forward;
        away.y = 0; away = away.sqrMagnitude > 1e-4f ? away.normalized : Vector3.forward;
        Vector3 at = target.position + away * 4f;
        if (Physics.Raycast(at + Vector3.up * 20f, Vector3.down, out var hit, 60f, ~0, QueryTriggerInteraction.Ignore)) at.y = hit.point.y + 0.05f;
        var cc = me.GetComponent<CharacterController>();
        if (cc != null) cc.enabled = false;
        me.transform.position = at;
        if (cc != null) cc.enabled = true;
        for (float t0 = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t0 < 0.5f;) { me.FaceTowards(target.position); yield return null; }
        me.FaceTowards(target.position);
        if (g.Loaded <= 0) { g.Reload(); yield return new WaitForSecondsRealtime(g.reloadTime + 0.3f); me.FaceTowards(target.position); }
        g.FireAt(target.position);
        Debug.Log($"[NetTest] gun: fired at {what} from {Vector3.Distance(at, target.position):0.0} m (here: {g.LastReport})");
        yield return new WaitForSecondsRealtime(0.5f);
    }

    /// <summary>Phase 5, client: someone kills our astronaut. We must be told, lose it, not get another, and see our body.</summary>
    IEnumerator DeathTest(NetSession net, bool[] result)
    {
        bool photographed = SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null;
        for (float t0 = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t0 < 90f && !net.YouAreDead;)
        {
            // windowed: a picture of whoever carries the shotgun, as we see them
            if (!photographed)
                foreach (var p in net.Puppets.Values)
                    if (p.Go != null && p.HeldItem is ShotgunItem)
                    {
                        photographed = true;
                        // a camera of its own: ours stays in our astronaut's eyes (the death view starts from there)
                        var cam = new GameObject("test camera").AddComponent<Camera>();
                        cam.enabled = false; cam.fieldOfView = 60;
                        var at = p.Go.transform;
                        cam.transform.position = at.position + at.forward * 2.2f + at.right * 0.8f + Vector3.up * 1.5f;
                        cam.transform.LookAt(at.position + Vector3.up * 1.1f);
                        Shot(cam, "net_gun_held");
                        Destroy(cam.gameObject);
                        break;
                    }
            yield return null;
        }
        if (!net.YouAreDead) { Debug.Log("[NetTest] death: never died"); result[0] = false; yield break; }
        Debug.Log("[NetTest] death: the host says we died");
        bool viewOk = true;
        if (SimMenu.Instance != null && SystemInfo.graphicsDeviceType != UnityEngine.Rendering.GraphicsDeviceType.Null)
        {
            var res = new bool[1];
            yield return DeathViewCheck("death", res);
            viewOk = res[0];
        }
        yield return new WaitForSecondsRealtime(2f);
        bool gone = net.OwnAstronaut == null && Actor.Current == null;
        var body = PuppetNamed(net, NetSession.PlayerName);
        bool lying = body != null && body.Dead && Lying(body.Go, out float hh);
        Debug.Log($"[NetTest] death: own astronaut {(gone ? "gone" : "STILL HERE")}, body {(body == null ? "NOT SHOWN" : body.Dead ? "shown, dead" : "shown ALIVE")}" +
                  (body != null ? $", {(lying ? "lying" : "NOT LYING")}" : "") + $"; still in the session: {NetSession.IsClient}");
        result[0] = gone && lying && NetSession.IsClient && net.YouAreDead && viewOk;
    }

    /// <summary>Windowed: the view must stay in the dead person's eyes and go down with the body (eye height above the ground
    /// from ~1.6 m to under 0.6 m in 3 s), pictures at 0, 0.5, 1.5 and 3 s.</summary>
    IEnumerator DeathViewCheck(string tag, bool[] result)
    {
        var menu = SimMenu.Instance;
        var cam = Camera.main;
        float Height()
        {
            if (cam == null) return float.NaN;
            var p = cam.transform.position;
            // the nearest thing under the eyes that isn't a body (the ground, a rock)
            float best = float.NaN;
            foreach (var h in Physics.RaycastAll(p + Vector3.up * 0.5f, Vector3.down, 5f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
                if (h.collider.GetComponentInParent<ActorHealth>() == null && !(h.collider is CharacterController) && (float.IsNaN(best) || p.y - h.point.y < best)) best = p.y - h.point.y;
            return best;
        }
        float h0 = Height(), t0 = Time.realtimeSinceStartup;
        int f0 = Time.frameCount;
        Debug.Log($"[NetTest] {tag}: death view {(menu.DeathView ? "on" : "OFF")}, eyes {h0:0.00} m above the ground");
        foreach (float at in new[] { 0f, 0.5f, 1.5f, 3f })
        {
            while (Time.realtimeSinceStartup - t0 < at) yield return null;
            if (cam != null) Shot(cam, $"{tag}_view_{at:0.0}s");
            Debug.Log($"[NetTest] {tag}: +{at:0.0} s: eyes {Height():0.00} m above the ground, death view {(menu.DeathView ? "on" : "off")}");
        }
        float h3 = Height();
        Debug.Log($"[NetTest] {tag}: {(Time.frameCount - f0) / Mathf.Max(0.01f, Time.realtimeSinceStartup - t0):0} fps meanwhile");
        result[0] = menu.DeathView && h3 < 0.6f;
        Debug.Log($"[NetTest] {tag}: the view {(result[0] ? "followed the body down" : "DID NOT follow the body down")}");
    }

    /// <summary>Phase 3, client: press keys G and O on a keyboard through the host (the key must be seen moving here), borrow
    /// the hammer, carry it a few metres and put it down (the host's copy must end up there).</summary>
    IEnumerator PropsTest(NetSession net, bool[] result)
    {
        bool ok = true;
        KeyboardKey g = null, o = null;
        foreach (var k in FindObjectsOfType<KeyboardKey>()) { if (k.Def.id == "G" && g == null) g = k; if (k.Def.id == "O" && o == null) o = k; }
        if (g == null || o == null) Debug.Log("[NetTest] props: no keyboard in this world");
        else
            foreach (var key in new[] { g, o })
            {
                Vector3 rest = key.transform.position; float most = 0;
                net.Poke(key, false);
                for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 0.15f;) { most = Mathf.Max(most, Vector3.Distance(rest, key.transform.position)); yield return null; }
                net.PokeRelease();
                for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 1f;) { most = Mathf.Max(most, Vector3.Distance(rest, key.transform.position)); yield return null; }
                Debug.Log($"[NetTest] props: key {key.Def.id} pressed through the host: it moved {most * 1000:0.0} mm here");
                ok &= most > 0.001f;
            }
        // turn: the nearest knob / valve on the lander, a second of the hand's torque
        ITurnable turn = null; Component tc = null;
        foreach (var mb in FindObjectsOfType<MonoBehaviour>())
            if (mb is RotaryControl tu) { turn = tu; tc = mb; break; }
        if (turn != null)
        {
            var moving = tc is RotaryControl rc && rc.Part != null ? rc.Part.transform : tc.transform;     // the part that turns
            tc = moving;
            var r0 = tc.transform.localRotation;
            net.PokeTurn(turn, 1, 1f);
            float most = 0;
            for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 2f;) { most = Mathf.Max(most, Quaternion.Angle(r0, tc.transform.localRotation)); yield return null; }
            Debug.Log($"[NetTest] props: {turn.TurnName} turned through the host: {most:0.0} deg here");
            ok &= most > 1f;
        }
        var own = net.OwnAstronaut as AstronautController;
        RockPickHammer h = null;
        foreach (var x in FindObjectsOfType<RockPickHammer>()) if (h == null || (own != null && Vector3.Distance(x.transform.position, own.transform.position) < Vector3.Distance(h.transform.position, own.transform.position))) h = x;
        if (h == null || own == null) { Debug.Log("[NetTest] props: no hammer in this world"); result[0] = ok; yield break; }
        Vector3 start = h.transform.position;
        var to = start - own.transform.position; to.y = 0;
        own.Teleport(start - to.normalized * 0.8f + Vector3.up * 0.3f, Mathf.Atan2(to.x, to.z) * Mathf.Rad2Deg);
        for (int i = 0; i < 10; i++) yield return null;
        net.RequestPickup(h.GetComponent<ItemPickup>());
        HammerItem item = null;
        for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 3f && item == null;) { item = own.GetComponentInChildren<HammerItem>(); yield return null; }
        if (item == null) { Debug.Log("[NetTest] props: the host didn't hand the hammer over"); result[0] = false; yield break; }
        Debug.Log("[NetTest] props: got the hammer");
        own.scripted = true; own.scriptMove = new Vector2(0, 1); own.scriptYawRate = 0;
        for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 2.5f;) yield return null;
        own.scriptMove = Vector2.zero;
        yield return null;
        item.Reload();            // put it down by the feet
        Vector3 putAt = own.transform.position;
        for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 2.5f;) yield return null;
        float carried = Vector3.Distance(start, h.transform.position), fromFeet = Vector3.Distance(putAt, h.transform.position);
        Debug.Log($"[NetTest] props: hammer carried {carried:F2} m, now {fromFeet:F2} m from where it was put down (as the host has it)");
        ok &= carried > 1.5f && fromFeet < 1.5f;
        own.scripted = false;
        result[0] = ok;
    }

    /// <summary>Phase 3, client: arrows forward for 3 s; the rover must move (host lets players drive) or not.</summary>
    IEnumerator DriveTest(NetSession net, bool[] result)
    {
        var body = RoverSwap.Body(net.RoverPuppet.Root);
        Vector3 a = body.position;
        for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 3f;) { net.ClientDrive(1, 0, false); yield return null; }
        net.ClientDrive(0, 0, false);
        for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 1f;) { net.ClientDrive(0, 0, false); yield return null; }
        float moved = Vector3.Distance(a, RoverSwap.Body(net.RoverPuppet.Root).position);
        bool want = expectDrive != "no";
        Debug.Log($"[NetTest] drive: our arrows moved the rover {moved:F2} m (the host {(net.HostLetsDrive ? "lets" : "doesn't let")} players drive; expected {(want ? "to move" : "not to")})");
        result[0] = want ? moved > 0.5f : moved < 0.1f;
    }
    float firstRayHits;

    /// <summary>Share of a 7 x 7 grid of rays through the chassis link as drawn, along its own down axis (so a rover lying
    /// tilted after a breakage is measured the same), that hit one of the rover's colliders.</summary>
    static float ChassisRayHits(Transform root, Transform body)
    {
        Bounds b = default; bool any = false;
        foreach (var r in body.GetComponentsInChildren<Renderer>())
        {
            var owner = r.transform;
            while (owner != null && !owner.TryGetComponent(out ArticulationBody _)) owner = owner.parent;
            if (owner != body) continue;
            var lb = r.localBounds;
            for (int i = 0; i < 8; i++)
            {
                var c = lb.center + Vector3.Scale(lb.extents, new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1));
                var p = body.InverseTransformPoint(r.transform.TransformPoint(c));
                if (!any) { b = new Bounds(p, Vector3.zero); any = true; } else b.Encapsulate(p);
            }
        }
        if (!any) return 0;
        int hits = 0;
        for (int i = 0; i < 7; i++)
            for (int j = 0; j < 7; j++)
            {
                var local = new Vector3(Mathf.Lerp(b.min.x, b.max.x, (i + 0.5f) / 7), b.max.y + 1f, Mathf.Lerp(b.min.z, b.max.z, (j + 0.5f) / 7));
                var o = body.TransformPoint(local);
                if (Physics.Raycast(o, -body.up, out var h, b.size.y + 1.05f, ~0, QueryTriggerInteraction.Ignore) && h.collider.transform.IsChildOf(root)) hits++;
            }
        return hits / 49f;
    }

    IEnumerator Pictures(NetSession net)
    {
        if (Actor.Current != null) Actor.Current.Release();     // the camera is ours now
        var cam = Camera.main;
        if (cam == null) foreach (var c in Camera.allCameras) if (c.targetTexture == null && (cam == null || c.depth > cam.depth)) cam = c;
        if (cam == null) yield break;
        foreach (var b in cam.GetComponents<MonoBehaviour>())
            if (b is FreeFlyCamera || b is CameraOrbit || b is RGBCameraObject) b.enabled = false;
        var body = RoverSwap.Body(net.RoverPuppet.Root);
        if (!cam.TryGetComponent(out FollowCamera f)) f = cam.gameObject.AddComponent<FollowCamera>();
        f.SetTarget(body);
        f.enabled = true;
        for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 1.5f;) yield return null;
        Shot(cam, "net_rover");
        foreach (var p in net.Puppets.Values)
        {
            if (p.Go == null) continue;
            f.enabled = false;
            var at = p.Go.transform;
            for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 0.5f;)
            {
                cam.transform.position = at.position + at.forward * 2.6f + Vector3.up * 1.4f;
                cam.transform.LookAt(at.position + Vector3.up * 1.0f);
                yield return null;
            }
            Shot(cam, "net_astronaut_" + p.Id);
            // the screen itself (the menu's overlay: name tags), as the player sees it
            // the view with the menu's overlay (name tags): IMGUI only runs in a window, not in -batchmode
            if (!Application.isBatchMode && SimMenu.Instance != null)
            {
                var grab = SimMenu.Instance.NetScreenShot(dir, "net_screen_" + p.Id);
                for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 3f && grab.MoveNext();) yield return grab.Current;
                Debug.Log($"[NetTest] picture net_screen_{p.Id}.png (with the overlay)");
            }
            // from behind the astronaut, looking at the rover
            var toRover = body.position - at.position; toRover.y = 0;
            toRover = toRover.sqrMagnitude > 0.01f ? toRover.normalized : Vector3.forward;
            cam.transform.position = at.position - toRover * 3f + Vector3.up * 2.0f;
            cam.transform.LookAt(body.position + Vector3.up * 0.5f);
            yield return null;
            Shot(cam, "net_both_" + p.Id);
            break;
        }
        if (net.OwnAstronaut != null)
        {
            f.enabled = false;
            var at = net.OwnAstronaut.transform;
            for (float t = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t < 0.5f;)
            {
                cam.transform.position = at.position + at.forward * 2.6f + Vector3.up * 1.4f;
                cam.transform.LookAt(at.position + Vector3.up * 1.0f);
                yield return null;
            }
            Shot(cam, "net_own");
            // everyone: from above and behind our astronaut, towards the rover
            var toRover = body.position - at.position; toRover.y = 0;
            toRover = toRover.sqrMagnitude > 0.01f ? toRover.normalized : Vector3.forward;
            cam.transform.position = at.position - toRover * 4f + Vector3.up * 3f;
            cam.transform.LookAt((at.position + body.position) / 2);
            yield return null;
            Shot(cam, "net_own_and_rover");
        }
    }

    void Shot(Camera cam, string name)
    {
        int w = Mathf.Max(640, Screen.width), h = Mathf.Max(360, Screen.height);
        var rt = RenderTexture.GetTemporary(w, h, 24);
        var old = cam.targetTexture;
        cam.targetTexture = rt; cam.Render(); cam.targetTexture = old;
        var prev = RenderTexture.active; RenderTexture.active = rt;
        var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
        tex.ReadPixels(new Rect(0, 0, w, h), 0, 0);
        RenderTexture.active = prev;
        RenderTexture.ReleaseTemporary(rt);
        File.WriteAllBytes(Path.Combine(dir, name + ".jpg"), tex.EncodeToJPG(85));
        Destroy(tex);
        Debug.Log($"[NetTest] picture {name}.jpg");
    }

    void Fail(string why)
    {
        Debug.Log("[NetTest] FAIL: " + why);
        Application.Quit(1);
    }
}
