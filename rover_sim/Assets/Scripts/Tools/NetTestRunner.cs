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
    }

    bool discover;
    float swapAt = -1, hostStart = -1;
    string worldAfter;

    /// <summary><c>--net-discover</c>: look for hosts on the local networks for 6 s, log them, exit 0 if any answered.</summary>
    IEnumerator Discover()
    {
        var s = NetSession.Ensure();
        for (float t0 = Time.realtimeSinceStartup; Time.realtimeSinceStartup - t0 < 6f;) { s.Browse(); yield return null; }
        foreach (var f in s.Discovered)
            Debug.Log($"[NetTest] found host '{f.Host}' at {f.Address}:{f.Port}, world '{f.World}', {f.Players} in, protocol {f.Protocol}");
        Debug.Log($"[NetTest] discovery: {s.Discovered.Count} host(s) answered");
        Application.Quit(s.Discovered.Count > 0 ? 0 : 1);
    }

    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }

    IEnumerator Start()
    {
        if (hostLog != null)
        {
            hostCsv = new StreamWriter(hostLog) { AutoFlush = false };
            hostCsv.WriteLine("host_time,rover_x,rover_y,rover_z,rover_yaw,astro_x,astro_y,astro_z");
            while (NetSession.Instance == null) yield return null;
            NetSession.Instance.SnapshotSent += LogHost;
        }
        if (discover) { yield return Discover(); yield break; }
        if (dir != null) yield return ClientTest();
    }

    void Update()
    {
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

    void LogHost(double t)
    {
        var root = NetRover.FindRoot();
        if (root == null || hostCsv == null) return;
        var body = RoverSwap.Body(root);
        Vector3 a = Vector3.positiveInfinity;
        foreach (var act in Actor.All) if (act != null) { a = act.transform.position; break; }
        hostCsv.WriteLine(string.Format(IC, "{0:F4},{1:F4},{2:F4},{3:F4},{4:F2},{5:F4},{6:F4},{7:F4}", t,
            body.position.x, body.position.y, body.position.z, body.eulerAngles.y, a.x, a.y, a.z));
    }

    void OnApplicationQuit() { if (hostCsv != null) { hostCsv.Flush(); hostCsv.Dispose(); hostCsv = null; } }

    // ------------------------------------------------------------ client

    IEnumerator ClientTest()
    {
        Directory.CreateDirectory(dir);
        float seconds = float.TryParse(Arg("--net-test-seconds"), NumberStyles.Float, IC, out float s) ? s : 15f;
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
        }
        float dur = Time.realtimeSinceStartup - r0;
        File.WriteAllText(Path.Combine(dir, "client.csv"), csv.ToString());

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

        if (SystemInfo.graphicsDeviceType != UnityEngine.Rendering.GraphicsDeviceType.Null) yield return Pictures(net);

        bool pass = sameKind && rover.Missing == 0 && rover.LinkCount > 0 && rate > NetProtocol.SnapshotHz * 0.8f && interpShare > 0.9f && missingBones == 0;
        Debug.Log($"[NetTest] {(pass ? "PASS" : "FAIL")}");
        net.Leave(false);
        yield return null;
        Application.Quit(pass ? 0 : 1);
    }

    IEnumerator Pictures(NetSession net)
    {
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
            // from behind the astronaut, looking at the rover
            var toRover = body.position - at.position; toRover.y = 0;
            toRover = toRover.sqrMagnitude > 0.01f ? toRover.normalized : Vector3.forward;
            cam.transform.position = at.position - toRover * 3f + Vector3.up * 2.0f;
            cam.transform.LookAt(body.position + Vector3.up * 0.5f);
            yield return null;
            Shot(cam, "net_both_" + p.Id);
            break;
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
