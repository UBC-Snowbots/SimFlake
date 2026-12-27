using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// <c>--motion-test &lt;dir&gt; [--motion-only a,b]</c>: how the view and the menus move, frame by frame at a fixed 1/60 s. Cases that need no window
/// (<c>-batchmode</c> with graphics is enough): <c>follow</c> (drive ahead, stop, point turn, back: camera speed, acceleration, how much
/// the rover shakes in the picture), <c>switch</c> (rover - astronaut - third person - rover - free: the largest jump of the view in one frame),
/// Windowed: <c>menu</c> (open, tabs, a segment, toasts, close; one picture per frame), <c>title</c> (from the title scene). CSV per case, a summary in the log.
/// </summary>
public partial class SimMenu
{
    sealed class CamTrace
    {
        public readonly List<Vector3> pos = new List<Vector3>(); public readonly List<Quaternion> rot = new List<Quaternion>();
        public readonly List<Vector3> body = new List<Vector3>(); public readonly List<Vector2> screen = new List<Vector2>();
        public Transform follow;
        public void Add(Vector3 p, Quaternion r)
        {
            pos.Add(p); rot.Add(r);
            Vector3 b = follow != null ? follow.position : Vector3.zero;
            body.Add(b);
            Vector3 l = Quaternion.Inverse(r) * (b - p);
            screen.Add(l.z > 0.01f ? new Vector2(l.x, l.y) / l.z * 779f : Vector2.zero);     // pixels at 900 lines, 60 deg
        }

        public string Report(int from, int to, float dt)
        {
            float vMax = 0, aMax = 0, jump = 0, turn = 0, aSum = 0, wa = 0, sh = 0; int n = 0;
            for (int i = Mathf.Max(from, 0) + 1; i < to; i++)
            {
                Vector3 v = (pos[i] - pos[i - 1]) / dt;
                vMax = Mathf.Max(vMax, v.magnitude); jump = Mathf.Max(jump, (pos[i] - pos[i - 1]).magnitude); turn = Mathf.Max(turn, Quaternion.Angle(rot[i], rot[i - 1]));
                if (i < 2 || i < from + 2) continue;
                Vector3 a = (v - (pos[i - 1] - pos[i - 2]) / dt) / dt;
                aMax = Mathf.Max(aMax, a.magnitude); aSum += a.sqrMagnitude; n++;
                wa = Mathf.Max(wa, Mathf.Abs(Quaternion.Angle(rot[i], rot[i - 1]) - Quaternion.Angle(rot[i - 1], rot[i - 2])) / dt / dt);
                // shake of the rover in the picture: second difference of where it is on the screen
                Vector2 s = screen[i] - 2 * screen[i - 1] + screen[i - 2];
                sh += s.sqrMagnitude;
            }
            n = Mathf.Max(n, 1);
            // without the 5 ms steps of the physics in it: the mean over 5 frames
            float sm = 0; int sn = 0;
            Vector3 Mean(int i) => (pos[i - 2] + pos[i - 1] + pos[i] + pos[i + 1] + pos[i + 2]) / 5;
            for (int i = Mathf.Max(from, 0) + 3; i < to - 3; i++) { sm = Mathf.Max(sm, ((Mean(i + 1) - 2 * Mean(i) + Mean(i - 1)) / dt / dt).magnitude); sn++; }
            return $"smoothed accel max {sm:0.0}, speed max {vMax:0.00} m/s, accel max {aMax:0.0} rms {Mathf.Sqrt(aSum / n):0.00} m/s2, turn accel max {wa:0} deg/s2, largest step {jump * 100:0.0} cm {turn:0.0} deg, rover shake {Mathf.Sqrt(sh / n):0.00} px";
        }

        public void Save(string path)
        {
            var sb = new StringBuilder("frame,x,y,z,qx,qy,qz,qw,bx,by,bz,sx,sy\n");
            for (int i = 0; i < pos.Count; i++)
                sb.AppendFormat(System.Globalization.CultureInfo.InvariantCulture, "{0},{1:F5},{2:F5},{3:F5},{4:F6},{5:F6},{6:F6},{7:F6},{8:F5},{9:F5},{10:F5},{11:F3},{12:F3}\n",
                    i, pos[i].x, pos[i].y, pos[i].z, rot[i].x, rot[i].y, rot[i].z, rot[i].w, body[i].x, body[i].y, body[i].z, screen[i].x, screen[i].y);
            File.WriteAllText(path, sb.ToString());
        }
    }

    CamTrace trace; bool traceOn;
    // what is really drawn: the pose the view camera has when it renders (a flight moves it only then)
    void TracePost(Camera c)
    {
        if (!traceOn || c != ViewCamera() || traceFrame == Time.frameCount) return;
        traceFrame = Time.frameCount;
        if (CameraFlight.Instance != null && CameraFlight.Instance.Drawn(out var p, out var r)) trace.Add(p, r);
        else trace.Add(c.transform.position, c.transform.rotation);
    }
    int traceFrame = -1;

    // -batchmode doesn't render the view camera by itself: a small render at the end of each frame, so that what is traced is what would be drawn
    IEnumerator TraceLoop()
    {
        var rt = new RenderTexture(64, 36, 16);
        var end = new WaitForEndOfFrame();
        while (true)
        {
            yield return end;
            var cam = ViewCamera();
            if (!traceOn || traceFrame == Time.frameCount || cam == null) continue;
            var t = cam.targetTexture; cam.targetTexture = rt; cam.Render(); cam.targetTexture = t;
        }
    }

    IEnumerator MotionTest(string dir)
    {
        Directory.CreateDirectory(dir);
        string only = Arg("--motion-only") ?? "follow,switch";
        bool Want(string c) => ("," + only + ",").Contains("," + c + ",");
        const float dt = 1f / 60;
        for (int i = 0; i < 90; i++) yield return null;
        Time.captureDeltaTime = dt;
        MotionTestSetup();
        trace = new CamTrace(); Camera.onPostRender += TracePost;
        if (Application.isBatchMode) StartCoroutine(TraceLoop());
        if (Want("title")) yield return MotionTitle(dir);
        if (Want("menu")) yield return MotionMenu(dir);
        if (Want("load")) yield return MotionLoad();
        if (Want("dust")) yield return MotionDust(dir);
        if (Want("net")) MotionNet();
        if (Want("fx")) yield return MotionFx(dir);
        if (Want("wall")) yield return MotionWall(dir);
        if (Want("follow"))
        {
            SetFollow(true);
            for (int i = 0; i < 90; i++) yield return null;
            trace = new CamTrace { follow = rovers[roverIndex] }; traceOn = true;
            string[] name = { "rest", "ahead", "stop", "turn", "arc", "back", "rest2" };
            Vector2[] cmd = { new Vector2(0, 0), new Vector2(1, 0), new Vector2(0, 0), new Vector2(0, 1), new Vector2(1, 0.5f), new Vector2(-1, 0), new Vector2(0, 0) };
            float[] secs = { 0.5f, 3f, 1f, 2f, 3f, 2f, 1f };
            var marks = new List<int>();
            for (int k = 0; k < cmd.Length; k++)
            {
                marks.Add(trace.pos.Count);
                for (float t = 0; t < secs[k]; t += dt) { MotionDrive(cmd[k]); yield return null; }
            }
            marks.Add(trace.pos.Count);
            MotionDrive(Vector2.zero);
            traceOn = false;
            for (int k = 0; k < cmd.Length; k++) Debug.Log($"[motion] follow {name[k]}: {trace.Report(marks[k], marks[k + 1], dt)}");
            Debug.Log($"[motion] follow all: {trace.Report(0, trace.pos.Count, dt)}");
            trace.Save(Path.Combine(dir, "follow.csv"));
        }
        if (Want("switch"))
        {
            SetFollow(true);
            for (int i = 0; i < 90; i++) yield return null;
            var steps = new List<(string, System.Action)>
            {
                ("rover_to_astronaut", CycleControl),
                ("first_to_third", () => { if (Actor.Current is AstronautController a) a.SetView(AstronautController.ViewMode.ThirdPerson); }),
                ("third_to_first", () => { if (Actor.Current is AstronautController a) a.SetView(AstronautController.ViewMode.FirstPerson); }),
                ("astronaut_to_rover", CycleControl),
                ("follow_to_free", () => SetFollow(false)),
                ("free_to_follow", () => SetFollow(true)),
                ("recentre", () => { if (followCam != null && followCam.TryGetComponent(out FollowCamera f)) { f.Recenter(); } }),
            };
            foreach (var (n, go) in steps)
            {
                trace = new CamTrace { follow = rovers.Count > 0 ? rovers[roverIndex] : null }; traceOn = true;
                if (n == "free_to_follow") ViewCamera().transform.position += new Vector3(6, 4, -5);
                for (int i = 0; i < 6; i++) yield return null;
                if (n == "recentre") { followCam.GetComponent<FollowCamera>().Orbit(140, 0); for (int i = 0; i < 3; i++) yield return null; trace.pos.Clear(); trace.rot.Clear(); trace.body.Clear(); trace.screen.Clear(); yield return null; yield return null; }
                go();
                for (int i = 0; i < 60; i++)
                {
                    if (i % 4 == 0 && i < 48 && SystemInfo.graphicsDeviceType != UnityEngine.Rendering.GraphicsDeviceType.Null) yield return Grab(dir, $"{n}_{i:00}");
                    else yield return null;
                }
                traceOn = false;
                Debug.Log($"[motion] {n}: {trace.Report(0, trace.pos.Count, dt)}");
                trace.Save(Path.Combine(dir, n + ".csv"));
            }
        }
        Camera.onPostRender -= TracePost;
        Debug.Log("[motion] done");
        Application.Quit(0);
    }

    // the way from the free camera back to the rover: open, over a low wall, a wall too high to clear, too far. PASS / FAIL per case.
    IEnumerator MotionWall(string dir)
    {
        bool allOk = true;
        trace = new CamTrace(); traceOn = true;      // -batchmode: TraceLoop only renders the view while this is on
        foreach (var (name, away, high) in new[] { ("open", 8f, 0f), ("low_wall", 8f, 2.2f), ("high_wall", 8f, 40f), ("far", 45f, 0f) })
        {
            SetFollow(true);
            for (int i = 0; i < 60; i++) yield return null;
            var cam = ViewCamera().transform; Vector3 home = cam.position, side = Vector3.ProjectOnPlane(cam.right, Vector3.up).normalized;
            SetFollow(false); CameraFlight.Finish();
            Vector3 from = home + side * away; ViewCamera().transform.position = from;
            GameObject wall = null; Bounds box = default;
            if (high > 0)
            {
                wall = GameObject.CreatePrimitive(PrimitiveType.Cube); wall.name = "Motion test wall";
                wall.transform.SetPositionAndRotation(home + side * away * 0.5f + Vector3.up * (high * 0.5f - 1.5f), Quaternion.LookRotation(side));
                wall.transform.localScale = new Vector3(high > 10 ? 80 : 6, high, 0.3f); box = new Bounds(Vector3.zero, Vector3.one);
            }
            for (int i = 0; i < 6; i++) yield return null;
            SetFollow(true);
            bool dissolved = false, inside = false; float settle = -1; Vector3 last = from; float step = 0; int start = Time.frameCount, seen = 0, lastFrame = start;
            for (int i = 0; i < 60; i++)
            {
                if (i % 4 == 0 && i < 32) yield return Grab(dir, $"wall_{name}_{i:00}"); else yield return null;
                yield return new WaitForEndOfFrame();
                var f = CameraFlight.Instance;
                if (f == null || !f.Drawn(out var q, out _)) continue;
                if (f.Dissolve > 0.01f) dissolved = true; else if (seen > 1) step = Mathf.Max(step, (q - last).magnitude / Mathf.Max(1, Time.frameCount - lastFrame));
                last = q; lastFrame = Time.frameCount; seen++;
                if (wall != null && box.Contains(wall.transform.InverseTransformPoint(q))) inside = true;
                if (settle < 0 && !CameraFlight.Flying && f.Dissolve <= 0.01f && seen > 2) settle = (Time.frameCount - start) * Time.captureDeltaTime;
            }
            bool wantDissolve = high > 10 || away > 30, ok = seen > 30 && !inside && dissolved == wantDissolve && settle >= 0 && settle < 0.7f && (last - ViewCamera().transform.position).magnitude < 0.05f;
            allOk &= ok;
            Debug.Log($"[motion] wall {name}: {(ok ? "PASS" : "FAIL")} dissolved {dissolved} (want {wantDissolve}), through the wall {inside}, over after {settle:0.00} s, {seen} pictures, largest step while flying {step * 100:0.0} cm");
            if (wall != null) Destroy(wall);
            yield return null;
        }
        traceOn = false;
        Debug.Log("[motion] wall: " + (allOk ? "PASS" : "FAIL"));
    }

    void MotionDrive(Vector2 c) => Drive(c.x, c.y, false);

    IEnumerator Film(string dir, string name, int frames, int every)
    {
        for (int i = 0; i < frames; i++)
            if (i % every == 0) yield return Grab(dir, $"{name}_{i:00}"); else yield return null;
    }

    IEnumerator MotionMenu(string dir)
    {
        SetFollow(true);
        for (int i = 0; i < 240; i++) yield return null;       // toasts gone
        tab = 1;
        SetOpen(true); yield return Film(dir, "open", 12, 1);
        for (int i = 0; i < 20; i++) yield return null;
        PickTab(3); yield return Film(dir, "tab", 12, 1);
        for (int i = 0; i < 20; i++) yield return null;
        yield return Grab(dir, "rest_tab3");
        SetOpen(false); yield return Film(dir, "close", 12, 1);
        for (int i = 0; i < 30; i++) yield return null;
        Toast("FIRST MESSAGE"); yield return Film(dir, "toast1", 18, 2);
        Toast("SECOND, LONGER MESSAGE"); yield return Film(dir, "toast2", 24, 2);
        for (int i = 0; i < 150; i++) yield return null;
        yield return Film(dir, "toast_out", 60, 5);
        // what it costs: the menu open at rest, real time
        SetOpen(true); PickTab(0);
        for (int i = 0; i < 60; i++) yield return null;
        MeasureGui(true);
        for (int i = 0; i < 200; i++) yield return null;
        Debug.Log("[motion] menu at rest, CONTROLS: " + MeasureGui(false));
        PickTab(1);
        for (int i = 0; i < 60; i++) yield return null;
        MeasureGui(true);
        for (int i = 0; i < 200; i++) yield return null;
        Debug.Log("[motion] menu at rest, CAMERA: " + MeasureGui(false));
        SetOpen(false);
    }

    /// <summary>OnGUI's time and garbage per frame since the last call with true (SimMenu.OnGUI counts while <see cref="guiMeter"/> is on).</summary>
    bool guiMeter; long guiTicks, guiBytes; int guiFrame0;
    string MeasureGui(bool start)
    {
        if (start) { guiMeter = true; guiTicks = guiBytes = 0; guiFrame0 = Time.frameCount; return null; }
        guiMeter = false;
        int n = Mathf.Max(1, Time.frameCount - guiFrame0);
        return $"{guiTicks * 1000.0 / System.Diagnostics.Stopwatch.Frequency / n:0.000} ms, {guiBytes / 1024.0 / n:0.0} KB garbage a frame ({n} frames)";
    }

    IEnumerator MotionTitle(string dir)
    {
        var ts = TitleScreen.Instance;
        if (ts == null) { Debug.LogError("[motion] title: not in the title scene"); yield break; }
        ts.ShowRover(TitleScreen.DefaultRover());
        ts.SetTimeOfDay(SkyEnvironment.TimeOfDay.Sunset);
        for (int i = 0; i < 180; i++) yield return null;
        var steps = new List<(string, System.Action, int, int)>
        {
            ("title_rest", () => { }, 60, 60),
            ("title_push_in", OpenRoverPage, 84, 6),
            ("title_new_rover", () => ts.ShowRover(TitleScreen.RoverByName("mini")), 60, 4),
            ("title_pull_out", () => CloseTitlePages(), 84, 6),
            ("title_interrupted", OpenRoverPage, 18, 18),
            ("title_interrupted_back", () => CloseTitlePages(), 84, 84),
            ("title_worlds", () => worldPicker = true, 14, 1),
            ("title_worlds_close", () => worldPicker = false, 14, 1),
            ("title_night", () => PickTitleTime((int)SkyEnvironment.TimeOfDay.Night), 96, 8),
            ("title_sunrise", () => PickTitleTime((int)SkyEnvironment.TimeOfDay.Sunrise), 96, 8),
        };
        var all = new CamTrace(); trace = all; traceOn = true;
        foreach (var (n, go, frames, every) in steps)
        {
            int from = all.pos.Count;
            go();
            yield return Film(dir, n, frames, every);
            Debug.Log($"[motion] {n}: {all.Report(from - 1, all.pos.Count, 1f / 60)}");
        }
        traceOn = false;
        all.Save(Path.Combine(dir, "title.csv"));
    }

    // ------------------------------------------------------------------ multiplayer: what a client shows of a known motion

    // A hand's motion (0.3 m at 1 Hz, turning 60 deg) at 30 Hz with 5 ms of jitter in when it is taken, shown 0.1 s later at 60 Hz: how far off, how jerky.
    void MotionNet()
    {
        Vector3 P(double t) => new Vector3(0.3f * Mathf.Sin(2 * Mathf.PI * (float)t), 0.1f * Mathf.Sin(4.4f * Mathf.PI * (float)t), (float)t);
        Quaternion R(double t) => Quaternion.Euler(0, 60 * Mathf.Sin(2 * Mathf.PI * (float)t), 0);
        const double tick = 1.0 / 30, dt = 1.0 / 60;
        void Run(string name, Action<double> add, Func<double, (Vector3, Quaternion)> show)
        {
            var rng = new System.Random(5);
            double next = 0; float err = 0, errR = 0, jerk = 0, turn = 0; var p = new List<Vector3>(); var r = new List<Quaternion>();
            for (double now = 0; now < 6; now += dt)
            {
                while (next <= now) { add(next + 0.005 * rng.NextDouble()); next += tick; }
                if (now < 0.5) continue;
                double rt = now - 0.1; var (a, b) = show(rt);
                err = Mathf.Max(err, (a - P(rt)).magnitude); errR = Mathf.Max(errR, Quaternion.Angle(b, R(rt)));
                p.Add(a); r.Add(b);
            }
            for (int i = 2; i < p.Count; i++)
            {
                jerk = Mathf.Max(jerk, ((p[i] - 2 * p[i - 1] + p[i - 2]) / (float)(dt * dt)).magnitude);
                turn = Mathf.Max(turn, Mathf.Abs(Quaternion.Angle(r[i], r[i - 1]) - Quaternion.Angle(r[i - 1], r[i - 2])) / (float)(dt * dt));
            }
            Debug.Log($"[motion] net {name}: off by max {err * 1000:0.0} mm {errR:0.00} deg, accel max {jerk:0.0} m/s2 {turn:0} deg/s2");
        }
        bool was = SimFlake.Net.PoseCurve.Linear;
        Run("the motion itself", t => { }, rt => (P(rt), R(rt)));
        foreach (bool lin in new[] { true, false })
        {
            SimFlake.Net.PoseCurve.Linear = lin;
            var buf = new SimFlake.Net.SnapshotBuffer(); var op = new Vector3[1]; var or = new Quaternion[1];
            Run(lin ? "straight pieces" : "curve", t => { var s = buf.Rent(1); s.t = t; s.pos[0] = P(t); s.rot[0] = R(t); buf.Add(s); }, rt => { buf.Sample(rt, op, or); return (op[0], or[0]); });
            var tr = new SimFlake.Net.NetPoseTrack();
            Run(lin ? "track, straight" : "track, curve", t => tr.Add(t, P(t), R(t)), rt => { tr.Sample(rt, out var a, out var b); return (a, b); });
            // cost: an astronaut's worth of bones
            const int bones = 60; var b2 = new SimFlake.Net.SnapshotBuffer(); var p2 = new Vector3[bones]; var r2 = new Quaternion[bones];
            for (int i = 0; i < 12; i++) { var s = b2.Rent(bones); s.t = i * tick; for (int k = 0; k < bones; k++) { s.pos[k] = P(i * tick + k); s.rot[k] = R(i * tick + k); } b2.Add(s); }
            var sw = System.Diagnostics.Stopwatch.StartNew();
            for (int i = 0; i < 2000; i++) b2.Sample(0.1 + 0.0001 * i, p2, r2);
            Debug.Log($"[motion] net {(lin ? "straight" : "curve")}: {sw.Elapsed.TotalMilliseconds / 2000 * 1000:0.0} us for 60 bones");
        }
        // as it was until 2026-12: a track kept the last two poses, both newer than what is to be shown
        var last = new List<double>();
        Run("track, last two only (old)", t => last.Add(t), rt => { double t = last[Mathf.Max(0, last.Count - 2)]; return (P(t), R(t)); });
        SimFlake.Net.PoseCurve.Linear = was;
    }

    // ------------------------------------------------------------------ to another world and back: how long, and how long the picture stands still

    IEnumerator MotionLoad()
    {
        float cap = Time.captureDeltaTime; Time.captureDeltaTime = 0;
        int here = SceneManager.GetActiveScene().buildIndex;
        for (int k = 0; k < 4; k++)
        {
            bool cover = k >= 2; var sw = System.Diagnostics.Stopwatch.StartNew(); double last = 0, longest = 0; int frames = 0;
            if (cover) { StartCoroutine(LoadBehindVeil(here, true)); yield return null; }
            else { SimFlake.Ros.RosConnection.ResetForSceneChange(); SceneManager.LoadScene(here); }
            for (int after = 0; after < 5;)
            {
                yield return null; frames++;
                double now = sw.Elapsed.TotalMilliseconds; longest = Math.Max(longest, now - last); last = now;
                if (!loading) after++;
            }
            Debug.Log($"[motion] load {(cover ? "behind the cover" : "at once (as before)")}, {(k % 2 == 0 ? "first" : "again")}: {last / 1000:0.00} s to the new world, picture stands still for {longest / 1000:0.00} s at most, {frames} frames");
            for (int i = 0; i < 120; i++) yield return null;
        }
        Time.captureDeltaTime = cap;
    }

    // ------------------------------------------------------------------ the wheels' dust: ahead, a point turn, stop; what it costs

    IEnumerator MotionDust(string dir)
    {
        SetFollow(true);
        for (int i = 0; i < 90; i++) yield return null;
        foreach (int level in new[] { 1, 2 })
        {
            WheelDust.Level = level; WheelDust.Ticks = 0; WheelDust.Frames = WheelDust.Puffs = 0;
            for (int i = 0; i < 420; i++)
            {
                MotionDrive(i < 180 ? new Vector2(1.2f, 0) : i < 330 ? new Vector2(0, 1.4f) : Vector2.zero);
                yield return new WaitForEndOfFrame();
                if (i % 35 == 34) ScreenCapture.CaptureScreenshot(Path.Combine(dir, $"dust{level}_{i:000}.png"));
                if (i == 300) DustSeenBy();
                yield return null;
            }
            Debug.Log($"[motion] dust level {level}: {WheelDust.Puffs} puffs in 7 s, {WheelDust.Ticks * 1000.0 / System.Diagnostics.Stopwatch.Frequency / Mathf.Max(1, WheelDust.Frames):0.0000} ms a frame");
        }
        WheelDust.Level = 1;
    }

    // The same picture with and without the dust, by the view camera and by another one standing in the same place (as a sensor camera would)
    void DustSeenBy()
    {
        var view = ViewCamera(); var dust = GameObject.Find("Wheel dust")?.GetComponentInChildren<ParticleSystemRenderer>();
        if (dust == null) { Debug.Log("[motion] dust: none to look at"); return; }
        var rt = new RenderTexture(640, 360, 24); var tex = new Texture2D(640, 360, TextureFormat.RGB24, false);
        var other = new GameObject("like a sensor camera").AddComponent<Camera>(); other.CopyFrom(view); other.enabled = false;
        Color32[] Shot(Camera c)
        {
            var was = c.targetTexture; c.targetTexture = rt; c.Render(); c.targetTexture = was;
            RenderTexture.active = rt; tex.ReadPixels(new Rect(0, 0, 640, 360), 0, 0); RenderTexture.active = null; return tex.GetPixels32();
        }
        string Compare(Camera c)
        {
            dust.enabled = true; var a = Shot(c); dust.enabled = false; var b = Shot(c); dust.enabled = true;
            int n = 0, most = 0; for (int i = 0; i < a.Length; i++) { int d = Mathf.Abs(a[i].r - b[i].r) + Mathf.Abs(a[i].g - b[i].g) + Mathf.Abs(a[i].b - b[i].b); if (d > 3) n++; most = Mathf.Max(most, d); }
            return $"{n} pixels, most {most}";
        }
        Debug.Log($"[motion] dust ({dust.GetComponent<ParticleSystem>().particleCount} puffs) changes the view by {Compare(view)}; another camera in the same place by {Compare(other)}");
        Destroy(other.gameObject); Destroy(rt); Destroy(tex);
    }

    // ------------------------------------------------------------------ sparks, smoke, dust

    IEnumerator MotionFx(string dir)
    {
        SetFollow(true); yield return null; yield return null; SetFollow(false);
        var cam = ViewCamera();
        foreach (var b in cam.GetComponents<MonoBehaviour>()) if (b is FollowCamera || b is FreeFlyCamera || b is CameraOrbit) b.enabled = false;
        Vector3 at = rovers[roverIndex].transform.position + new Vector3(12, 0, 0);
        if (Physics.Raycast(at + Vector3.up * 50, Vector3.down, out var hit, 200)) at = hit.point;
        var holder = new GameObject("fx").transform; holder.position = at + Vector3.up * 0.5f;
        cam.transform.position = at + new Vector3(0, 0.75f, -2.6f); cam.transform.LookAt(at + Vector3.up * 0.55f);
        float fov = cam.fieldOfView; cam.fieldOfView = 45;
        var fly = new List<GameObject>();
        var soil = new Color(0.62f, 0.52f, 0.4f);
        var cases = new List<(string, Action, int, int)>
        {
            ("sparks", () => DamageEffects.Sparks(holder.position, new Vector3(1, 0.6f, 0), 14), 36, 3),
            ("dust", () => { for (int i = 0; i < 9; i++) DamageEffects.Dust(at + new Vector3(Mathf.Sin(i * 2.4f), 0, Mathf.Cos(i * 2.4f)) * 0.03f * i, hit.normal, soil); }, 96, 8),
            ("burst", () => DamageEffects.Burst(holder.position, 0.3f), 144, 12),
            ("shorting", () => fly.Add(DamageEffects.SparkFountain(holder, Vector3.zero, 2f)), 60, 5),
            ("smoke_light", () => fly.Add(DamageEffects.Smoke(holder, Vector3.zero, 0.2f)), 264, 24),
            ("smoke_dark", () => fly.Add(DamageEffects.Smoke(holder, Vector3.zero, 0.45f, true)), 264, 24),
            ("fire", () => fly.Add(DamageEffects.Fire(holder, Vector3.zero, 0.25f)), 120, 10),
        };
        foreach (var (n, go, frames, each) in cases)
        {
            for (int i = 0; i < 20; i++) yield return null;
            // warm, then the cost of the call itself
            long g0 = GC.GetTotalMemory(false); var sw = System.Diagnostics.Stopwatch.StartNew();
            go();
            double ms = sw.Elapsed.TotalMilliseconds; long g1 = GC.GetTotalMemory(false);
            int count = 0, systems = 0;
            for (int i = 0; i < frames; i++)
            {
                yield return new WaitForEndOfFrame();
                if (i % each == 0) ScreenCapture.CaptureScreenshot(Path.Combine(dir, $"fx_{n}_{i:000}.png"));
                if (i == 1) foreach (var ps in FindObjectsOfType<ParticleSystem>()) { if (ps.particleCount > 0) systems++; count += ps.particleCount; }
                yield return null;
            }
            Debug.Log($"[motion] fx {n}: made in {ms:0.000} ms, {Mathf.Max(0, g1 - g0) / 1024f:0.0} KB; {count} particles in {systems} systems");
            foreach (var g in fly) Destroy(g); fly.Clear();
            for (int i = 0; i < 60; i++) yield return null;
        }
        // nine pellets on metal, ten times over
        double all = 0; for (int k = 0; k < 10; k++) { var sw = System.Diagnostics.Stopwatch.StartNew(); for (int i = 0; i < 9; i++) DamageEffects.Sparks(holder.position, Vector3.up, 14); all += sw.Elapsed.TotalMilliseconds; yield return null; yield return null; }
        Debug.Log($"[motion] fx nine pellets on metal: {all / 10:0.000} ms");
        cam.fieldOfView = fov; Destroy(holder.gameObject);
    }
}
