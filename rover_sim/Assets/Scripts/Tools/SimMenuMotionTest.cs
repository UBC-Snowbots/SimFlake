using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEngine;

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
}
