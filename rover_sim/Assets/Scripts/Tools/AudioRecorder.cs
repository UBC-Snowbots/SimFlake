using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;

/// <summary>
/// Records what the sound model makes while the scene's rover runs a fixed drive (idle, slow, stop, point turn, fast,
/// brake, reverse) and, if the scene has an arm, an arm routine. Two ways:
///   <c>--audio-record &lt;dir&gt;</c> (works in -batchmode, also -nographics): renders every <see cref="SoundEmitter"/>'s synth
///     offline in simulation time to a virtual microphone beside the rover (1/r, simple stereo pan). Writes mix.wav,
///     one wav per part (stem_*.wav), segments.csv (times, physics numbers, level per part) and log lines [AudioRecorder].
///   <c>--audio-capture &lt;dir&gt;</c> (a normal windowed run): the real Unity audio path. Puts the main camera at the same
///     microphone spot and records the AudioListener's output (capture.wav). Checks the spatialisation trick works.
/// Options: <c>--audio-mic-distance 3</c> (m, beside the rover), <c>--audio-mic-at x,y,z</c> (stands there instead), <c>--audio-record-at x,z --audio-record-heading deg</c>,
/// <c>--audio-record-speeds slow,fast</c> (m/s), <c>--audio-scene &lt;name&gt;</c> (load that scene of the build first).
/// <c>--audio-record-passive</c>: drives nothing, records whatever another run does (e.g. <c>--arm-soil</c>) until the player quits; adds
/// <c>src_&lt;kind&gt;.wav</c> per kind of source (WheelSound, StepperSound, SoilScrapeSound, ...) and <c>arm_trace.csv</c> (the gripper in the soil, per step).
/// </summary>
[DefaultExecutionOrder(1000)]   // after the wheels and arm have updated the synth targets this step
public class AudioRecorder : MonoBehaviour
{
    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static float F(string n, float def) => float.TryParse(Arg(n), NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ? v : def;
    static string Fmt(float v) => v.ToString("0.###", CultureInfo.InvariantCulture);

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (Arg("--audio-listen") != null) ListenerCapture.Attach(Arg("--audio-listen"));
        if (Arg("--audio-record") == null && Arg("--audio-capture") == null) return;
        string scene = Arg("--audio-scene");
        if (scene != null && UnityEngine.SceneManagement.SceneManager.GetActiveScene().name != scene)
        {
            UnityEngine.SceneManagement.SceneManager.sceneLoaded += (s, m) => { if (s.name == scene) new GameObject("Audio Recorder").AddComponent<AudioRecorder>(); };
            UnityEngine.SceneManagement.SceneManager.LoadScene(scene);
            return;
        }
        TitleScreen.DeferIfTitle(() => new GameObject("Audio Recorder").AddComponent<AudioRecorder>());
    }

    const int SR = 48000;
    string dir;
    bool offline;
    Transform body;
    MotorController mc;
    ArmController arm;
    float micDistance;
    Vector3 micPos, micRight; Vector3? micAt;

    // offline buffers
    readonly List<float> left = new List<float>(), right = new List<float>();
    readonly List<float>[] stems = new List<float>[SimAudio.PartCount];
    float[] mono = new float[0];
    float[][] stemBuf;
    double rendered;

    // per-segment stats
    class Segment
    {
        public string name; public float t0, t1, v, w;
        public double[] sq = new double[SimAudio.PartCount]; public double sqMix; public long n;
        public double rpm, current, torque, speed, soundW0, soundW1, soundW2, soundW3; public int steps, knocks0, impacts0, knocks1, impacts1;
        public string ground = "";
    }
    readonly List<Segment> segments = new List<Segment>();
    StringBuilder trace;   // --audio-trace: wheel 0 every step
    Dictionary<string, List<float>> passive;   // --audio-record-passive: each kind of source on its own
    StringBuilder armTrace; int traceN;
    int earT;
    readonly System.Diagnostics.Stopwatch renderWatch = new System.Diagnostics.Stopwatch();
    Segment seg;

    IEnumerator Start()
    {
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;     // a rover picked on the title screen is swapped in first
        offline = Arg("--audio-record") != null;
        dir = Arg(offline ? "--audio-record" : "--audio-capture");
        Directory.CreateDirectory(dir);
        micDistance = F("--audio-mic-distance", 3f);
        if (Arg("--audio-mic-at") is string ma) { var q = ma.Split(',').Select(x => float.Parse(x, CultureInfo.InvariantCulture)).ToArray(); micAt = new Vector3(q[0], q[1], q[2]); }
        if (Environment.GetCommandLineArgs().Contains("--audio-trace")) trace = new StringBuilder("segment,t,load_physx,load_soil,torque,speed,current,v_long,v_lat,v_surf,hx,hy,hz,collider,ground_loss_W,rolling_resistance_N,slip_loss_W,traction,Taxle\n");
        for (int i = 0; i < stems.Length; i++) stems[i] = new List<float>();
        stemBuf = new float[SimAudio.PartCount][];

        mc = FindObjectOfType<MotorController>();
        arm = FindObjectOfType<ArmController>();
        if (mc != null) body = mc.GetComponentsInChildren<ArticulationBody>().First(b => b.isRoot).transform;
        else if (arm != null) body = arm.transform;
        if (body == null) { Debug.LogError("[AudioRecorder] nothing to record (no rover, no arm)"); Application.Quit(1); yield break; }
        if (mc != null && Arg("--audio-record-at") != null) Teleport();
        if (offline && Environment.GetCommandLineArgs().Contains("--audio-record-passive"))
        {
            passive = new Dictionary<string, List<float>>();
            armTrace = new StringBuilder("t,soil_force_N,shear_W,press_W,scrape_sound_W,stepper_sound_W\n");
            Debug.Log($"[AudioRecorder] passive: recording until the player quits, mic {micDistance} m to the side");
            BeginSegment("passive", 0, 0);
            Application.quitting += () => { EndSegment(); Write(null); WritePassive(); Debug.Log("[AudioRecorder] done: " + dir); };
            yield break;
        }

        ListenerCapture capture = null;
        if (!offline)
        {
            var cam = Camera.main;
            if (cam == null) { Debug.LogError("[AudioRecorder] --audio-capture needs a MainCamera"); Application.Quit(1); yield break; }
            foreach (var b in cam.GetComponents<MonoBehaviour>()) if (b is FreeFlyCamera || b is FollowCamera || b is CameraOrbit) b.enabled = false;
            var listener = FindObjectOfType<AudioListener>();
            if (listener == null) listener = cam.gameObject.AddComponent<AudioListener>();
            capture = listener.gameObject.AddComponent<ListenerCapture>();
            Debug.Log($"[AudioRecorder] capturing the AudioListener on {listener.name} at {AudioSettings.outputSampleRate} Hz, {AudioSettings.speakerMode}");
        }

        var wait = new WaitForFixedUpdate();
        if (mc != null)
        {
            var dw = mc.GetComponentsInChildren<DriveWheel>();
            float top = dw.Length > 0 && dw[0].motor != null ? dw[0].motor.NoLoadWheelSpeed * dw[0].Radius : 1f;
            var sp = Arg("--audio-record-speeds")?.Split(',');
            float slow = sp != null ? float.Parse(sp[0], CultureInfo.InvariantCulture) : Mathf.Min(0.5f, 0.4f * top);
            float fast = sp != null && sp.Length > 1 ? float.Parse(sp[1], CultureInfo.InvariantCulture) : Mathf.Min(1.5f, 0.85f * top);
            Debug.Log($"[AudioRecorder] rover {mc.transform.root.name}: top {top:0.00} m/s, drives at {slow:0.00} and {fast:0.00} m/s, mic {micDistance} m to the side");
            var plan = new (string, float, float, float)[]
            {
                ("settle", 2.5f, 0, 0), ("slow", 6f, slow, 0), ("stop", 2f, 0, 0), ("turn", 4f, 0, 0.6f), ("stop2", 1.5f, 0, 0),
                ("fast", 6f, fast, 0), ("brake", 2.5f, 0, 0), ("reverse", 3f, -slow, 0), ("end", 1.5f, 0, 0),
            };
            foreach (var (name, dur, v, w) in plan)
            {
                BeginSegment(name, v, w);
                var cmd = new geometry_msgs.msg.Twist(); cmd.linear.x = v; cmd.angular.z = w;
                for (float t = 0; t < dur; t += Time.fixedDeltaTime) { mc.CmdVelCallback(cmd); yield return wait; }
            }
        }
        if (arm != null)
        {
            // each axis jogs out and back, then the shoulder pushes into the ground/limit to stall
            for (int ax = 0; ax < ArmController.NUM_CMD; ax++)
            {
                float speed = ax == 1 ? 8f : ax == ArmController.EE ? 30f : 20f;
                BeginSegment("arm_" + ax + "_out", speed, ax);
                Jog(ax, speed);
                for (float t = 0; t < 1.5f; t += Time.fixedDeltaTime) yield return wait;
                BeginSegment("arm_" + ax + "_back", -speed, ax);
                Jog(ax, -speed);
                for (float t = 0; t < 1.5f; t += Time.fixedDeltaTime) yield return wait;
                Jog(ax, 0);
            }
            BeginSegment("arm_stall", 40, 6);
            Jog(ArmController.EE, 60);    // close the gripper past its stop (+122 deg): stalls there and loses steps
            for (float t = 0; t < 3.5f; t += Time.fixedDeltaTime) yield return wait;
            Jog(ArmController.EE, 0);
            BeginSegment("arm_end", 0, 0);
            for (float t = 0; t < 1f; t += Time.fixedDeltaTime) yield return wait;
        }
        EndSegment();
        if (capture != null) capture.Stop();
        Write(capture);
        Debug.Log("[AudioRecorder] done: " + dir);
        Application.Quit(0);
    }

    void Jog(int axis, float degPerSec)
    {
        var m = new rover_msgs.msg.ArmCommand { cmd_type = (byte)'V', velocities = new double[ArmController.NUM_CMD] };
        for (int i = 0; i < m.velocities.Length; i++) m.velocities[i] = double.NaN;
        m.velocities[axis] = degPerSec;
        arm.ArmCommandCallback(m);
    }

    void Teleport()
    {
        var xz = Arg("--audio-record-at").Split(',');
        float x = float.Parse(xz[0], CultureInfo.InvariantCulture), z = float.Parse(xz[1], CultureInfo.InvariantCulture);
        float GroundY(Vector3 p) { foreach (var t in Terrain.activeTerrains) { var o = t.transform.position; var sz = t.terrainData.size; if (p.x >= o.x && p.z >= o.z && p.x <= o.x + sz.x && p.z <= o.z + sz.z) return t.SampleHeight(p) + o.y; } return 0; }
        var rb = body.GetComponent<ArticulationBody>();
        float clearance = body.position.y - GroundY(body.position);
        var to = new Vector3(x, 0, z); to.y = GroundY(to) + clearance + 0.1f;
        var bodyToHeading = Quaternion.Inverse(Quaternion.Inverse(mc.transform.root.rotation) * body.rotation);
        float yaw = F("--audio-record-heading", (body.rotation * bodyToHeading).eulerAngles.y);
        rb.TeleportRoot(to, Quaternion.Euler(0, yaw, 0) * Quaternion.Inverse(bodyToHeading));
        rb.velocity = Vector3.zero; rb.angularVelocity = Vector3.zero;
    }

    void BeginSegment(string name, float v, float w)
    {
        EndSegment();
        seg = new Segment { name = name, t0 = Time.time, v = v, w = w };
        segments.Add(seg);
    }

    void EndSegment() { if (seg != null) seg.t1 = Time.time; }

    // the microphone: beside the rover at ear height, looking at it, following it (like a person walking along)
    void UpdateMic()
    {
        if (micAt != null)
        {
            micPos = micAt.Value; micRight = Vector3.right;
            return;
        }
        Vector3 c = body.position;
        Vector3 side = Vector3.ProjectOnPlane(mc != null ? body.right : body.forward, Vector3.up).normalized;
        if (side.sqrMagnitude < 0.5f) side = Vector3.right;
        Vector3 target = c + side * micDistance + Vector3.up * 1.2f;
        micPos = micPos == Vector3.zero ? target : Vector3.Lerp(micPos, target, 0.02f);
        Vector3 look = (c - micPos).normalized;
        micRight = Vector3.Cross(Vector3.up, look).normalized;
        if (!offline && Camera.main != null) Camera.main.transform.SetPositionAndRotation(micPos, Quaternion.LookRotation(look));
    }

    void FixedUpdate()
    {
        if (body == null) return;
        UpdateMic();
        if (seg != null) Stats();
        if (!offline) return;
        double target = Time.fixedTime * SR;
        int n = (int)(target - rendered);
        if (n <= 0) return;
        rendered += n;
        if (mono.Length < n) mono = new float[n];
        for (int k = 0; k < stemBuf.Length; k++) if (stemBuf[k] == null || stemBuf[k].Length < n) stemBuf[k] = new float[n];
        var l = new float[n]; var r = new float[n];
        var st = new float[SimAudio.PartCount][];
        for (int k = 0; k < st.Length; k++) st[k] = new float[n];
        foreach (var e in SoundEmitter.All)
        {
            for (int k = 0; k < stemBuf.Length; k++) Array.Clear(stemBuf[k], 0, n);
            renderWatch.Start();
            e.RenderOffline(mono, n, SR, stemBuf);
            renderWatch.Stop();
            Vector3 d = e.transform.position - micPos;
            float dist = Mathf.Max(d.magnitude, 1f), g = 1f / dist;
            float pan = Mathf.Clamp(Vector3.Dot(d.normalized, micRight), -1, 1);
            float gl = g * Mathf.Cos((pan + 1) * Mathf.PI / 4), gr = g * Mathf.Sin((pan + 1) * Mathf.PI / 4);
            for (int i = 0; i < n; i++) { l[i] += mono[i] * gl * 1.4142f; r[i] += mono[i] * gr * 1.4142f; }
            for (int k = 0; k < st.Length; k++) { var s = stemBuf[k]; var o = st[k]; for (int i = 0; i < n; i++) o[i] += s[i] * g; }
            if (passive != null)
            {
                string kind = e.GetType().Name;
                if (!passive.TryGetValue(kind, out var src)) { src = new List<float>(); passive[kind] = src; }
                while (src.Count < left.Count) src.Add(0);      // (a source that started late: silence before it)
                if (src.Count == left.Count) for (int i = 0; i < n; i++) src.Add(mono[i] * g);
                else for (int i = 0; i < n; i++) src[left.Count + i] += mono[i] * g;      // another of the same kind, this chunk
            }
        }
        // the new sources: the same mixer the player hears, its ears at the microphone
        SimAudio.Sync(1000);
        var ear = SimAudio.Mixer.ear; ear.pos = micPos; ear.right = micRight; ear.helmet = 0;
        if (earT++ % 50 == 0) { ear.hard = SimAudio.Hardness(SimAudio.GroundAt(micPos)); SimAudio.SenseRoom(micPos); }
        SimAudio.Mixer.ear = ear;
        if (passive != null)
            foreach (var e in SoundSource.All) if (e.Emitter.capture == null) e.Emitter.capture = new List<float>();
        var nl = new float[n]; var nr = new float[n]; var ns = new float[SimAudio.PartCount][];
        for (int k = 0; k < ns.Length; k++) ns[k] = new float[n];
        renderWatch.Start(); SimAudio.Mixer.Render(nl, nr, n, SR, ns); renderWatch.Stop();
        for (int i = 0; i < n; i++) { l[i] += nl[i]; r[i] += nr[i]; }
        for (int k = 0; k < ns.Length; k++) for (int i = 0; i < n; i++) st[k][i] += ns[k][i];
        if (passive != null)
            foreach (var e in SoundSource.All)
            {
                var c = e.Emitter.capture; string kind = e.GetType().Name + (e is OneShotSource ? "_" + e.name.Replace("Sound (", "").TrimEnd(')').Replace(' ', '_') : "");
                if (!passive.TryGetValue(kind, out var src)) passive[kind] = src = new List<float>();
                while (src.Count < left.Count) src.Add(0);
                for (int i = 0; i < n; i++) { float v = i < c.Count ? c[i] : 0; if (left.Count + i < src.Count) src[left.Count + i] += v; else src.Add(v); }
                c.Clear();
            }
        if (armTrace != null)
        {
            float shear = 0, press = 0, sw = 0, stepW = 0, force = 0;
            foreach (var e in SoundSource.All)
            {
                if (e is SoilScrapeSound sc) { shear += sc.ShearW; press += sc.PressW; sw += sc.LastWatts; }
                else if (e is StepperSound ss) stepW += ss.LastWatts;
            }
            if (arm == null && traceN++ % 50 == 0) arm = FindObjectOfType<ArmController>();     // (mounted after the recorder started)
            var ais = arm != null ? arm.GetComponent<ArmInSoil>() : null;
            if (ais != null) force = ais.SoilForce.magnitude;
            armTrace.Append(Fmt(Time.fixedTime)).Append(',').Append(Fmt(force)).Append(',').Append(Fmt(shear)).Append(',').Append(Fmt(press)).Append(',')
                    .Append(sw.ToString("0.###e0", CultureInfo.InvariantCulture)).Append(',').Append(stepW.ToString("0.###e0", CultureInfo.InvariantCulture)).Append('\n');
        }
        left.AddRange(l); right.AddRange(r);
        for (int k = 0; k < st.Length; k++) stems[k].AddRange(st[k]);
        if (seg != null)
        {
            for (int k = 0; k < st.Length; k++) { double s = 0; foreach (var x in st[k]) s += x * x; seg.sq[k] += s; }
            double m = 0; for (int i = 0; i < n; i++) m += 0.5 * (l[i] * l[i] + r[i] * r[i]); seg.sqMix += m;
            seg.n += n;
        }
    }

    void Stats()
    {
        if (mc == null) return;
        var w = mc.GetComponentsInChildren<DriveWheel>().FirstOrDefault();
        if (w == null || w.motor == null) return;
        if (trace != null) trace.AppendLine(string.Join(",", seg.name, Fmt(Time.fixedTime), Fmt(w.Contact.normalForce), Fmt(w.Soil.load), Fmt(w.OutputTorque), Fmt(w.Speed), Fmt(w.MotorCurrent), Fmt(w.Contact.longitudinalVelocity), Fmt(w.Contact.lateralVelocity), Fmt(w.Contact.surfaceSpeed), Fmt(w.HubWorld.x), Fmt(w.HubWorld.y), Fmt(w.HubWorld.z), w.Contact.ground != null ? w.Contact.ground.name : "-", Fmt(w.GetComponentInChildren<WheelSound>()?.GroundLossW ?? 0), Fmt(w.GetComponentInChildren<WheelSound>()?.RollingResistanceN ?? 0), Fmt(w.GetComponentInChildren<WheelSound>()?.SlipLossW ?? 0), Fmt(w.Soil.traction), Fmt(Vector3.Dot(w.Soil.torque, w.AxisWorld))));
        seg.rpm += Mathf.Abs(w.Speed) * w.motor.gearRatio * 30 / Mathf.PI;
        seg.current += Mathf.Abs(w.MotorCurrent);
        seg.torque += Mathf.Abs(w.OutputTorque);
        seg.speed += Mathf.Abs(w.Contact.longitudinalVelocity);
        var ws = w.GetComponentInChildren<WheelSound>();
        int kn = 0, im = 0;
        foreach (var x in mc.GetComponentsInChildren<WheelSound>()) { kn += x.Knocks; im += x.Impacts; }
        if (seg.steps == 0) { seg.knocks0 = kn; seg.impacts0 = im; }
        seg.knocks1 = kn; seg.impacts1 = im;
        if (ws != null) { seg.soundW0 += ws.SoundWatts[0]; seg.soundW1 += ws.SoundWatts[1]; seg.soundW2 += ws.SoundWatts[2]; seg.soundW3 += ws.SoundWatts[3]; }
        var g = w.Soil.grounded ? w.Soil.ground : w.Contact.groundSpec;
        if (g != null && !seg.ground.Contains(g.name)) seg.ground += (seg.ground.Length > 0 ? "+" : "") + g.name;
        seg.steps++;
    }

    void Write(ListenerCapture capture)
    {
        var csv = new StringBuilder("segment,t0,t1,cmd_v,cmd_w,ground,wheel0_motor_rpm,wheel0_current_A,wheel0_torque_Nm,wheel0_speed_ms,wheel0_motor_W,wheel0_gear_W,wheel0_tyre_W,wheel0_slip_W,mix_dB");
        foreach (var p in SimAudio.PartNames) csv.Append(",").Append(p.Replace(' ', '_').ToLowerInvariant()).Append("_dB");
        csv.AppendLine();
        foreach (var s in segments)
        {
            int k = Mathf.Max(s.steps, 1);
            string Db(double sq) => s.n > 0 ? Fmt(ProcSynth.Spl((float)Math.Sqrt(sq / s.n))) : "";
            csv.Append($"{s.name},{Fmt(s.t0)},{Fmt(s.t1)},{Fmt(s.v)},{Fmt(s.w)},{s.ground},{Fmt((float)(s.rpm / k))},{Fmt((float)(s.current / k))},{Fmt((float)(s.torque / k))},{Fmt((float)(s.speed / k))}," +
                       $"{(s.soundW0 / k):0.###e0},{(s.soundW1 / k):0.###e0},{(s.soundW2 / k):0.###e0},{(s.soundW3 / k):0.###e0},{Db(s.sqMix)}");
            for (int p = 0; p < SimAudio.PartCount; p++) csv.Append(",").Append(Db(s.sq[p]));
            csv.AppendLine();
            if (offline)
                Debug.Log($"[AudioRecorder] {s.name,-10} {s.t1 - s.t0,4:0.0} s  motor {s.rpm / k,6:0} rpm {s.current / k,5:0.00} A  knocks {s.knocks1 - s.knocks0} impacts {s.impacts1 - s.impacts0}  mix {Db(s.sqMix)} dB SPL at the mic  " +
                          string.Join("  ", Enumerable.Range(0, SimAudio.PartCount).Select(p => $"{SimAudio.PartNames[p].Split(' ')[0].ToLowerInvariant()} {Db(s.sq[p])}")));
        }
        File.WriteAllText(Path.Combine(dir, "segments.csv"), csv.ToString());
        if (trace != null) File.WriteAllText(Path.Combine(dir, "trace.csv"), trace.ToString());
        if (offline)
        {
            float fs = 1f / SimAudio.FullScalePa;
            // the mix goes through the same limiter as the live listener (stems stay raw: they are for analysis)
            var inter = new float[left.Count * 2];
            for (int i = 0; i < left.Count; i++) { inter[2 * i] = left[i] * fs; inter[2 * i + 1] = right[i] * fs; }
            var lim = new Limiter();
            int over = 0;
            for (int i = 0; i < inter.Length; i++) if (Mathf.Abs(inter[i]) > lim.ceiling) over++;
            for (int i = 0; i < left.Count; i += 1024) { int n = Mathf.Min(1024, left.Count - i); var buf = new float[n * 2]; System.Array.Copy(inter, 2 * i, buf, 0, n * 2); lim.Process(buf, n, 2, SR); System.Array.Copy(buf, 0, inter, 2 * i, n * 2); }
            var limL = new List<float>(left.Count); var limR = new List<float>(left.Count);
            for (int i = 0; i < left.Count; i++) { limL.Add(inter[2 * i]); limR.Add(inter[2 * i + 1]); }
            WriteWav(Path.Combine(dir, "mix.wav"), limL, limR, 1f);
            Debug.Log($"[AudioRecorder] limiter: {over * 100.0 / Mathf.Max(inter.Length, 1):0.000} % of samples over -1 dBFS before it, at most {lim.MaxReductionDb:0.0} dB of gain reduction");
            for (int p = 0; p < SimAudio.PartCount; p++)
                WriteWav(Path.Combine(dir, "stem_" + ((SimAudio.Part)p).ToString().ToLowerInvariant() + ".wav"), stems[p], null, fs);
            // raw pressure (Pa) for analysis
            using (var f = new BinaryWriter(File.Create(Path.Combine(dir, "mix_pa.f32")))) for (int i = 0; i < left.Count; i++) f.Write(0.5f * (left[i] + right[i]));
            Debug.Log($"[AudioRecorder] {left.Count / (float)SR:0.0} s rendered, {SoundEmitter.All.Count + SoundSource.All.Count} sources, full scale {SimAudio.FullScalePa} Pa, " +
                      $"synth cost {renderWatch.Elapsed.TotalMilliseconds / (left.Count / (double)SR):0.0} ms per second of sound (all sources, with stems)");
        }
        else if (capture != null)
        {
            capture.Save(Path.Combine(dir, "capture.wav"));
        }
    }

    void WritePassive()
    {
        if (passive == null) return;
        float fs = 1f / SimAudio.FullScalePa;
        foreach (var kv in passive)
        {
            while (kv.Value.Count < left.Count) kv.Value.Add(0);
            WriteWav(Path.Combine(dir, "src_" + kv.Key + ".wav"), kv.Value, null, fs);
            double sq = 0; foreach (var x in kv.Value) sq += x * x;
            Debug.Log($"[AudioRecorder] source {kv.Key}: {ProcSynth.Spl((float)Math.Sqrt(sq / Math.Max(1, kv.Value.Count))):0.0} dB SPL at the mic over the run");
        }
        if (armTrace != null) File.WriteAllText(Path.Combine(dir, "arm_trace.csv"), armTrace.ToString());
        // raw pressure per kind, for analysis (Pa at the mic)
        foreach (var kv in passive)
            using (var f = new BinaryWriter(File.Create(Path.Combine(dir, "src_" + kv.Key + "_pa.f32")))) foreach (var x in kv.Value) f.Write(x);
    }

    public static void WriteWav(string path, List<float> l, List<float> r, float gain, int sr = SR)
    {
        int ch = r != null ? 2 : 1, n = l.Count;
        using (var w = new BinaryWriter(File.Create(path)))
        {
            w.Write(Encoding.ASCII.GetBytes("RIFF")); w.Write(36 + n * ch * 2); w.Write(Encoding.ASCII.GetBytes("WAVEfmt "));
            w.Write(16); w.Write((short)1); w.Write((short)ch); w.Write(sr); w.Write(sr * ch * 2); w.Write((short)(ch * 2)); w.Write((short)16);
            w.Write(Encoding.ASCII.GetBytes("data")); w.Write(n * ch * 2);
            for (int i = 0; i < n; i++)
            {
                w.Write((short)(Mathf.Clamp(l[i] * gain, -1, 1) * 32767));
                if (r != null) w.Write((short)(Mathf.Clamp(r[i] * gain, -1, 1) * 32767));
            }
        }
    }
}

/// <summary>Records the final mix at the AudioListener (its OnAudioFilterRead sees everything the speakers get).
/// <c>--audio-listen &lt;dir&gt;</c>: during any run (e.g. with <c>--actor-shots</c>), saved to listen.wav when the player quits.</summary>
public class ListenerCapture : MonoBehaviour
{
    static string listenDir;
    static ListenerCapture current;
    readonly List<float> keepL = new List<float>(), keepR = new List<float>();

    public static void Attach(string dir)
    {
        listenDir = dir;
        Directory.CreateDirectory(dir);
        void Hook()
        {
            var l = FindObjectOfType<AudioListener>();
            if (l == null || l.GetComponent<ListenerCapture>() != null) return;
            if (current != null) current.Stop();   // keep what the previous scene's listener heard
            SimAudioOutput.Ensure(l.gameObject);   // before the capture: filters run in component order
            var c = l.gameObject.AddComponent<ListenerCapture>(); c.silence = System.Array.IndexOf(System.Environment.GetCommandLineArgs(), "--astro-live") >= 0; Silent = c.silence;
            if (current != null) lock (current.l) { c.keepL.AddRange(current.keepL); c.keepL.AddRange(current.l); c.keepR.AddRange(current.keepR); c.keepR.AddRange(current.r); }
            current = c;
        }
        Hook();
        UnityEngine.SceneManagement.SceneManager.sceneLoaded += (sc, m) => Hook();
        Application.quitting += () =>
        {
            if (current == null) return;
            current.Stop();
            lock (current.l) { current.keepL.AddRange(current.l); current.keepR.AddRange(current.r); current.l.Clear(); current.r.Clear(); }
            AudioRecorder.WriteWav(Path.Combine(listenDir, "listen.wav"), current.keepL, current.keepR, 1f, AudioSettings.outputSampleRate);
            Debug.Log($"[AudioRecorder] listened {current.keepL.Count / (float)AudioSettings.outputSampleRate:0.0} s to {listenDir}/listen.wav");
        };
    }

    /// <summary>How much has been recorded so far (s): where in listen.wav now is.</summary>
    public static double Seconds { get { if (current == null) return 0; lock (current.l) return (current.keepL.Count + current.l.Count) / (double)current.sr; } }
    readonly List<float> l = new List<float>(), r = new List<float>();
    volatile bool on = true;
    int sr, channels;
    void Awake() => sr = AudioSettings.outputSampleRate;
    public void Stop() => on = false;

    /// <summary>Record only: nothing is passed on to the sound card (<c>--astro-live</c>; this is the listener's last filter).</summary>
    public static bool Silent { get; private set; }
    volatile bool silence;

    void OnAudioFilterRead(float[] data, int ch)
    {
        try { Record(data, ch); } finally { if (silence) { System.Array.Clear(data, 0, data.Length); Pace(data.Length / Mathf.Max(ch, 1)); } }
    }

    // without a sound card (ALSA's null device) nothing sets the pace: Unity would mix thirty seconds in one. Wait for the clock here.
    static System.Diagnostics.Stopwatch clock; static double mixed;
    void Pace(int n)
    {
        clock ??= System.Diagnostics.Stopwatch.StartNew(); mixed += n / (double)sr; double ahead = mixed - clock.Elapsed.TotalSeconds;
        if (ahead > 0.004) System.Threading.Thread.Sleep((int)(Math.Min(ahead, 0.2) * 1000)); else if (ahead < -0.25) mixed = clock.Elapsed.TotalSeconds;
    }

    void Record(float[] data, int ch)
    {
        if (!on) return;
        channels = ch;
        lock (l)
            for (int i = 0; i + ch - 1 < data.Length; i += ch) { l.Add(data[i]); r.Add(ch > 1 ? data[i + 1] : data[i]); }
    }

    public void Save(string path)
    {
        lock (l) AudioRecorder.WriteWav(path, l, r, 1f, sr);
        Debug.Log($"[AudioRecorder] captured {l.Count / (float)Mathf.Max(sr, 1):0.0} s ({channels} channels at {sr} Hz) to {path}");
    }
}
