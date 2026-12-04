using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using Unity.Profiling;
using Unity.Profiling.LowLevel.Unsafe;
using UnityEngine;

/// <summary>
/// Performance A/B bench in a running player (needs graphics, like --play-shots). Starts itself, nothing to add:
///   rover_sim.x86_64 [-batchmode] --perf-bench &lt;out.csv&gt; [--world UrcAutonomySite] [--perf-bench-seconds 8]
///       [--perf-bench-warmup 2] [--perf-bench-speed 1.0] [--perf-bench-scene-cam] [--perf-bench-fps 60]
///       [--perf-bench-configs baseline,soil_high,soil_ultra]
/// Skips the title screen, waits for the world and the rover swap, lets the rover settle 3 s, turns the follow camera on
/// (unless --perf-bench-scene-cam), then drives straight (direction flips each config so it stays near the start) and runs
/// each configuration: warm-up, then measures frame time mean / p95, FrameTimingManager main / render / GPU ms, physics
/// steps per frame and soil ms per step. Each setting is restored after its config. One CSV row and one
/// "[PerfBench]" log line per config, then it quits.
/// </summary>
public class PerfBench : MonoBehaviour
{
    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static bool Flag(string n) => Array.IndexOf(Environment.GetCommandLineArgs(), n) >= 0;
    static float F(string n, float def) => float.TryParse(Arg(n), NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ? v : def;
    static readonly CultureInfo IC = CultureInfo.InvariantCulture;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (Arg("--perf-bench") != null) TitleScreen.DeferIfTitle(() => new GameObject("Perf Bench").AddComponent<PerfBench>());
    }

    /// <summary>A configuration: <c>apply</c> changes settings and returns how to undo them, or null when the scene/API lacks it (skipped).</summary>
    struct Config { public string name; public Func<Action> apply; }

    MotorController mc;
    readonly geometry_msgs.msg.Twist cmd = new geometry_msgs.msg.Twist();
    bool driving;
    int fixedSteps;

    void FixedUpdate()
    {
        fixedSteps++;
        if (driving && mc != null) mc.CmdVelCallback(cmd);
    }

    IEnumerator Start()
    {
        string outPath = Arg("--perf-bench");
        float seconds = F("--perf-bench-seconds", 8f), warmup = F("--perf-bench-warmup", 2f), speed = F("--perf-bench-speed", 1f);
        // a rover picked on the title screen (or --rover) replaces the world's one a frame after the world loads
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;
        yield return null;
        mc = FindObjectOfType<MotorController>();
        if (mc == null) { Debug.LogError("[PerfBench] no rover in the scene"); Application.Quit(1); yield break; }
        var body = mc.GetComponentsInChildren<ArticulationBody>().First(b => b.isRoot).transform;

        StreamWriter csv;
        try
        {
            var dir = Path.GetDirectoryName(Path.GetFullPath(outPath));
            if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
            csv = new StreamWriter(outPath, false);
            csv.WriteLine("config,fps,mean_ms,p95_ms,p99_ms,max_ms,hitches_50ms,main_ms,main_max_ms,render_ms,gpu_ms,steps_per_frame,max_steps,soil_ms");
            csv.Flush();
        }
        catch (Exception e) { Debug.LogError($"[PerfBench] can't write {outPath}: {e.Message}"); Application.Quit(1); yield break; }

        if (!Flag("--perf-bench-scene-cam")) FollowRover(body);
        // uncapped: vsync / a frame cap would hide the differences (the main-thread column is the honest one either way);
        // --perf-bench-fps 60 caps it (does a lighter GPU load avoid the battery power policy's clock drops?)
        QualitySettings.vSyncCount = 0; Application.targetFrameRate = Mathf.RoundToInt(F("--perf-bench-fps", -1f));
        yield return new WaitForSeconds(3f);

        Debug.Log($"[PerfBench] {UnityEngine.SceneManagement.SceneManager.GetActiveScene().name}, {Screen.width}x{Screen.height}, quality '{QualitySettings.names[QualitySettings.GetQualityLevel()]}', " +
                  $"{speed:F1} m/s, {warmup:F0} s warm-up + {seconds:F0} s per config -> {outPath}");
        Debug.Log($"[PerfBench] {"config",-16} {"fps",6} {"mean",6} {"p95",6} {"p99",6} {"max",7} {"hitch",5} {"main",6} {"mainmx",7} {"render",6} {"gpu",6} {"steps",5} {"maxst",5} {"soil",6}");

        var configs = Configs();
        // --perf-bench-configs soil_high,soil_ultra: run only these (comma-separated names, as in the CSV)
        string only = Arg("--perf-bench-configs");
        if (!string.IsNullOrEmpty(only))
        {
            var keep = new HashSet<string>(only.Split(','));
            configs.RemoveAll(c => !keep.Contains(c.name));
        }
        int run = 0;
        var frames = new List<float>(4096);
        var timing = new FrameTiming[1];
        foreach (var c in configs)
        {
            Action restore;
            try { restore = c.apply(); }
            catch (Exception e) { Debug.LogWarning($"[PerfBench] {c.name}: {e.Message}, skipped"); continue; }
            if (restore == null) { Debug.Log($"[PerfBench] {c.name}: not available here, skipped"); continue; }

            // alternate direction so the rover stays near its start
            cmd.linear.x = (run++ % 2 == 0 ? 1 : -1) * speed;
            driving = true;
            yield return new WaitForSeconds(warmup);

            frames.Clear();
            double mainSum = 0, renderSum = 0, gpuSum = 0, mainMax = 0; int mainN = 0, renderN = 0, gpuN = 0, maxSteps = 0, hitches = 0;
            int steps0 = fixedSteps, nFrames = 0, lastSteps = fixedSteps;
            long soilT0 = SoilWorld.SoilTicks, soilS0 = SoilWorld.SoilSteps;
            var recs = StartRecorders();
            var recSum = new double[recs.Count];
            float t0 = Time.realtimeSinceStartup;
            yield return null;
            while (Time.realtimeSinceStartup - t0 < seconds)
            {
                float dtMs = Time.unscaledDeltaTime * 1000f;
                frames.Add(dtMs);
                if (dtMs > 50f) hitches++;
                nFrames++;
                maxSteps = Math.Max(maxSteps, fixedSteps - lastSteps); lastSteps = fixedSteps;
                for (int i = 0; i < recs.Count; i++) recSum[i] += recs[i].rec.LastValue;
                FrameTimingManager.CaptureFrameTimings();
                if (FrameTimingManager.GetLatestTimings(1, timing) > 0)
                {
                    var ft = timing[0];
                    if (ft.cpuMainThreadFrameTime > 0 && ft.cpuMainThreadFrameTime < 1000) { mainSum += ft.cpuMainThreadFrameTime; mainN++; mainMax = Math.Max(mainMax, ft.cpuMainThreadFrameTime); }
                    if (ft.cpuRenderThreadFrameTime > 0 && ft.cpuRenderThreadFrameTime < 1000) { renderSum += ft.cpuRenderThreadFrameTime; renderN++; }
                    if (ft.gpuFrameTime > 0 && ft.gpuFrameTime < 1000) { gpuSum += ft.gpuFrameTime; gpuN++; }
                }
                yield return null;
            }
            float span = Time.realtimeSinceStartup - t0;
            int steps = fixedSteps - steps0;
            long dTicks = SoilWorld.SoilTicks - soilT0, dSteps = SoilWorld.SoilSteps - soilS0;   // other tools may reset the counters
            double soilMs = dTicks >= 0 && dSteps > 0 ? dTicks * 1e3 / System.Diagnostics.Stopwatch.Frequency / dSteps : -1;

            frames.Sort();
            int n = frames.Count;
            float mean = n > 0 ? frames.Average() : 0, p95 = Pct(frames, 0.95f), p99 = Pct(frames, 0.99f), max = n > 0 ? frames[n - 1] : 0;
            float fps = span > 0 ? n / span : 0, spf = nFrames > 0 ? (float)steps / nFrames : 0;
            double main = mainN > 0 ? mainSum / mainN : -1, render = renderN > 0 ? renderSum / renderN : -1, gpu = gpuN > 0 ? gpuSum / gpuN : -1;

            csv.WriteLine(string.Join(",", c.name, fps.ToString("F2", IC), mean.ToString("F3", IC), p95.ToString("F3", IC),
                p99.ToString("F3", IC), max.ToString("F3", IC), hitches.ToString(IC), Csv(main), Csv(mainN > 0 ? mainMax : -1), Csv(render), Csv(gpu),
                spf.ToString("F3", IC), maxSteps.ToString(IC), Csv(soilMs)));
            csv.Flush();
            Debug.Log($"[PerfBench] {c.name,-16} {fps,6:F1} {mean,6:F2} {p95,6:F2} {p99,6:F2} {max,7:F1} {hitches,5} {Col(main)} {Col(mainN > 0 ? mainMax : -1),7} {Col(render)} {Col(gpu)} {spf,5:F2} {maxSteps,5} {Col(soilMs)}");

            LogBreakdown(c.name, recs, recSum, nFrames, steps);
            LogAwakeBodies(c.name);

            try { restore(); }
            catch (Exception e) { Debug.LogWarning($"[PerfBench] {c.name}: restore failed: {e.Message}"); }
        }
        driving = false;
        cmd.linear.x = 0;
        mc.CmdVelCallback(cmd);
        csv.Dispose();
        Debug.Log("[PerfBench] done: " + outPath);
        Application.Quit(0);
    }

    // Profiler markers (development players only; release players have none and print nothing): Unity's own phases plus
    // every script's FixedUpdate / Update / LateUpdate, summed per frame over all threads. Tells PhysX from scripts from rendering.
    static readonly string[] CoreMarkers = {
        "FixedUpdate.PhysicsFixedUpdate", "FixedBehaviourUpdate", "Physics.Simulate", "Physics.Processing", "Physics.FetchResults",
        "Physics.UpdateBodies", "Physics.ProcessReports", "Physics.SyncColliderTransform", "Physics.SyncRigidbodyTransform",
        "BehaviourUpdate", "LateBehaviourUpdate", "PostLateUpdate.FinishFrameRendering", "Camera.Render", "GC.Collect" };

    static List<(string name, ProfilerRecorder rec)> StartRecorders()
    {
        var list = new List<(string, ProfilerRecorder)>();
        if (!Debug.isDebugBuild) return list;
        var core = new HashSet<string>(CoreMarkers);
        var handles = new List<ProfilerRecorderHandle>();
        ProfilerRecorderHandle.GetAvailable(handles);
        var seen = new HashSet<string>();
        foreach (var h in handles)
        {
            string n = ProfilerRecorderHandle.GetDescription(h).Name;
            if (!(core.Contains(n) || n.Contains(".FixedUpdate()") || n.Contains(".Update()") || n.Contains(".LateUpdate()") || n.Contains(".OnCollision"))) continue;
            if (!seen.Add(n)) continue;
            var r = new ProfilerRecorder(h, 1, ProfilerRecorderOptions.SumAllSamplesInFrame | ProfilerRecorderOptions.WrapAroundWhenCapacityReached);
            r.Start();
            if (r.Valid) list.Add((n, r)); else r.Dispose();
        }
        return list;
    }

    /// <summary>Rigidbodies that are awake right now, grouped by their top-level object: bodies that never sleep cost PhysX
    /// time (and their scripts' FixedUpdate) every step even when nothing happens to them.</summary>
    static void LogAwakeBodies(string config)
    {
        var bodies = FindObjectsOfType<Rigidbody>();
        var groups = new Dictionary<string, int>();
        int awake = 0, dynamic = 0;
        foreach (var b in bodies)
        {
            if (b.isKinematic) continue;
            dynamic++;
            if (b.IsSleeping()) continue;
            awake++;
            var mb = b.GetComponent<MonoBehaviour>();
            string root = (mb != null ? mb.GetType().Name : b.name) + " in " + b.transform.root.name;
            groups[root] = groups.TryGetValue(root, out int k) ? k + 1 : 1;
        }
        var sb = new System.Text.StringBuilder($"[PerfBench] {config} awake rigidbodies: {awake} of {dynamic} dynamic ({bodies.Length} total), articulation links {FindObjectsOfType<ArticulationBody>().Length}");
        foreach (var g in groups.OrderByDescending(g => g.Value).Take(12)) sb.Append($"\n[PerfBench]     {g.Value,5}  {g.Key}");
        Debug.Log(sb.ToString());
    }

    static void LogBreakdown(string config, List<(string name, ProfilerRecorder rec)> recs, double[] sum, int frames, int steps)
    {
        if (recs.Count == 0 || frames == 0) return;
        var rows = new List<(string, double)>();
        for (int i = 0; i < recs.Count; i++) { rows.Add((recs[i].name, sum[i] * 1e-6 / frames)); recs[i].rec.Dispose(); }
        rows.Sort((a, b) => b.Item2.CompareTo(a.Item2));
        var sb = new System.Text.StringBuilder($"[PerfBench] {config} ms/frame ({(float)steps / frames:F2} steps/frame):");
        foreach (var (n, ms) in rows) if (ms >= 0.05) sb.Append($"\n[PerfBench]     {ms,7:F2}  {n}");
        Debug.Log(sb.ToString());
    }

    static float Pct(List<float> sorted, float q) => sorted.Count > 0 ? sorted[Mathf.Clamp(Mathf.RoundToInt(q * (sorted.Count - 1)), 0, sorted.Count - 1)] : 0;
    static string Csv(double v) => v >= 0 ? v.ToString("F3", IC) : "";
    static string Col(double v) => v >= 0 ? v.ToString("F2", IC).PadLeft(6) : "   n/a";

    static List<Config> Configs()
    {
        var list = new List<Config> { new Config { name = "baseline", apply = () => () => { } } };

        foreach (var q in new[] { SoilQuality.Off, SoilQuality.Low, SoilQuality.Medium, SoilQuality.High, SoilQuality.Ultra })
            list.Add(new Config
            {
                name = "soil_" + q.ToString().ToLowerInvariant(),
                apply = () =>
                {
                    var w = SoilWorld.Instance;
                    if (w == null) return null;
                    var was = w.quality;
                    w.SetQuality(q);
                    return () => { if (SoilWorld.Instance != null) SoilWorld.Instance.SetQuality(was); };
                }
            });

        // physics rates (PhysicsRate.Options): rate_50 ... rate_500, at the scene's soil quality
        foreach (var hz in PhysicsRate.Options)
            list.Add(new Config
            {
                name = "rate_" + hz,
                apply = () => { int was = PhysicsRate.Hz; PhysicsRate.Set(hz); return () => PhysicsRate.Set(was); }
            });

        foreach (var cull in new[] { 0f, 0.004f })
            list.Add(new Config
            {
                name = "cull_" + cull.ToString("0.###", IC),
                apply = () =>
                {
                    float was = RenderDetail.CullScreenSize;
                    RenderDetail.CullScreenSize = cull;
                    RenderDetail.Apply();
                    return () => { RenderDetail.CullScreenSize = was; RenderDetail.Apply(); };
                }
            });

        foreach (var always in new[] { true, false })
            list.Add(new Config
            {
                name = always ? "cams_always" : "cams_subscribed",
                apply = () =>
                {
                    bool was = SimFlake.Ros.RosTopicWatch.RenderWithoutSubscribers;
                    SimFlake.Ros.RosTopicWatch.RenderWithoutSubscribers = always;
                    return () => SimFlake.Ros.RosTopicWatch.RenderWithoutSubscribers = was;
                }
            });

        list.Add(new Config
        {
            name = "shadows_off",
            apply = () =>
            {
                var was = QualitySettings.shadows;
                QualitySettings.shadows = ShadowQuality.Disable;
                return () => QualitySettings.shadows = was;
            }
        });

        list.Add(new Config
        {
            name = "trees_150",
            apply = () =>
            {
                var ts = Terrain.activeTerrains;
                if (ts.Length == 0) return null;
                var was = ts.Select(t => t.treeDistance).ToArray();
                foreach (var t in ts) t.treeDistance = 150f;
                return () => { for (int i = 0; i < ts.Length; i++) if (ts[i] != null) ts[i].treeDistance = was[i]; };
            }
        });

        // again at the end: shows drift (ruts piling up, thermal throttling) across the run
        list.Add(new Config { name = "baseline_end", apply = () => () => { } });
        return list;
    }

    /// <summary>Same as SimMenu's follow camera (V): the view camera follows the rover, anything else steering it stands down.</summary>
    static void FollowRover(Transform body)
    {
        var cam = Camera.main;
        if (cam == null)
            foreach (var c in Camera.allCameras)
                if (c.targetTexture == null && (cam == null || c.depth > cam.depth)) cam = c;
        if (cam == null) { Debug.Log("[PerfBench] no view camera, none followed"); return; }
        foreach (var b in cam.GetComponents<MonoBehaviour>())
            if (b is FreeFlyCamera || b is CameraOrbit || b is RGBCameraObject) b.enabled = false;
        if (!cam.TryGetComponent(out FollowCamera f)) f = cam.gameObject.AddComponent<FollowCamera>();
        f.SetTarget(body);
        f.enabled = true;
    }
}
