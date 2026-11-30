using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;

/// <summary>
/// Small frame-time overlay, F7 toggles it. Starts itself in every scene (nothing to add). Shows, over the last second:
/// fps, frame ms p50/p95/max, FrameTimingManager main/render/GPU ms ("n/a" when the platform or the
/// "Frame Timing Stats" player setting doesn't provide them), physics steps per frame, soil model ms per physics step
/// and the number of enabled cameras.
///   --perf-log &lt;file.csv&gt;   append one CSV row per second (also in -batchmode, overlay shown or not)
/// </summary>
public class PerfHud : MonoBehaviour
{
    public static bool Visible;
    public KeyCode toggleKey = KeyCode.F7;

    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        string log = Arg("--perf-log");
        if (Application.isBatchMode && log == null) return;
        if (FindObjectOfType<PerfHud>() != null) return;
        var go = new GameObject("PerfHud");
        DontDestroyOnLoad(go);
        var h = go.AddComponent<PerfHud>();
        h.logPath = log;
    }

    string logPath;
    StreamWriter writer;

    readonly List<float> frameMs = new List<float>(512);
    readonly List<float> sorted = new List<float>(512);
    readonly FrameTiming[] timing = new FrameTiming[1];
    double mainSum, renderSum, gpuSum; int mainN, renderN, gpuN;
    int stepsWindow, framesWindow;
    float windowStart;
    long soilTicks0, soilSteps0;

    // last completed window
    float fps, p50, p95, pmax, steps, soilMs = -1;
    double mainMs = -1, renderMs = -1, gpuMs = -1;
    string text = "PerfHud: collecting...";

    GUIStyle style;

    void Start()
    {
        windowStart = Time.realtimeSinceStartup;
        soilTicks0 = SoilWorld.SoilTicks; soilSteps0 = SoilWorld.SoilSteps;
        if (!string.IsNullOrEmpty(logPath))
        {
            try
            {
                bool fresh = !File.Exists(logPath) || new FileInfo(logPath).Length == 0;
                writer = new StreamWriter(logPath, true);
                if (fresh) writer.WriteLine("time,fps,p50_ms,p95_ms,max_ms,main_ms,render_ms,gpu_ms,steps_per_frame,soil_ms_per_step");
                writer.Flush();
                Debug.Log($"[PerfHud] logging to {logPath}");
            }
            catch (Exception e) { Debug.LogWarning($"[PerfHud] can't open {logPath}: {e.Message}"); writer = null; }
        }
    }

    void FixedUpdate() { stepsWindow++; }

    void Update()
    {
        if (Input.GetKeyDown(toggleKey)) Visible = !Visible;

        frameMs.Add(Time.unscaledDeltaTime * 1000f);
        framesWindow++;

        FrameTimingManager.CaptureFrameTimings();
        if (FrameTimingManager.GetLatestTimings(1, timing) > 0)
        {
            var t = timing[0];
            if (t.cpuMainThreadFrameTime > 0) { mainSum += t.cpuMainThreadFrameTime; mainN++; }
            if (t.cpuRenderThreadFrameTime > 0) { renderSum += t.cpuRenderThreadFrameTime; renderN++; }
            if (t.gpuFrameTime > 0) { gpuSum += t.gpuFrameTime; gpuN++; }
        }

        float now = Time.realtimeSinceStartup;
        float span = now - windowStart;
        if (span >= 1f) CloseWindow(now, span);
    }

    void CloseWindow(float now, float span)
    {
        sorted.Clear(); sorted.AddRange(frameMs); sorted.Sort();
        int n = sorted.Count;
        fps = n / span;
        p50 = n > 0 ? sorted[Mathf.Clamp(Mathf.RoundToInt(0.50f * (n - 1)), 0, n - 1)] : 0;
        p95 = n > 0 ? sorted[Mathf.Clamp(Mathf.RoundToInt(0.95f * (n - 1)), 0, n - 1)] : 0;
        pmax = n > 0 ? sorted[n - 1] : 0;
        mainMs = mainN > 0 ? mainSum / mainN : -1;
        renderMs = renderN > 0 ? renderSum / renderN : -1;
        gpuMs = gpuN > 0 ? gpuSum / gpuN : -1;
        steps = framesWindow > 0 ? (float)stepsWindow / framesWindow : 0;

        // other tools reset the soil counters to 0; treat a decrease as a fresh start
        long st = SoilWorld.SoilTicks, ss = SoilWorld.SoilSteps;
        if (st < soilTicks0 || ss < soilSteps0) { soilTicks0 = 0; soilSteps0 = 0; }
        long dt = st - soilTicks0, ds = ss - soilSteps0;
        soilMs = SoilWorld.Instance != null && ds > 0 ? (float)(dt * 1e3 / System.Diagnostics.Stopwatch.Frequency / ds) : -1;
        soilTicks0 = st; soilSteps0 = ss;

        text = $"fps     {fps,6:F1}\n" +
               $"frame   p50 {p50,5:F1}  p95 {p95,5:F1}  max {pmax,5:F1} ms\n" +
               $"main    {Ms(mainMs)}   render {Ms(renderMs)}   gpu {Ms(gpuMs)}\n" +
               $"physics {steps,4:F2} steps/frame   soil {(soilMs >= 0 ? soilMs.ToString("F2") + " ms/step" : "n/a")}\n" +
               $"cameras {Camera.allCamerasCount}";

        if (writer != null)
        {
            var ic = CultureInfo.InvariantCulture;
            try
            {
                writer.WriteLine(string.Join(",",
                    now.ToString("F2", ic), fps.ToString("F2", ic), p50.ToString("F2", ic), p95.ToString("F2", ic), pmax.ToString("F2", ic),
                    Csv(mainMs), Csv(renderMs), Csv(gpuMs), steps.ToString("F3", ic), soilMs >= 0 ? soilMs.ToString("F3", ic) : ""));
                writer.Flush();
            }
            catch (Exception e) { Debug.LogWarning($"[PerfHud] log write failed: {e.Message}"); writer = null; }
        }

        frameMs.Clear();
        mainSum = renderSum = gpuSum = 0; mainN = renderN = gpuN = 0;
        stepsWindow = 0; framesWindow = 0;
        windowStart = now;
    }

    static string Ms(double v) => v >= 0 ? $"{v,5:F1}" : "  n/a";
    static string Csv(double v) => v >= 0 ? v.ToString("F3", CultureInfo.InvariantCulture) : "";

    void OnGUI()
    {
        if (!Visible) return;
        if (style == null)
        {
            style = new GUIStyle(GUI.skin.label) { fontSize = 12, richText = false, wordWrap = false };
            var f = Font.CreateDynamicFontFromOSFont(new[] { "DejaVu Sans Mono", "Liberation Mono", "Consolas", "Courier New", "Monospace" }, 12);
            if (f != null) style.font = f;
            style.normal.textColor = Color.white;
        }
        var size = style.CalcSize(new GUIContent(text));
        var r = new Rect(Screen.width - size.x - 18, 8, size.x + 10, size.y + 6);
        var c = GUI.color;
        GUI.color = new Color(0, 0, 0, 0.6f);
        GUI.DrawTexture(r, Texture2D.whiteTexture);
        GUI.color = c;
        GUI.Label(new Rect(r.x + 5, r.y + 3, size.x, size.y), text, style);
    }

    void OnDestroy()
    {
        try { writer?.Dispose(); } catch { }
        writer = null;
    }
}
