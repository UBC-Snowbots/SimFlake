using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;

/// <summary>
/// <c>--keyboard-test &lt;dir&gt;</c> (with <c>--world Warehouse</c>; works in -batchmode -nographics, pictures need graphics):
/// every <see cref="KeyboardProp"/> in the world is typed on by a virtual fingertip (the same physics as <see cref="PropPoke"/>):
///   1. "Hello URC" with Shift for the capitals, then "xx" + Backspace: checks <see cref="KeyboardProp.Typed"/>;
///   2. a gripper-like slow push on the spacebar (heavier pusher, stabiliser);
///   3. a quasi-static force sweep on J: force vs travel (force_curve_&lt;n&gt;.csv), checks the tactile peak, actuation and
///      bottom-out against the switch spec (RTINGS' Outemu Blue: 57 gf peak, actuation at 1.9 mm, bottom-out 3.7 mm).
/// Sound is rendered offline to a microphone 0.5 m from the keyboard (keyboard_&lt;n&gt;.wav, events.csv) with the level of each
/// kind of event logged. Log lines start with [KeyboardTest]; exit code 1 if a check fails.
/// </summary>
[DefaultExecutionOrder(-30)]
public class KeyboardTestRunner : MonoBehaviour
{
    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static string F(float v) => v.ToString("0.###", CultureInfo.InvariantCulture);

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (Arg("--keyboard-test") == null) return;
        TitleScreen.DeferIfTitle(() => new GameObject("Keyboard Test Runner").AddComponent<KeyboardTestRunner>());
    }

    class Press { public KeyboardKey key; public float t0, t1, peak, mass; public bool constant; }
    readonly List<Press> plan = new List<Press>();
    readonly List<string> failures = new List<string>();
    string dir;
    const int SR = 48000;
    readonly List<float> rec = new List<float>();
    double rendered;
    Vector3 mic;
    float[] mono = new float[0];
    readonly StringBuilder events = new StringBuilder("t,keyboard,key,event,energy_J\n");
    // per event kind: peak pressure at the mic within 40 ms after the event
    readonly Dictionary<string, List<float>> eventPeaks = new Dictionary<string, List<float>>();
    readonly List<(int sample, string kind)> pendingPeaks = new List<(int, string)>();
    int currentBoard;

    IEnumerator Start()
    {
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;
        dir = Arg("--keyboard-test");
        Directory.CreateDirectory(dir);
        var boards = FindObjectsOfType<KeyboardProp>().OrderBy(b => b.mounted ? 0 : 1).ThenBy(b => b.name).ToArray();
        if (boards.Length == 0) { Debug.LogError("[KeyboardTest] no KeyboardProp in the scene"); Application.Quit(1); yield break; }
        KeyboardKey.Events += (k, e, j) =>
        {
            events.AppendLine($"{F(Time.fixedTime)},{k.Board.name},{k.Def.id},{e},{j:E3}");
            pendingPeaks.Add(((int)(Time.fixedTime * SR), e.ToString()));
        };
        var wait = new WaitForFixedUpdate();
        for (int s = 0; s < 40; s++) yield return wait;   // settle
        yield return Pictures(boards, "before");

        for (int bi = 0; bi < boards.Length; bi++)
        {
            var kb = boards[bi];
            currentBoard = bi;
            // microphone 0.5 m from the keys, in front of and above the board (a typist's ear / a camera on the arm)
            mic = kb.PlateFrame.position + kb.PlateFrame.up * 0.4f - kb.transform.forward * 0.3f;
            rec.Clear(); rendered = Time.fixedTime * SR; eventPeaks.Clear(); pendingPeaks.Clear();
            Vector3 startPos = kb.transform.position;
            Debug.Log($"[KeyboardTest] {kb.name}: {kb.model}, {kb.Keys.Count} keys, switch {kb.switchSpec.displayName}, {(kb.mounted ? "mounted" : "loose")}, mass {F(kb.Body.mass + kb.Keys.Sum(k => k.Body.mass))} kg");

            // 1. typing
            kb.ClearTyped();
            float t = Time.fixedTime + 0.1f;
            t = Type(kb, "Hello URC", t);
            t = Type(kb, "xx", t);
            Tap(kb, "Backspace", t, 0.11f); t += 0.25f;
            yield return RunUntil(t + 0.4f);
            Check(kb.Typed == "Hello URCx", $"{kb.name}: typed \"{Esc(kb.Typed)}\" (want \"Hello URCx\")");
            float moved = (kb.transform.position - startPos).magnitude;
            Check(moved < 0.002f, $"{kb.name}: board moved {moved * 1000:F2} mm while typing (want < 2 mm)");
            LogPeaks(kb.name + " typing");

            // 2. gripper-like push on the spacebar: slow, firm, heavier pusher (a contact patch of a gripper pad)
            eventPeaks.Clear();
            var space = kb.Key("Space");
            plan.Add(new Press { key = space, t0 = Time.fixedTime + 0.05f, t1 = Time.fixedTime + 0.8f, peak = 2.0f, mass = 0.03f });
            yield return RunUntil(Time.fixedTime + 1.2f);
            LogPeaks(kb.name + " spacebar push");

            // 3. force sweep on J
            yield return Sweep(kb, kb.Key("J"), bi);
            Write(bi);
        }
        yield return Pictures(boards, "after");
        File.WriteAllText(Path.Combine(dir, "events.csv"), events.ToString());
        foreach (var f in failures) Debug.LogError("[KeyboardTest] FAIL " + f);
        Debug.Log($"[KeyboardTest] done: {(failures.Count == 0 ? "PASS" : failures.Count + " FAILED")} ({dir})");
        Application.Quit(failures.Count == 0 ? 0 : 1);
    }

    static string Esc(string s) => s.Replace("\n", "\\n").Replace("\b", "\\b");

    void Check(bool ok, string what)
    {
        Debug.Log($"[KeyboardTest] {(ok ? "ok  " : "FAIL")} {what}");
        if (!ok) failures.Add(what);
    }

    float Type(KeyboardProp kb, string text, float t)
    {
        foreach (char c in text)
        {
            var key = kb.Keys.FirstOrDefault(k => k.Def.ch == c) ?? kb.Keys.FirstOrDefault(k => k.Def.shiftCh == c);
            if (key == null) { Debug.LogWarning($"[KeyboardTest] no key types '{c}'"); continue; }
            bool shift = key.Def.ch != c;
            if (shift) plan.Add(new Press { key = kb.Key("LShift"), t0 = t, t1 = t + 0.24f, peak = PropPoke.PeakForce, mass = PropPoke.FingerMass });
            Tap(kb, key.Def.id, t + (shift ? 0.07f : 0), 0.1f);
            t += shift ? 0.3f : 0.17f;
        }
        return t;
    }

    void Tap(KeyboardProp kb, string id, float t0, float hold) =>
        plan.Add(new Press { key = kb.Key(id), t0 = t0, t1 = t0 + hold, peak = PropPoke.PeakForce, mass = PropPoke.FingerMass });

    IEnumerator RunUntil(float t)
    {
        var wait = new WaitForFixedUpdate();
        while (Time.fixedTime < t) yield return wait;
    }

    IEnumerator Sweep(KeyboardProp kb, KeyboardKey key, int bi)
    {
        var csv = new StringBuilder("t,force_gf,travel_mm,speed_mm_s,spring_gf,snapped,down\n");
        float t0 = Time.fixedTime, up = 4f, down = 4f, peakN = 0.75f;
        float clickAt = -1, actuateAt = -1, bottomTravel = 0, releaseAt = -1, deepest = 0;
        bool wasSnapped = false, wasDown = false;
        var wait = new WaitForFixedUpdate();
        while (Time.fixedTime - t0 < up + down + 0.3f)
        {
            float s = Time.fixedTime - t0;
            float f = s < up ? peakN * s / up : Mathf.Max(0, peakN * (1 - (s - up) / down));
            key.Press(f, 0.002f);
            yield return wait;
            float gf = f / 0.00980665f;
            csv.AppendLine($"{F(s)},{F(gf)},{F(key.TravelMm)},{F(key.SpeedMm)},{F(key.SpringN / 0.00980665f)},{(key.Snapped ? 1 : 0)},{(key.Down ? 1 : 0)}");
            if (s < up && key.Snapped && !wasSnapped && clickAt < 0) clickAt = gf;
            if (s < up && key.Down && !wasDown && actuateAt < 0) actuateAt = gf;
            if (s >= up && !key.Down && wasDown && releaseAt < 0) releaseAt = gf;
            if (s < up) bottomTravel = key.TravelMm;   // where it rests at the full force (not a transient)
            deepest = Mathf.Max(deepest, key.TravelMm);
            wasSnapped = key.Snapped; wasDown = key.Down;
        }
        key.ReleasePress();
        File.WriteAllText(Path.Combine(dir, $"force_curve_{bi}.csv"), csv.ToString());
        var spec = kb.switchSpec;
        float peakSpec = KeySwitchSpec.Sample(spec.downArmed, spec.peakTravel);
        Debug.Log($"[KeyboardTest] {kb.name} J force sweep: click at {F(clickAt)} gf (spec peak {F(peakSpec)}), contact closed at {F(actuateAt)} gf, at full force {F(bottomTravel)} mm (spec {F(spec.totalTravel)}, deepest transient {F(deepest)}), contact opened at {F(releaseAt)} gf on the way up");
        Check(clickAt > 0 && Mathf.Abs(clickAt - peakSpec) < 0.15f * peakSpec, $"{kb.name}: tactile peak {F(clickAt)} gf within 15 % of {F(peakSpec)}");
        Check(Mathf.Abs(bottomTravel - spec.totalTravel) < 0.15f, $"{kb.name}: bottoms out at {F(bottomTravel)} mm (spec {F(spec.totalTravel)})");
        Check(releaseAt > 0, $"{kb.name}: contact opens again on the way up (at {F(releaseAt)} gf)");
    }

    void FixedUpdate()
    {
        // presses due this step (before the keys run: this component is at -30)
        float now = Time.fixedTime;
        for (int i = plan.Count - 1; i >= 0; i--)
        {
            var p = plan[i];
            if (p.key == null) { plan.RemoveAt(i); continue; }
            if (now < p.t0) continue;
            if (now >= p.t1) { p.key.ReleasePress(); plan.RemoveAt(i); continue; }
            p.key.Press(PropPoke.FingerForce(now - p.t0, p.peak), p.mass);
        }
        RenderAudio();
    }

    void RenderAudio()
    {
        double target = Time.fixedTime * SR;
        int n = (int)(target - rendered);
        if (n <= 0) return;
        rendered += n;
        if (mono.Length < n) mono = new float[n];
        var mix = new float[n];
        foreach (var e in SoundEmitter.All)
        {
            Array.Clear(mono, 0, n);
            e.RenderOffline(mono, n, SR, null);
            float g = 1f / Mathf.Max((e.transform.position - mic).magnitude, 0.2f);
            for (int i = 0; i < n; i++) mix[i] += mono[i] * g;
        }
        rec.AddRange(mix);
        // peaks after events
        int end = (int)rendered;
        for (int i = pendingPeaks.Count - 1; i >= 0; i--)
        {
            var (s0, kind) = pendingPeaks[i];
            int w = SR * 40 / 1000;
            if (end < s0 + w) continue;
            int start = rec.Count - (end - s0);
            float pk = 0;
            for (int j = Mathf.Max(0, start); j < Mathf.Min(rec.Count, start + w); j++) pk = Mathf.Max(pk, Mathf.Abs(rec[j]));
            if (!eventPeaks.TryGetValue(kind, out var l)) eventPeaks[kind] = l = new List<float>();
            l.Add(pk);
            pendingPeaks.RemoveAt(i);
        }
    }

    static float Db(float pa) => 20f * Mathf.Log10(Mathf.Max(pa, 1e-9f) / 2e-5f);

    void LogPeaks(string what)
    {
        var parts = eventPeaks.OrderBy(k => k.Key).Select(k => $"{k.Key} x{k.Value.Count} peak {Db(k.Value.Average()):F0} dB (max {Db(k.Value.Max()):F0})");
        Debug.Log($"[KeyboardTest] {what}, mic 0.5 m: " + (parts.Any() ? string.Join(", ", parts) : "no events"));
    }

    void Write(int bi)
    {
        double sq = 0; float pk = 0;
        foreach (var x in rec) { sq += x * x; pk = Mathf.Max(pk, Mathf.Abs(x)); }
        float rms = rec.Count > 0 ? (float)Math.Sqrt(sq / rec.Count) : 0;
        Debug.Log($"[KeyboardTest] keyboard {bi} recording: {rec.Count / (float)SR:F1} s, peak {Db(pk):F0} dB SPL, rms {Db(rms):F0} dB at 0.5 m");
        Check(pk > 0, $"keyboard {bi}: the keyboard makes sound");
        AudioRecorder.WriteWav(Path.Combine(dir, $"keyboard_{bi}.wav"), rec, null, 1f / SimAudio.FullScalePa, SR);
    }

    // ---- pictures (only with a graphics device) -------------------------------------------------------------------
    IEnumerator Pictures(KeyboardProp[] boards, string tag)
    {
        if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) yield break;
        var cam = new GameObject("Keyboard test camera").AddComponent<Camera>();
        cam.fieldOfView = 45; cam.nearClipPlane = 0.01f; cam.farClipPlane = 300;
        var main = Camera.main;
        if (main != null) { cam.clearFlags = main.clearFlags; cam.backgroundColor = main.backgroundColor; }
        var rt = new RenderTexture(1600, 900, 24) { antiAliasing = 4 };
        var tex = new Texture2D(1600, 900, TextureFormat.RGB24, false);
        IEnumerator Shot(string name, Vector3 from, Vector3 at, float fov = 45)
        {
            yield return new WaitForEndOfFrame();
            cam.fieldOfView = fov;
            cam.transform.position = from; cam.transform.LookAt(at);
            cam.targetTexture = rt; cam.Render();
            RenderTexture.active = rt; tex.ReadPixels(new Rect(0, 0, 1600, 900), 0, 0); tex.Apply(); RenderTexture.active = null;
            File.WriteAllBytes(Path.Combine(dir, $"{tag}_{name}.jpg"), tex.EncodeToJPG(90));
        }
        if (main != null) yield return Shot("warehouse", main.transform.position, main.transform.position + main.transform.forward, main.fieldOfView);
        for (int i = 0; i < boards.Length; i++)
        {
            var kb = boards[i];
            var p = kb.PlateFrame; Vector3 c = p.position, up = p.up, back = kb.transform.forward, right = kb.transform.right;
            // a typist's view of a desk keyboard; straight on (slightly from above) for one mounted on a panel
            Vector3 view = kb.mounted ? up * 0.5f + Vector3.up * 0.12f : up * 0.35f - back * 0.32f;
            yield return Shot($"{i}_front", c + view, c, 40);
            yield return Shot($"{i}_close", c + up * 0.07f - back * 0.13f + right * 0.08f, c + right * 0.05f + back * 0.01f, 40);
            yield return Shot($"{i}_side", c + up * 0.03f - back * 0.05f - right * 0.26f, c - right * 0.1f, 35);
            yield return Shot($"{i}_arrows", c + up * 0.12f - back * 0.08f + right * 0.2f, c + right * 0.15f, 35);
            if (tag == "before" && i == 0)
            {
                kb.SetBacklight(false);
                yield return Shot($"{i}_backlight_off", c + view, c, 40);
                kb.SetBacklight(true);
                yield return Shot($"{i}_wide", c + view * 2.6f + Vector3.up * 0.4f, c, 50);
            }
        }
        cam.targetTexture = null;
        Destroy(cam.gameObject); rt.Release();
    }
}
