using System;
using System.Collections.Generic;
using SimFlake.Audio;
using UnityEngine;

/// <summary>The tape of <c>--astro-audio</c>: every frame renders what the ears of an astronaut (or of a camera behind them) get, keeps level and
/// brightness per part, writes one WAV per piece.</summary>
[DefaultExecutionOrder(1100)]     // after everyone has set their voices
public class AstroAudioTape : MonoBehaviour
{
    const int SR = 48000;
    public string dir; public AstronautController body; public Transform outside; public bool bad; public int clipped; public double seconds;
    readonly List<float> left = new List<float>(), right = new List<float>(); readonly Limiter lim = new Limiter();
    float[][] stems; float[] l, r, x; Piece piece; double cost; readonly System.Diagnostics.Stopwatch watch = new System.Diagnostics.Stopwatch();
    int markPart, markAt;
    public float CostMs => seconds > 0 ? (float)(cost / seconds) : 0;

    public class Piece
    {
        public string name, how = ""; public int steps; public float limiter; internal readonly List<float>[] part = new List<float>[SimAudio.PartCount];
        static float Spl(double ms) => ms > 1e-16 ? (float)(10 * Math.Log10(ms / 4e-10)) : -60;
        public float Db(SimAudio.Part p) { double s = 0; var v = part[(int)p]; foreach (var y in v) s += y * y; return Spl(s / Math.Max(1, v.Count)); }
        public float Loudest(SimAudio.Part p, int from = 0) { float b = -60; foreach (var y in Windows(p, from)) b = Mathf.Max(b, y); return b; }
        /// <summary>Energy of one step, as the level it would have spread over a second.</summary>
        public float PerStep(SimAudio.Part p) => Db(p) + 10 * Mathf.Log10(part[(int)p].Count / 48000f / Mathf.Max(1, steps));
        public float Above(SimAudio.Part p, float db) { int n = 0; foreach (var y in Windows(p, 0)) if (y > db) n++; return n * 0.05f; }
        IEnumerable<float> Windows(SimAudio.Part p, int from) { var v = part[(int)p]; for (int i = from; i + 2400 <= v.Count; i += 2400) { double s = 0; for (int k = 0; k < 2400; k++) s += v[i + k] * v[i + k]; yield return Spl(s / 2400); } }
        /// <summary>Hz: the frequency a sine with this much difference between samples would have.</summary>
        public float Bright(SimAudio.Part p) { double s = 0, d = 0; var v = part[(int)p]; for (int i = 1; i < v.Count; i++) { s += v[i] * v[i]; d += (v[i] - v[i - 1]) * (v[i] - v[i - 1]); } return s > 0 ? (float)(Math.Sqrt(d / s) * SR / (2 * Math.PI)) : 0; }
    }

    void Awake() { Footprints.Planted += Step; }
    void OnDestroy() { Footprints.Planted -= Step; }
    void Step(Footprints f, Vector3 p, float load, float depth, float v) { if (piece == null) return; piece.steps++; piece.how += $" {FootstepSound.KindOf(SimAudio.GroundAt(p))} {load:0} N {depth * 1000:0} mm {v:0.0} m/s,"; }

    public void Begin(string name) { piece = new Piece { name = name }; for (int i = 0; i < piece.part.Length; i++) piece.part[i] = new List<float>(); left.Clear(); right.Clear(); foreach (var e in SoundSource.All) if (e.transform.parent != null && e.transform.parent.GetComponent<AstronautSound>() != null) e.Emitter.capture = new List<float>(); }
    public void Mark(SimAudio.Part p) { markPart = (int)p; markAt = piece.part[markPart].Count; }
    public float MarkLoudest() => piece.Loudest((SimAudio.Part)markPart, markAt);

    public Piece End()
    {
        var p = piece; piece = null;
        AudioRecorder.WriteWav(System.IO.Path.Combine(dir, p.name + ".wav"), left, right, 1f);
        var s = new System.Text.StringBuilder(); for (int i = 0; i < SimAudio.PartCount; i++) { float d = p.Db((SimAudio.Part)i); if (d > 0) s.Append($"  {((SimAudio.Part)i).ToString().ToLowerInvariant()} {d:0.0}"); }
        foreach (var e in SoundSource.All) if (e.Emitter.capture != null) { double q = 0; foreach (var y in e.Emitter.capture) q += y * y; if (q > 0) s.Append($"  [{e.name.Substring(7).TrimEnd(')')} {10 * Math.Log10(q / e.Emitter.capture.Count / 4e-10):0.0}]"); e.Emitter.capture = null; }
        Debug.Log($"[AstroAudio] {p.name,-16} {left.Count / (float)SR:0.0} s, {p.steps} steps, limiter {p.limiter:0.0} dB, {SimAudio.Mixer.CostMs:0} ms/s, mean dB SPL:{s}{(p.steps > 0 ? "  steps:" + p.how.TrimEnd(',') : "")}");
        return p;
    }

    void LateUpdate()
    {
        int n = Mathf.RoundToInt(Time.deltaTime * SR); if (n <= 0 || body == null) return;
        if (l == null || l.Length != n) { l = new float[n]; r = new float[n]; x = new float[2 * n]; stems = new float[SimAudio.PartCount][]; for (int k = 0; k < stems.Length; k++) stems[k] = new float[n]; }
        SimAudio.HearFrom(outside != null ? outside : body.Look, outside != null ? 0 : 0.6f);
        SimAudio.Sync(20);
        watch.Restart(); SimAudio.Mixer.Render(l, r, n, SR, stems); watch.Stop(); cost += watch.Elapsed.TotalMilliseconds; seconds += n / (double)SR;
        float g = 1f / SimAudio.FullScalePa; for (int i = 0; i < n; i++) { x[2 * i] = l[i] * g; x[2 * i + 1] = r[i] * g; if (float.IsNaN(l[i] + r[i])) bad = true; }
        lim.Process(x, n, 2, SR); for (int i = 0; i < 2 * n; i++) if (Mathf.Abs(x[i]) > 0.95f) clipped++;
        if (piece == null) return;
        piece.limiter = Mathf.Min(piece.limiter, lim.LastReductionDb);
        for (int i = 0; i < n; i++) { left.Add(x[2 * i]); right.Add(x[2 * i + 1]); }
        for (int k = 0; k < stems.Length; k++) piece.part[k].AddRange(stems[k]);
    }
}
