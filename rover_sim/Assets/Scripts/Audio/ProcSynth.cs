using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// A small procedural synthesiser with no audio assets. The physics side (<see cref="WheelSound"/> and the other *Sound
/// classes, main thread) sets targets in physical units: frequency in Hz, amplitude as sound pressure in Pa at 1 m from the
/// source. <see cref="Render"/> runs on the audio thread (or offline in <see cref="AudioRecorder"/>) and turns them into
/// samples. It has three kinds of voices:
///   - <see cref="Tone"/>: a sine partial (motor and gear whine, PWM, stepper step rate);
///   - <see cref="Band"/>: white noise through a band-pass (bearing and brush hiss, sand hiss, tyre scrub);
///   - <see cref="Ring"/>: a bank of decaying resonances hit by impulses: random (Poisson) grains (gravel crunch, rattle),
///     a regular pulse train (brush commutation, tread lugs) or single hits (impacts, backlash, lost steps).
/// Each voice belongs to one <see cref="SimAudio.Part"/>; its volume (Esc &gt; AUDIO) is applied here.
/// Targets are plain float fields, written by the main thread and read once per audio buffer. Each buffer moves linearly
/// from the old to the new values, so 200 Hz physics updates don't click.
/// </summary>
public sealed class ProcSynth
{
    public const float RhoC = 415f;   // Pa·s/m, characteristic impedance of air (20 °C)

    // ---- unit conversions (free field, point source, at 1 m) ----

    /// <summary>Peak amplitude (Pa at 1 m) of a sine radiating <paramref name="watts"/> of sound power.</summary>
    public static float ToneAmp(float watts) => watts > 0 ? (float)Math.Sqrt(2.0 * watts * RhoC / (4 * Math.PI)) : 0;
    /// <summary>RMS pressure (Pa at 1 m) of a noise radiating <paramref name="watts"/>.</summary>
    public static float NoiseRms(float watts) => watts > 0 ? (float)Math.Sqrt(watts * RhoC / (4 * Math.PI)) : 0;
    /// <summary>Sound pressure level (dB re 20 µPa) of an RMS pressure.</summary>
    public static float Spl(float rmsPa) => 20f * (float)Math.Log10(Math.Max(rmsPa, 1e-9) / 2e-5);

    public sealed class Tone
    {
        public int part;
        public float freq, amp;               // targets: Hz, Pa peak at 1 m
        public float jitter = 0.002f;         // relative random frequency wander (real tones are never pure)
        public float flutter = 0.05f;         // relative random amplitude wander
        internal uint phase;
        internal float curF, curA, wander, flut;
    }

    public sealed class Band
    {
        public int part;
        public float freq = 1000, q = 1, rms; // targets: centre Hz, Q, Pa RMS at 1 m
        public float modDepth, modRate = 5;   // slow random amplitude modulation (texture)
        /// <summary>Hz, an extra one-pole low-pass after the band-pass (0 = none): the band-pass alone falls only 6 dB per
        /// octave above its centre, and white noise's top octaves then hiss ("fizz"). The level stays the target RMS.</summary>
        public float lowpass;
        internal float curF = 1000, curQ = 1, curR, ic1, ic2, lp, mod, modTarget, modTimer, norm = 1, normF = -1, normQ = -1, normL = -1;
    }

    public sealed class Ring
    {
        public int part;
        public readonly float[] freq, decay, gain;   // per mode: Hz, s (amplitude time constant), relative amplitude
        /// <summary>Poisson impulses per second and the RMS peak pressure of each (Pa at 1 m): grains, rattle.</summary>
        public float rate, grainAmp;
        /// <summary>Regular pulse train (Hz) and the peak pressure of each pulse: commutator, tread lugs.</summary>
        public float pulseHz, pulseAmp;
        public float pulseJitter = 0.15f;
        internal readonly float[] y1, y2, a1, a2, b;
        internal float curRate, curGrain, curPulseHz, curPulseAmp, quiet;
        internal double pulsePhase;   // fraction of a period to the next pulse
        internal readonly ConcurrentQueue<Hit> hits = new ConcurrentQueue<Hit>();
        internal readonly List<Hit> pending = new List<Hit>();
        internal float nextGrain;

        public Ring(int part, params float[] modes)   // freq, decay, gain triplets
        {
            this.part = part;
            int n = modes.Length / 3;
            if (n < 1 || n > 4) throw new ArgumentException("a Ring has 1 to 4 modes");
            freq = new float[n]; decay = new float[n]; gain = new float[n];
            y1 = new float[4]; y2 = new float[4]; a1 = new float[4]; a2 = new float[4]; b = new float[4];
            for (int i = 0; i < n; i++) { freq[i] = modes[3 * i]; decay[i] = modes[3 * i + 1]; gain[i] = modes[3 * i + 2]; }
        }

        /// <summary>Peak pressure (Pa at 1 m) of one hit that radiates <paramref name="joules"/> of sound in all.</summary>
        public float AmpForEnergy(float joules)
        {
            // a decaying sine p0 g e^(-t/tau) radiates (4 pi / rho c) p0² g² tau / 4 per mode
            double s = 0;
            for (int i = 0; i < freq.Length; i++) s += gain[i] * gain[i] * decay[i];
            return joules > 0 && s > 0 ? (float)Math.Sqrt(joules * RhoC / (Math.PI * s)) : 0;
        }

        /// <summary>One impulse of peak <paramref name="amp"/> (Pa at 1 m), <paramref name="delay"/> seconds from now. Any thread.</summary>
        public void Hit(float amp, float delay = 0)
        {
            if (amp <= 0 || hits.Count >= 512) return;
            hits.Enqueue(new Hit { amp = amp, delay = delay });
            if (RecordHits && NetHits.Count < 64) NetHits.Enqueue(new Vector2(amp, delay));
        }
        /// <summary>Multiplayer host: the hits since the last snapshot (amp, delay), for the clients' copies of this sound.</summary>
        public readonly ConcurrentQueue<Vector2> NetHits = new ConcurrentQueue<Vector2>();
        /// <summary>A hit radiating <paramref name="joules"/>.</summary>
        public void HitEnergy(float joules, float delay = 0) => Hit(AmpForEnergy(joules), delay);
    }

    internal struct Hit { public float amp, delay; }

    public readonly List<Tone> tones = new List<Tone>();
    public readonly List<Band> bands = new List<Band>();
    public readonly List<Ring> rings = new List<Ring>();

    /// <summary>Scales every frequency: the simulation's speed relative to real time (slow motion lowers the pitch).</summary>
    public static volatile float PitchScale = 1f;
    /// <summary>Multiplayer host: rings keep their hits in <see cref="Ring.NetHits"/> too.</summary>
    public static volatile bool RecordHits;

    public Tone AddTone(int part) { var t = new Tone { part = part }; lock (this) tones.Add(t); return t; }
    public Band AddBand(int part, float freq, float q) { var b = new Band { part = part, freq = freq, q = q, curF = freq, curQ = q }; lock (this) bands.Add(b); return b; }
    public Ring AddRing(int part, params float[] modes) { var r = new Ring(part, modes); lock (this) rings.Add(r); return r; }

    /// <summary>Silence every continuous voice (targets to 0). Hits already queued still play.</summary>
    public void Silence()
    {
        foreach (var t in tones) t.amp = 0;
        foreach (var b in bands) b.rms = 0;
        foreach (var r in rings) { r.rate = 0; r.pulseAmp = 0; }
    }

    /// <summary>False when every voice's part is at volume 0 (muted, master 0, or its parts turned down): the live
    /// emitter then outputs silence without rendering (the voices' state just doesn't advance meanwhile).</summary>
    public bool Audible()
    {
        if (SimAudio.Muted || SimAudio.Master <= 0) return false;
        lock (this)
        {
            foreach (var t in tones) if (SimAudio.Volume(t.part) > 0) return true;
            foreach (var b in bands) if (SimAudio.Volume(b.part) > 0) return true;
            foreach (var r in rings) if (SimAudio.Volume(r.part) > 0) return true;
        }
        return false;
    }

    // ---------------------------------------------------------------- rendering (audio thread)

    const int TableBits = 14, TableShift = 32 - TableBits;
    static readonly float[] sine = BuildSine();
    static float[] BuildSine()
    {
        int n = 1 << TableBits;
        var t = new float[n];
        for (int i = 0; i < n; i++) t[i] = (float)Math.Sin(2 * Math.PI * i / n);
        return t;
    }

    float[] exc = new float[0];
    uint rng = 0x9E3779B9u;
    public ProcSynth(int seed = 1) { rng ^= (uint)seed * 2654435761u; if (rng == 0) rng = 1; }

    float Rand01()  // [0, 1)
    {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        return (rng >> 8) * (1f / 16777216f);
    }
    float RandPm() => Rand01() * 2f - 1f;

    /// <summary>
    /// Renders <paramref name="n"/> mono samples in Pa at 1 m. Overwrites <paramref name="mix"/>[0..n). If
    /// <paramref name="stems"/> is given (one array per part, recorder), each part's share is added to its own array too.
    /// </summary>
    public void Render(float[] mix, int n, int sampleRate, float[][] stems = null)
    {
        Array.Clear(mix, 0, n);
        if (n <= 0) return;
        float sr = sampleRate, inv = 1f / n, nyq = 0.45f * sr, pitch = PitchScale;
        lock (this)
        {
            // partials 50 dB below this source's loudest one are masked by it: skip them (saves most of the CPU at low speed)
            float loudest = 0;
            foreach (var t in tones) { float v = t.amp * SimAudio.Volume(t.part); if (v > loudest) loudest = v; }
            float floor = Math.Max(loudest * 0.003f, 1e-5f);
            foreach (var t in tones) RenderTone(t, mix, n, sr, inv, nyq, pitch, stems, floor);
            foreach (var b in bands) RenderBand(b, mix, n, sr, inv, nyq, pitch, stems);
            foreach (var r in rings) RenderRing(r, mix, n, sr, inv, nyq, pitch, stems);
        }
    }

    void RenderTone(Tone t, float[] mix, int n, float sr, float inv, float nyq, float pitch, float[][] stems, float floor)
    {
        float vol = SimAudio.Volume(t.part);
        float f1 = t.freq * pitch, a1 = t.amp * vol;
        if (f1 > nyq || f1 <= 0 || float.IsNaN(f1)) a1 = 0;
        if (float.IsNaN(a1)) a1 = 0;
        if (a1 < floor) a1 = 0;   // masked by the source's loudest partial (or inaudible): not worth the CPU
        float f0 = t.curF > 0 ? t.curF : f1, a0 = t.curA;
        if (a0 <= 0 && a1 <= 0) { t.curA = 0; t.curF = f1; return; }
        // slow random wander of pitch and level, once per buffer
        t.wander = Clamp(t.wander * 0.9f + RandPm() * 0.35f, -1, 1);
        t.flut = Clamp(t.flut * 0.8f + RandPm() * 0.5f, -1, 1);
        f1 *= 1f + t.jitter * t.wander; a1 *= 1f + t.flutter * t.flut;
        // 32-bit phase that wraps by itself; top 14 bits index the sine table (no interpolation needed at that size)
        const double Turn = 4294967296.0;
        int inc = (int)(uint)(f0 / sr * Turn), inc1 = (int)(uint)(f1 / sr * Turn);
        int dInc = (int)((inc1 - (long)inc) / n);
        float a = a0, da = (a1 - a0) * inv;
        uint ph = t.phase;
        float[] tab = sine, stem = stems?[t.part];
        if (stem == null)
            for (int i = 0; i < n; i++)
            {
                inc += dInc; a += da; ph += (uint)inc;
                mix[i] += tab[ph >> TableShift] * a;
            }
        else
            for (int i = 0; i < n; i++)
            {
                inc += dInc; a += da; ph += (uint)inc;
                float v = tab[ph >> TableShift] * a;
                mix[i] += v; stem[i] += v;
            }
        t.phase = ph; t.curF = f1; t.curA = a1;
    }

    void RenderBand(Band b, float[] mix, int n, float sr, float inv, float nyq, float pitch, float[][] stems)
    {
        float vol = SimAudio.Volume(b.part);
        float r1 = b.rms * vol;
        if (float.IsNaN(r1)) r1 = 0;
        float r0 = b.curR;
        if (r0 < 1e-7f && r1 < 1e-7f) { b.curR = 0; b.ic1 = b.ic2 = 0; return; }
        float f = Math.Min(Math.Max(b.freq * pitch, 20f), nyq), q = Math.Max(b.q, 0.3f);
        b.curF = f; b.curQ = q;
        // TPT state-variable filter (Simper), band-pass normalised to unity peak gain
        float g = (float)Math.Tan(Math.PI * f / sr), kq = 1f / q;
        float c1 = 1f / (1f + g * (g + kq)), c2 = g * c1, c3 = g * c2;
        float fl = b.lowpass > 0 ? Math.Min(b.lowpass * pitch, nyq) : 0, al = fl > 0 ? 1f - (float)Math.Exp(-2 * Math.PI * fl / sr) : 1f;
        // white noise of variance 1/3 (uniform) through the band-pass: RMS = sqrt(sum h² / 3) from the filter's own impulse
        // response (exact, also where the bilinear transform squeezes broad high bands); recomputed when f or Q move
        if (Math.Abs(f - b.normF) > 0.01f * f || Math.Abs(q - b.normQ) > 0.01f * q || Math.Abs(fl - b.normL) > 0.01f * (fl + 1))
        {
            double e = 0; float s1 = 0, s2 = 0, l = 0;
            for (int i = 0; i < 4096; i++)
            {
                float v0 = i == 0 ? 1 : 0, v3 = v0 - s2, v1 = c1 * s1 + c2 * v3, v2 = s2 + c2 * s1 + c3 * v3;
                s1 = 2 * v1 - s1; s2 = 2 * v2 - s2;
                l += (v1 * kq - l) * al;
                e += l * l;
            }
            b.norm = 1f / (float)Math.Sqrt(Math.Max(e / 3.0, 1e-12)); b.normF = f; b.normQ = q; b.normL = fl;
        }
        float norm = b.norm;
        // slow random modulation of the level
        if (b.modDepth > 0)
        {
            b.modTimer -= n / sr;
            if (b.modTimer <= 0) { b.modTarget = RandPm(); b.modTimer = 1f / Math.Max(b.modRate, 0.1f) * (0.5f + Rand01()); }
        }
        float m0 = b.mod, m1 = b.modDepth > 0 ? b.mod + (b.modTarget - b.mod) * Math.Min(1f, n / sr * b.modRate * 2f) : 0;
        float a0 = r0 * norm * (1f + b.modDepth * m0 * 0.8f), a1 = r1 * norm * (1f + b.modDepth * m1 * 0.8f);
        float da = (a1 - a0) * inv, a = a0;
        float ic1 = b.ic1, ic2 = b.ic2, lpv = b.lp;
        float[] stem = stems?[b.part];
        for (int i = 0; i < n; i++)
        {
            a += da;
            float v0 = RandPm();
            float v3 = v0 - ic2, v1 = c1 * ic1 + c2 * v3, v2 = ic2 + c2 * ic1 + c3 * v3;
            ic1 = 2 * v1 - ic1; ic2 = 2 * v2 - ic2;
            lpv += (v1 * kq - lpv) * al;
            float s = lpv * a;
            mix[i] += s;
            if (stem != null) stem[i] += s;
        }
        if (float.IsNaN(ic1) || float.IsNaN(ic2) || float.IsNaN(lpv)) { ic1 = ic2 = lpv = 0; }
        b.ic1 = ic1; b.ic2 = ic2; b.lp = lpv; b.mod = m1; b.curR = r1;
    }

    void RenderRing(Ring r, float[] mix, int n, float sr, float inv, float nyq, float pitch, float[][] stems)
    {
        float vol = SimAudio.Volume(r.part);
        int m = r.freq.Length;   // the other slots of the 4 stay zero
        // coefficients (pitch can change, so every buffer)
        for (int k = 0; k < m; k++)
        {
            float f = Math.Min(r.freq[k] * pitch, nyq);
            double th = 2 * Math.PI * f / sr, rad = Math.Exp(-1.0 / (Math.Max(r.decay[k], 1e-4f) * sr));
            r.a1[k] = (float)(2 * rad * Math.Cos(th));
            r.a2[k] = (float)(-rad * rad);
            r.b[k] = (float)Math.Sin(th) * r.gain[k];
        }
        // hits arrive once per physics step but the buffer is ~20 ms: spread them over it instead of stacking them on sample 0
        float bufS = n / sr;
        while (r.hits.TryDequeue(out var hit)) if (r.pending.Count < 1024) { hit.delay += Rand01() * bufS; r.pending.Add(hit); }
        float rate1 = r.rate * pitch, grain1 = r.grainAmp * vol, ph1 = r.pulseHz * pitch, pa1 = r.pulseAmp * vol;
        if (float.IsNaN(rate1) || float.IsNaN(grain1)) { rate1 = 0; grain1 = 0; }
        if (float.IsNaN(ph1) || float.IsNaN(pa1)) { ph1 = 0; pa1 = 0; }
        bool excited = r.pending.Count > 0 || (rate1 > 0 && grain1 > 1e-7f) || (ph1 > 0 && pa1 > 1e-7f) || r.curGrain > 1e-7f || r.curPulseAmp > 1e-7f;
        if (!excited && r.quiet > 0.5f) { r.curRate = 0; r.curGrain = 0; r.curPulseAmp = 0; return; }

        if (exc.Length < n) exc = new float[n];
        Array.Clear(exc, 0, n);
        // grains: Poisson arrivals, drawn as gaps between them (not a random number per sample)
        float rateAvg = 0.5f * (r.curRate + rate1), grainAvg = 0.5f * (r.curGrain + grain1);
        if (rateAvg > 0 && grainAvg > 0)
        {
            // the clock to the next grain is kept in mean gaps, so it stretches and shrinks with the rate
            float gap = sr / rateAvg, t = r.nextGrain * gap;
            while (t < n)
            {
                // grain sizes vary: Rayleigh amplitudes (mean square 1, so grainAmp stays the RMS). Not exponential: its
                // long tail fired the odd grain 20 dB over the rest, which crackled like a clipping speaker
                float e = (float)Math.Sqrt(-Math.Log(1e-6 + Rand01()));
                exc[(int)t] += grainAvg * e * (Rand01() < 0.5f ? -1f : 1f);
                t += gap * -(float)Math.Log(1e-6 + Rand01());
            }
            r.nextGrain = (t - n) / gap;
        }
        else if (r.nextGrain <= 0) r.nextGrain = -(float)Math.Log(1e-6 + Rand01());
        // regular pulses (with some jitter in time and size)
        float phzAvg = 0.5f * ((r.curPulseHz > 0 ? r.curPulseHz : ph1) + ph1), paAvg = 0.5f * (r.curPulseAmp + pa1);
        if (phzAvg > 0 && paAvg > 0)
        {
            double t = r.pulsePhase * sr / phzAvg;   // samples to the next pulse
            float period = sr / phzAvg;
            while (t < n)
            {
                exc[(int)t] += paAvg * (1f + RandPm() * r.pulseJitter);
                t += period * (1f + RandPm() * r.pulseJitter * 0.5f);
            }
            r.pulsePhase = (t - n) / period;
        }
        // single hits due in this buffer go to their sample; later ones wait
        float buf = n / sr;
        for (int i = r.pending.Count - 1; i >= 0; i--)
        {
            var h = r.pending[i];
            if (h.delay < buf) { exc[Math.Min((int)(h.delay * sr), n - 1)] += h.amp * vol; r.pending.RemoveAt(i); }
            else { h.delay -= buf; r.pending[i] = h; }
        }
        // up to four resonances, in locals
        float b0 = r.b[0], b1 = r.b[1], b2 = r.b[2], b3 = r.b[3];
        float p0 = r.a1[0], p1 = r.a1[1], p2 = r.a1[2], p3 = r.a1[3], q0 = r.a2[0], q1 = r.a2[1], q2 = r.a2[2], q3 = r.a2[3];
        float y10 = r.y1[0], y11 = r.y1[1], y12 = r.y1[2], y13 = r.y1[3], y20 = r.y2[0], y21 = r.y2[1], y22 = r.y2[2], y23 = r.y2[3];
        float[] stem = stems?[r.part];
        float peak = 0;
        for (int i = 0; i < n; i++)
        {
            float x = exc[i];
            float z0 = b0 * x + p0 * y10 + q0 * y20; y20 = y10; y10 = z0;
            float z1 = b1 * x + p1 * y11 + q1 * y21; y21 = y11; y11 = z1;
            float z2 = b2 * x + p2 * y12 + q2 * y22; y22 = y12; y12 = z2;
            float z3 = b3 * x + p3 * y13 + q3 * y23; y23 = y13; y13 = z3;
            float s = z0 + z1 + z2 + z3;
            mix[i] += s;
            if (stem != null) stem[i] += s;
            float abs = s < 0 ? -s : s;
            if (abs > peak) peak = abs;
        }
        if (float.IsNaN(peak)) y10 = y11 = y12 = y13 = y20 = y21 = y22 = y23 = 0;
        r.y1[0] = y10; r.y1[1] = y11; r.y1[2] = y12; r.y1[3] = y13; r.y2[0] = y20; r.y2[1] = y21; r.y2[2] = y22; r.y2[3] = y23;
        r.quiet = peak < 1e-6f && !excited ? r.quiet + buf : 0;
        r.curRate = rate1; r.curGrain = grain1; r.curPulseHz = ph1; r.curPulseAmp = pa1;
    }

    static float Clamp(float v, float lo, float hi) => v < lo ? lo : v > hi ? hi : v;
}
