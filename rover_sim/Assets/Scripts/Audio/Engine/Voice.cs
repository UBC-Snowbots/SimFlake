using System;
using System.Collections.Concurrent;
using System.Collections.Generic;

namespace SimFlake.Audio
{
    /// <summary>One event for a voice (a hit, a shower of grains, a puff, a blast): seconds from now + five numbers.</summary>
    public struct Ev { public float delay, a, b, c, d, e; }

    /// <summary>
    /// One mechanism of a sound source. The physics side (main thread) writes <see cref="p"/> (targets: Hz, watts of sound,
    /// ...) and posts events; <see cref="Render"/> (audio thread, or offline) turns them into sound pressure at 1 m (Pa).
    /// Everything a voice is made of is numbers (<see cref="kind"/>, <see cref="cfg"/>, <see cref="p"/>, events), so a network
    /// client can build the same voice and feed it (Net/NetSound.cs), and a test can render it without Unity.
    /// Targets glide (<see cref="glide"/>, one-pole), so 200 Hz physics steps don't zip or click.
    /// </summary>
    public abstract class Voice
    {
        public enum Kind : byte { Orders, Noise, Body, Grains, Puff, Blast }
        public const float RhoC = 415f;      // Pa s/m, characteristic impedance of air at 20 C

        public readonly Kind kind;
        public readonly int part;            // SimAudio.Part: whose volume it follows
        public readonly float[] cfg;         // fixed settings
        public readonly float[] p;           // targets, written by the main thread
        internal readonly float[] c;         // where the glide is
        /// <summary>s, time constant of the glide to a new target.</summary>
        public float glide = 0.006f;
        /// <summary>A <see cref="Body"/> of the same synth this voice also shakes (-1 none): a share <see cref="wet"/> (0..1) of it is
        /// heard through that body's resonances (a motor heard through its housing), the rest directly. Negative (tones only, see
        /// <see cref="Synth.Colour"/>): -wet of it follows the body's response as plain gains, nothing is sent into the body. Over 1 (noise only, <see cref="Synth.Rub"/>): share = wet - 1, level matched.</summary>
        public int into = -1; public float wet;

        internal readonly ConcurrentQueue<Ev> events = new ConcurrentQueue<Ev>();
        /// <summary>Multiplayer host: a copy of every event since the last snapshot.</summary>
        public readonly ConcurrentQueue<Ev> netEvents = new ConcurrentQueue<Ev>();
        internal bool started;

        protected Voice(Kind k, int part, float[] cfg, int targets) { kind = k; this.part = part; this.cfg = cfg; p = new float[targets]; c = new float[targets]; }

        public static Voice Create(Kind k, int part, float[] cfg)
        {
            switch (k)
            {
                case Kind.Orders: return new Orders(part, cfg);
                case Kind.Noise: return new Noise(part, cfg);
                case Kind.Body: return new Body(part, cfg);
                case Kind.Grains: return new Grains(part, cfg);
                case Kind.Puff: return new Puff(part, cfg);
                default: return new Blast(part, cfg);
            }
        }

        /// <summary>Post an event (any thread). <see cref="Synth.StepDelay"/> places it at its physics step within the frame.</summary>
        public void Post(Ev e)
        {
            if (events.Count >= 256 || float.IsNaN(e.a) || float.IsInfinity(e.a)) return;
            e.delay = Math.Max(0, e.delay) + Synth.StepDelay;
            events.Enqueue(e);
            if (Synth.RecordEvents && netEvents.Count < 48) netEvents.Enqueue(e);
        }

        /// <summary>Post as received from the host (its own delay already in it).</summary>
        public void PostRaw(Ev e) { if (events.Count < 256) events.Enqueue(e); }

        /// <summary>Index of the target that is the voice's power (W), -1 = events only.</summary>
        public abstract int WattsAt { get; }
        /// <summary>Something still sounds (a decaying mode, a queued event) though the power is 0.</summary>
        internal abstract bool Ringing { get; }
        public virtual void Silence() { if (WattsAt >= 0) p[WattsAt] = 0; }

        /// <summary>Add n samples (n &lt;= <see cref="Synth.Block"/>) of pressure at 1 m to <paramref name="o"/>.</summary>
        internal abstract void Render(float[] o, int n, float sr, float vol, Synth s);

        // glide all targets by one block; c0 keeps where they were
        protected readonly float[] c0 = new float[12];
        protected void Glide(int n, float sr)
        {
            float k = started ? 1f - (float)Math.Exp(-n / (sr * Math.Max(glide, 1e-4f))) : 1f;
            for (int i = 0; i < p.Length; i++)
            {
                float t = p[i]; if (float.IsNaN(t) || float.IsInfinity(t)) t = 0;
                c0[i] = started ? c[i] : i == WattsAt ? 0 : t;
                c[i] = i == WattsAt && !started ? t * 0.5f : c[i] + (t - c[i]) * k;
                if (i == WattsAt && c[i] < 1e-16f && t <= 0) c[i] = 0;
            }
            started = true;
        }

        // ---- unit conversions (free field, point source, at 1 m) ----
        public static float ToneAmp(float w) => w > 0 ? (float)Math.Sqrt(w * (2 * RhoC / (4 * Math.PI))) : 0;     // peak of a sine
        public static float NoiseRms(float w) => w > 0 ? (float)Math.Sqrt(w * (RhoC / (4 * Math.PI))) : 0;
        public static float Spl(float rmsPa) => 20f * (float)Math.Log10(Math.Max(rmsPa, 1e-9) / 2e-5);
        /// <summary>Sound power (W) that gives this level (dB SPL) at 1 m.</summary>
        public static float WattsForSpl(float db) { double pa = 2e-5 * Math.Pow(10, db / 20); return (float)(pa * pa * 4 * Math.PI / RhoC); }
        protected static float Finite(float v) => float.IsNaN(v) || float.IsInfinity(v) ? 0 : v;
    }

    /// <summary>
    /// The voices of one sound source and their render. Pure C# (no Unity objects), see tools/audio/rig.
    /// </summary>
    public sealed class Synth
    {
        /// <summary>Samples rendered at a time: glides and slow modulation move once per block.</summary>
        public const int Block = 128;
        /// <summary>The simulation's speed relative to real time: slow motion lowers every pitch.</summary>
        public static volatile float PitchScale = 1f;
        internal static float PitchScaleOr1 => PitchScale > 0.05f ? PitchScale : 1f;
        /// <summary>s: how far into this frame the current physics step lies (several steps run at once per frame; their hits
        /// are heard at their own times, not all together). Set by SimAudioDriver, 0 offline.</summary>
        public static volatile float StepDelay;
        public static volatile bool RecordEvents;
        /// <summary>Gain of a part (volumes, master, mute). SimAudio.Volume in the game.</summary>
        public static Func<int, float> Volume = _ => 1f;

        public readonly List<Voice> voices = new List<Voice>();
        internal uint rng;
        readonly float[] tmp = new float[Block];

        public Synth(int seed = 1) { rng = 0x9E3779B9u ^ ((uint)seed * 2654435761u); if (rng == 0) rng = 1; for (int i = 0; i < 8; i++) Rand01(); }

        internal float Rand01() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (rng >> 8) * (1f / 16777216f); }
        internal float RandPm() => Rand01() * 2f - 1f;
        /// <summary>About normal, sigma 1, within +-3.</summary>
        internal float Gauss() => (Rand01() + Rand01() + Rand01() + Rand01() + Rand01() + Rand01() - 3f) * 1.41421f;

        // ---- building ----
        T Add<T>(T v) where T : Voice { lock (this) voices.Add(v); return v; }
        public Voice Add(Voice.Kind k, int part, float[] cfg) => Add(Voice.Create(k, part, cfg));
        public Orders AddOrders(int part, float irregular, float drift, params float[] orderShare) => Add(new Orders(part, Orders.Cfg(irregular, drift, orderShare)));
        public Noise AddNoise(int part, float hz, float q, float lowpass = 0) { var v = new Noise(part, new float[0]); v.p[Noise.Hz] = hz; v.p[Noise.Q] = q; v.p[Noise.Lowpass] = lowpass; return Add(v); }
        public Body AddBody(int part, float click, params float[] modes) => Add(new Body(part, Body.Cfg(click, 1, 0, modes)));
        /// <summary>A body struck by a regular train of <paramref name="perRev"/> different members (lugs, bars) per turn.</summary>
        public Body AddTrainBody(int part, float click, int perRev, float pattern, params float[] modes) => Add(new Body(part, Body.Cfg(click, perRev, pattern, modes)));
        public Grains AddGrains(int part, float spreadOctaves, float cycles) => Add(new Grains(part, new[] { spreadOctaves, cycles }));
        public Puff AddPuff(int part, float q, float squash = 0) => Add(new Puff(part, squash > 0 ? new[] { q, squash } : new[] { q }));
        public Blast AddBlast(int part) => Add(new Blast(part, new float[0]));
        /// <summary>Let a share of a voice shake a body of this synth.</summary>
        public T Through<T>(T v, Body b, float wet) where T : Voice { v.into = voices.IndexOf(b); v.wet = wet; return v; }

        /// <summary>Noise heard through a body, its level kept: however narrow or low the noise, the watts asked for come out (plain
        /// <see cref="Through{T}"/> keeps them only for white noise: a rumble fed into low modes comes out 15 dB up).</summary>
        public Noise Rub(Noise v, Body b, float share) { v.into = voices.IndexOf(b); v.wet = 1 + Math.Min(Math.Max(share, 0.001f), 1); return v; }
        /// <summary>Tones heard through a body, the cheap way: as they sweep, each partial swells and fades with the body's response at its
        /// pitch (one table look-up a block, no filter per sample), and the body stays free to rest. Averaged over a sweep the watts stay
        /// what was asked for. Right for tones that glide slower than the modes decay: all shafts.</summary>
        public Orders Colour(Orders v, Body b, float share) { v.into = voices.IndexOf(b); v.wet = -Math.Min(Math.Max(share, 0), 1); return v; }

        public void Silence() { foreach (var v in voices) v.Silence(); }

        /// <summary>Upper estimate of the pressure (Pa RMS at 1 m) the continuous voices make now, and whether anything rings.</summary>
        public float Loudness(out bool ringing)
        {
            ringing = false; float w = 0;
            lock (this) foreach (var v in voices)
            {
                float vol = Volume(v.part);
                if (vol <= 0) continue;
                int k = v.WattsAt;
                if (k >= 0) w += Math.Max(v.p[k], v.c[k]) * vol * vol;
                if (v.Ringing) ringing = true;
            }
            return Voice.NoiseRms(w);
        }

        /// <summary>n (&lt;= Block) samples of pressure at 1 m into <paramref name="o"/> (overwritten). <paramref name="stems"/>: one array
        /// per part (or null), added to from <paramref name="stemAt"/> on, times <paramref name="stemGain"/>.</summary>
        public void Render(float[] o, int n, float sr, float[][] stems = null, int stemAt = 0, float stemGain = 1)
        {
            Array.Clear(o, 0, n);
            lock (this)
            {
                // what shakes a body first, then the bodies
                for (int pass = 0; pass < 2; pass++)
                    foreach (var v in voices)
                    {
                        if (v is Body != (pass == 1)) continue;
                        float vol = Volume(v.part);
                        Array.Clear(tmp, 0, n);
                        if (v is Orders t) t.colour = v.wet < 0 && v.into >= 0 && v.into < voices.Count ? voices[v.into] as Body : null;
                        v.Render(tmp, n, sr, vol, this);
                        float dry = 1;
                        if (v.into >= 0 && v.wet > 0 && v.into < voices.Count && voices[v.into] is Body b)
                        {
                            float share = v.wet > 1 ? v.wet - 1 : v.wet, g = (float)Math.Sqrt(share); dry = (float)Math.Sqrt(1 - share);
                            if (v.wet > 1 && v is Noise nv) g *= nv.match;
                            // (a silent voice must not keep the body busy)
                            bool any = false; for (int i = 0; i < n && !any; i++) any = tmp[i] != 0;
                            if (any) b.Feed(tmp, n, g);
                        }
                        Mix(o, tmp, n, dry);
                        if (stems != null) { var st = stems[v.part]; float g = dry * stemGain; for (int i = 0; i < n; i++) st[stemAt + i] += tmp[i] * g; }
                    }
            }
        }

        static unsafe void Mix(float[] o, float[] x, int n, float g) { double k = g; fixed (float* po = o, px = x) for (int i = 0; i < n; i++) po[i] += (float)(px[i] * k); }

        // ---- sine table (14 bits of a 32-bit phase that wraps by itself) ----
        internal const int TableShift = 18;
        internal const double Turn = 4294967296.0;
        internal static readonly float[] Sine = BuildSine();
        static float[] BuildSine() { var t = new float[1 << 14]; for (int i = 0; i < t.Length; i++) t[i] = (float)Math.Sin(2 * Math.PI * i / t.Length); return t; }
        internal static float Sin(double turns) { turns -= Math.Floor(turns); return Sine[(int)(turns * 16384) & 16383]; }
    }
}
