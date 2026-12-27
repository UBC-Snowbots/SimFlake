using System;
using System.Collections.Generic;

namespace SimFlake.Audio
{
    /// <summary>
    /// Many small separate contacts: gravel under a tyre, crust breaking, sand thrown on metal, loose parts rattling. Every grain is
    /// its own little hit with its own pitch (log-normal around <see cref="Hz"/>, <c>spread</c> octaves), size (bigger = lower and
    /// louder) and moment (Poisson, or in clusters: stones settle in little avalanches), about <c>cycles</c> cycles long.
    /// cfg: spread (octaves), cycles. Targets: watts, grains per second, Hz, cluster (0 = even .. 1 = bunches).
    /// Events: <see cref="Shower"/>.
    /// </summary>
    public sealed class Grains : Voice
    {
        public const int Watts = 0, Rate = 1, Hz = 2, Cluster = 3;
        const int Max = 128, MaxRate = 2500;
        struct G { public float y1, y2, a1, a2, left; public int at; }
        readonly G[] g = new G[Max]; int ng;
        readonly List<Ev> queue = new List<Ev>(256);             // grains of showers: delay, a = J, b = Hz
        float next = 1, burst, burstTo = 1;
        public Grains(int part, float[] cfg) : base(Kind.Grains, part, cfg, 4) { p[Hz] = 1000; }
        public override int WattsAt => Watts;
        internal override bool Ringing => ng > 0 || queue.Count > 0 || !events.IsEmpty;
        public void Set(float rate, float watts, float hz, float cluster = 0) { p[Rate] = rate; p[Watts] = rate > 0 ? watts : 0; p[Hz] = hz; p[Cluster] = cluster; }
        /// <summary><paramref name="count"/> grains radiating <paramref name="joules"/> in all over about <paramref name="seconds"/>, most at the start.</summary>
        public void Shower(float joules, float count, float seconds, float hz, float delay = 0)
        { if (joules > 0 && count >= 0.5f) Post(new Ev { a = joules, b = count, c = seconds, d = hz, delay = delay }); }

        void Start(float joules, float hz, int at, float sr, float vol, Synth s)
        {
            if (ng >= Max) return;
            float x = Math.Min(2.2f, Math.Max(-2.2f, s.Gauss())), k = (float)Math.Pow(2, cfg[0] * x);
            float f = Math.Min(Math.Max(hz * k * Synth.PitchScale, 40f), 0.42f * sr), tau = Math.Max(cfg[1], 0.3f) / f;
            // size: energy exponential (amplitude Rayleigh), the low ones heavier. Capped: no freak grain that crackles
            float e = Math.Min(4f, Math.Max(0f, -(float)Math.Log(1e-6 + s.Rand01()))) * (float)Math.Pow(k, -0.8);
            float amp = (float)Math.Sqrt(joules * e * RhoC / (Math.PI * tau)) * vol * (s.Rand01() < 0.5f ? -1 : 1);
            double th = 2 * Math.PI * f / sr, r = Math.Exp(-1.0 / (tau * sr));
            g[ng++] = new G { a1 = (float)(2 * r * Math.Cos(th)), a2 = (float)(-r * r), y1 = 0, y2 = -(float)(amp * Math.Sin(th) / (r * r)), at = at, left = 5f * tau * sr };
        }

        internal override void Render(float[] o, int n, float sr, float vol, Synth s)
        {
            Glide(n, sr); float dt = n / sr;
            while (events.TryDequeue(out var e))
            {
                int k = Math.Min(200, Math.Max(1, (int)Math.Round(e.b)));
                for (int i = 0; i < k && queue.Count < 600; i++)
                    queue.Add(new Ev { a = e.a / k, b = e.d, delay = e.delay + e.c * 0.33f * -(float)Math.Log(1e-3 + 0.999 * s.Rand01()) * (0.3f + 0.7f * s.Rand01()) });     // (never below 0: that would write before the block)
            }
            for (int i = queue.Count - 1; i >= 0; i--)
            {
                var q = queue[i];
                if (q.delay < dt) { Start(q.a, q.b, Math.Max(0, Math.Min((int)(q.delay * sr), n - 1)), sr, vol, s); queue[i] = queue[queue.Count - 1]; queue.RemoveAt(queue.Count - 1); }
                else { q.delay -= dt; queue[i] = q; }
            }
            float rate = Math.Min(c[Rate], MaxRate) * Synth.PitchScale, w = 0.5f * (c[Watts] + c0[Watts]);
            if (rate > 0 && w > 0)
            {
                float cl = c[Cluster];
                if (cl > 0) { if (s.Rand01() < 0.05f) burstTo = s.Rand01() < 0.35f ? 1 + 2 * cl : 1 - 0.7f * cl; burst += (burstTo - burst) * 0.15f; rate *= Math.Max(0.1f, burst); }
                rate = Math.Max(rate, 1f); float gap = sr / rate, t = next * gap, je = w / Math.Max(Math.Min(c[Rate], MaxRate), 30f);   // at least 30/s: a trickle of power is never a few big cracks
                while (t < n) { Start(je, c[Hz], Math.Max(0, (int)t), sr, vol, s); t += gap * Math.Max(0, -(float)Math.Log(1e-6 + s.Rand01())); }
                next = (t - n) / gap;
            }
            for (int j = ng - 1; j >= 0; j--)
            {
                ref G q = ref g[j]; double y1 = q.y1, y2 = q.y2, a1 = q.a1, a2 = q.a2;
                unsafe
                {
                    fixed (float* po = o)
                    {
                        int i = q.at;
                        for (; i + 1 < n; i += 2) { y2 = a1 * y1 + a2 * y2; po[i] += (float)y2; y1 = a1 * y2 + a2 * y1; po[i + 1] += (float)y1; }
                        for (; i < n; i++) { double y = a1 * y1 + a2 * y2; y2 = y1; y1 = y; po[i] += (float)y; }
                    }
                }
                q.y1 = (float)y1; q.y2 = (float)y2; q.left -= n - q.at; q.at = 0;
                if (q.left <= 0) g[j] = g[--ng];
            }
        }
    }

    /// <summary>
    /// Bursts of air or soil: noise that swells and dies away, its pitch sliding from f0 to f1 (a boot's hush, a breath, a valve, the
    /// roar after a shot). cfg: Q, squash (0 = noise as it comes, peaks 4 x its RMS; 2-4 = pressed flat like something far too loud for the ear:
    /// the same peak carries up to 8 dB more). Events: <see cref="Blow"/>.
    /// </summary>
    public sealed class Puff : Voice
    {
        struct P { public float t, amp, att, dec, f0, f1, s1, s2, l; }
        readonly P[] ps = new P[10]; int np; readonly List<Ev> waiting = new List<Ev>(16);
        public Puff(int part, float[] cfg) : base(Kind.Puff, part, cfg, 1) { }
        public override int WattsAt => -1;
        internal override bool Ringing => np > 0 || waiting.Count > 0 || !events.IsEmpty;
        /// <summary>Radiates <paramref name="joules"/>: rises over ~<paramref name="attack"/> s, dies with time constant <paramref name="decay"/> s.</summary>
        public void Blow(float joules, float attack, float decay, float hz, float hzEnd = 0, float delay = 0)
        { if (joules > 0) Post(new Ev { a = joules, b = Math.Max(attack, 1e-4f), c = Math.Max(decay, 1e-3f), d = hz, e = hzEnd > 0 ? hzEnd : hz, delay = delay }); }

        internal override void Render(float[] o, int n, float sr, float vol, Synth s)
        {
            float dt = n / sr;
            while (events.TryDequeue(out var e)) if (waiting.Count < 64) waiting.Add(e);
            for (int i = waiting.Count - 1; i >= 0; i--)
            {
                var e = waiting[i];
                if (e.delay >= dt) { e.delay -= dt; waiting[i] = e; continue; }
                waiting.RemoveAt(i); if (np >= ps.Length) continue;
                // integral of ((1 - e^(-t/a)) e^(-t/d))^2
                double ia = 1.0 / e.b, id = 1.0 / e.c, e2 = 1 / (2 * id) - 2 / (ia + 2 * id) + 1 / (2 * ia + 2 * id);
                ps[np++] = new P { t = -e.delay, amp = NoiseRms((float)(e.a / Math.Max(e2, 1e-9))), att = e.b, dec = e.c, f0 = e.d, f1 = e.e };
            }
            float qf = Math.Max(cfg[0], 0.3f), kq = 1 / qf;
            for (int j = np - 1; j >= 0; j--)
            {
                ref P q = ref ps[j];
                float mix = 1f - (float)Math.Exp(-Math.Max(q.t, 0) / q.dec), f = Math.Min(Math.Max((q.f0 + (q.f1 - q.f0) * mix) * Synth.PitchScale, 20), 0.4f * sr);
                float g = (float)Math.Tan(Math.PI * f / sr), k1 = 1f / (1f + g * (g + kq)), k2 = g * k1, k3 = g * k2, al = 1f - (float)Math.Exp(-2 * Math.PI * Math.Min(2.2f * f, 0.45f * sr) / sr);
                // noise bandwidth of the band-pass + low-pass: RMS ~ sqrt(pi/2 f/Q 2/sr / 3) (x 0.735 for the low-pass, measured)
                float norm = 1f / (0.735f * (float)Math.Sqrt(Math.PI * f / qf / sr / 3)), A = q.amp * norm * vol, i1 = q.s1, i2 = q.s2, l = q.l;
                float sq = cfg.Length > 1 ? cfg[1] : 0, As = sq > 0 ? q.amp * vol * (float)Math.Sqrt(1 + 1.5f * (float)Math.Pow(sq, -1.45)) : 0;      // (RMS of tanh(sq x noise), fitted for 1..4 within 2 %)
                for (int i = 0; i < n; i++)
                {
                    float t = q.t + i / sr; if (t < 0) continue;
                    if ((i & 15) == 0 || t < 0.002f) env = (1f - (float)Math.Exp(-t / q.att)) * (float)Math.Exp(-t / q.dec);
                    float v3 = s.RandPm() - i2, v1 = k1 * i1 + k2 * v3, v2 = i2 + k2 * i1 + k3 * v3; i1 = 2 * v1 - i1; i2 = 2 * v2 - i2; l += (v1 * kq - l) * al;
                    if (sq > 0) { float x = l * norm * sq; o[i] += As * env * (x > 3 ? 1 : x < -3 ? -1 : x * (27 + x * x) / (27 + 9 * x * x)); }
                    else o[i] += l * A * env;
                }
                q.s1 = i1; q.s2 = i2; q.l = l; q.t += dt;
                if (q.t > 7 * q.dec + 3 * q.att) ps[j] = ps[--np];
            }
        }
        float env;
    }

    /// <summary>A shock wave: Friedlander pulse p (1 - t/T) e^(-t/T), a jump to the peak and a longer, shallower suction. Events: <see cref="Fire"/>.</summary>
    public sealed class Blast : Voice
    {
        struct B { public float t, pa, T; }
        readonly B[] bs = new B[8]; int nb; readonly List<Ev> waiting = new List<Ev>(16);
        public Blast(int part, float[] cfg) : base(Kind.Blast, part, cfg, 1) { }
        public override int WattsAt => -1;
        internal override bool Ringing => nb > 0 || waiting.Count > 0 || !events.IsEmpty;
        /// <summary><paramref name="pascal"/> peak at 1 m, positive phase <paramref name="seconds"/>.</summary>
        public void Fire(float pascal, float seconds, float delay = 0) { if (pascal > 0) Post(new Ev { a = pascal, b = seconds, delay = delay }); }
        internal override void Render(float[] o, int n, float sr, float vol, Synth s)
        {
            float dt = n / sr;
            while (events.TryDequeue(out var e)) if (waiting.Count < 32) waiting.Add(e);
            for (int i = waiting.Count - 1; i >= 0; i--)
            {
                var e = waiting[i];
                if (e.delay >= dt) { e.delay -= dt; waiting[i] = e; continue; }
                waiting.RemoveAt(i); if (nb < bs.Length) bs[nb++] = new B { t = -e.delay, pa = e.a, T = Math.Max(e.b, 1e-4f) };
            }
            for (int j = nb - 1; j >= 0; j--)
            {
                ref B b = ref bs[j]; float ip = 1f / (b.T / Synth.PitchScaleOr1);
                for (int i = 0; i < n; i++) { float t = (b.t + i / sr) * ip; if (t >= 0 && t < 12) o[i] += b.pa * vol * (1 - t) * (float)Math.Exp(-t); }
                b.t += dt; if (b.t * ip > 12) bs[j] = bs[--nb];
            }
        }
    }
}
