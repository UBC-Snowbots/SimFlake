using System;

namespace SimFlake.Audio
{
    /// <summary>
    /// Tones of one rotating shaft (motor poles, commutator, gear teeth, a chopper clock): sine partials at fixed multiples
    /// ("orders") of its frequency. All partials hang on the same shaft: its small speed wander moves them together, and its
    /// irregularities (eccentricity, uneven teeth) swell each partial once, twice, three times per turn, always the same way in
    /// the same machine. That is what makes a real gearbox "alive"; partials wandering each on their own sound like a synth.
    /// cfg: irregularity (0..1, depth of the once-per-turn swell), drift (relative slow speed wander), then order, share of the
    /// power, order, share, ... Targets: shaft Hz, watts, tilt (shares x order^tilt: brighter under load).
    /// </summary>
    public sealed class Orders : Voice
    {
        public const int Hz = 0, Watts = 1, Tilt = 2;
        readonly int n;
        readonly float[] order, share, a, ph1, ph2, ph3, d1, d2, d3;
        readonly uint[] ph; readonly int[] inc;
        double shaft; float drift, driftTo, vol0 = -1;

        internal static float[] Cfg(float irregular, float drift, float[] orderShare)
        {
            var c = new float[2 + orderShare.Length]; c[0] = irregular; c[1] = drift; orderShare.CopyTo(c, 2); return c;
        }

        public Orders(int part, float[] cfg) : base(Kind.Orders, part, cfg, 3)
        {
            n = (cfg.Length - 2) / 2;
            order = new float[n]; share = new float[n]; a = new float[n]; ph = new uint[n]; inc = new int[n];
            ph1 = new float[n]; ph2 = new float[n]; ph3 = new float[n]; d1 = new float[n]; d2 = new float[n]; d3 = new float[n];
            for (int i = 0; i < n; i++) { order[i] = cfg[2 + 2 * i]; share[i] = cfg[3 + 2 * i]; }
        }

        public override int WattsAt => Watts;
        internal override bool Ringing => false;
        public void Set(float hz, float watts, float tilt = 0) { p[Hz] = hz; p[Watts] = hz > 0 ? watts : 0; p[Tilt] = tilt; }

        internal override void Render(float[] o, int len, float sr, float vol, Synth s)
        {
            if (!started)
                for (int i = 0; i < n; i++)
                {
                    ph[i] = (uint)(s.Rand01() * 4.29e9); ph1[i] = s.Rand01(); ph2[i] = s.Rand01(); ph3[i] = s.Rand01();
                    d1[i] = 0.6f + 0.4f * s.Rand01(); d2[i] = 0.5f * s.Rand01(); d3[i] = 0.35f * s.Rand01();
                }
            Glide(len, sr);
            float w1 = c[Watts];
            if (c0[Watts] <= 0 && w1 <= 0) { for (int i = 0; i < n; i++) a[i] = 0; return; }
            // slow speed wander shared by every partial
            if (s.Rand01() < 0.06f) driftTo = s.RandPm();
            drift += (driftTo - drift) * 0.04f;
            float hz = c[Hz] * Synth.PitchScale * (1f + cfg[1] * drift);
            shaft += hz * len / sr; shaft -= Math.Floor(shaft);
            float sum = 0, tilt = c[Tilt];
            for (int i = 0; i < n; i++) sum += share[i] * (tilt != 0 ? (float)Math.Pow(Math.Max(order[i], 0.1f), tilt) : 1f);
            float amp = ToneAmp(w1) * vol, inv = 1f / len, irr = cfg[0], loud = 0;
            for (int i = 0; i < n; i++)
            {
                float f = order[i] * hz, a0 = a[i];
                float g = (float)Math.Sqrt(share[i] * (tilt != 0 ? (float)Math.Pow(Math.Max(order[i], 0.1f), tilt) : 1f) / Math.Max(sum, 1e-9f));
                float a1 = amp * g * (1f + irr * (d1[i] * Synth.Sin(shaft + ph1[i]) + d2[i] * Synth.Sin(2 * shaft + ph2[i]) + d3[i] * Synth.Sin(3 * shaft + ph3[i])));
                if (f < 16f || f > 0.45f * sr) a1 = 0;
                else if (f < 32f) a1 *= (f - 16f) / 16f;
                if (a1 > loud) loud = a1; else if (a1 < loud * 0.002f) a1 = 0;      // 54 dB under a louder partial: masked
                int step = (int)(uint)(Math.Max(f, 0) / sr * Synth.Turn);
                if (a0 <= 0 && a1 <= 0) { a[i] = 0; inc[i] = step; continue; }
                int st = inc[i] != 0 && a0 > 0 ? inc[i] : step, dst = (int)((step - (long)st) / len);
                uint q = ph[i]; float v = a0, dv = (a1 - a0) * inv; var tab = Synth.Sine;
                for (int k = 0; k < len; k++) { st += dst; v += dv; q += (uint)st; o[k] += tab[q >> Synth.TableShift] * v; }
                ph[i] = q; a[i] = a1; inc[i] = step;
            }
        }
    }

    /// <summary>
    /// Filtered noise: rubbing, hiss, wind, breath, a blur of too many grains to tell apart. White noise through a band-pass (Hz, Q)
    /// and a two-pole low-pass (Hz, 0 = none), whose RMS is exactly the watts asked for; swelling by <see cref="Am"/> (0..1) at about
    /// <see cref="AmHz"/> times a second at random. Targets: watts, Hz, Q, low-pass, am, amHz.
    /// </summary>
    public sealed class Noise : Voice
    {
        public const int Watts = 0, Hz = 1, Q = 2, Lowpass = 3, Am = 4, AmHz = 5;
        float s1, s2, l1, l2, normF = -1, normQ, normL, norm = 1, m, mFrom, mTo, mT = 1, a;
        public Noise(int part, float[] cfg) : base(Kind.Noise, part, cfg, 6) { p[Hz] = 1000; p[Q] = 0.7f; p[AmHz] = 5; }
        public override int WattsAt => Watts;
        internal override bool Ringing => false;
        public void Set(float hz, float watts, float q = -1, float lowpass = -1) { p[Hz] = hz; p[Watts] = watts; if (q >= 0) p[Q] = q; if (lowpass >= 0) p[Lowpass] = lowpass; }
        public Noise Swell(float depth, float hz) { p[Am] = depth; p[AmHz] = hz; return this; }

        internal override void Render(float[] o, int len, float sr, float vol, Synth s)
        {
            Glide(len, sr);
            if (c0[Watts] <= 0 && c[Watts] <= 0 && a <= 0) { a = 0; return; }
            float ps = Synth.PitchScale, nyq = 0.45f * sr;
            float f = Math.Min(Math.Max(c[Hz] * ps, 15f), nyq), q = Math.Max(c[Q], 0.3f), fl = c[Lowpass] > 0 ? Math.Min(c[Lowpass] * ps, nyq) : 0;
            float g = (float)Math.Tan(Math.PI * f / sr), kq = 1f / q, k1 = 1f / (1f + g * (g + kq)), k2 = g * k1, k3 = g * k2;
            float al = fl > 0 ? 1f - (float)Math.Exp(-2 * Math.PI * fl / sr) : 1f;
            if (Math.Abs(f - normF) > 0.02f * f || Math.Abs(q - normQ) > 0.02f * q || Math.Abs(fl - normL) > 0.02f * (fl + 1))
            {
                // RMS of uniform white noise (variance 1/3) through the filter, from its own impulse response
                double e = 0; float z1 = 0, z2 = 0, u1 = 0, u2 = 0; int N = (int)Math.Min(4096, Math.Max(256, sr / f * 4 * q + 64));
                for (int i = 0; i < N; i++)
                {
                    float v3 = (i == 0 ? 1 : 0) - z2, v1 = k1 * z1 + k2 * v3, v2 = z2 + k2 * z1 + k3 * v3;
                    z1 = 2 * v1 - z1; z2 = 2 * v2 - z2; u1 += (v1 * kq - u1) * al; u2 += (u1 - u2) * al; e += u2 * u2;
                }
                norm = 1f / (float)Math.Sqrt(Math.Max(e / 3.0, 1e-12)); normF = f; normQ = q; normL = fl;
            }
            // random swell: smooth steps between random levels
            if (c[Am] > 0)
            {
                mT += len / sr * Math.Max(c[AmHz], 0.05f) * ps;
                if (mT >= 1) { mT -= (float)Math.Floor(mT); mFrom = mTo; mTo = s.RandPm(); }
                float u = mT * mT * (3 - 2 * mT); m = mFrom + (mTo - mFrom) * u;
            }
            else m = 0;
            float a1 = NoiseRms(c[Watts]) * norm * vol * Math.Max(0, 1f + c[Am] * m), da = (a1 - a) / len, v = a;
            float i1 = s1, i2 = s2, p1 = l1, p2 = l2; uint r = s.rng;
            for (int i = 0; i < len; i++)
            {
                r ^= r << 13; r ^= r >> 17; r ^= r << 5;
                float v3 = (int)r * (1f / 2147483648f) - i2, v1 = k1 * i1 + k2 * v3, v2 = i2 + k2 * i1 + k3 * v3;
                i1 = 2 * v1 - i1; i2 = 2 * v2 - i2; p1 += (v1 * kq - p1) * al; p2 += (p1 - p2) * al;
                v += da; o[i] += p2 * v;
            }
            s.rng = r; a = a1;
            if (float.IsNaN(i1 + i2 + p1 + p2)) i1 = i2 = p1 = p2 = 0;
            s1 = i1; s2 = i2; l1 = p1; l2 = p2;
        }
    }
}
