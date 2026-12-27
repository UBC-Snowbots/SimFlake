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
        double shaft; float drift, driftTo;
        internal Body colour;

        internal static float[] Cfg(float irregular, float drift, float[] orderShare)
        {
            var c = new float[2 + orderShare.Length]; c[0] = irregular; c[1] = drift; orderShare.CopyTo(c, 2); return c;
        }

        public Orders(int part, float[] cfg) : base(Kind.Orders, part, cfg, 3)
        {
            n = (cfg.Length - 2) / 2;
            order = new float[n]; share = new float[n]; a = new float[n]; ph = new uint[n]; inc = new int[n]; st0 = new int[n]; dst0 = new int[n]; v0 = new float[n]; dv0 = new float[n];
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
            float amp = ToneAmp(w1) * vol, inv = 1f / len, irr = cfg[0], loud = 0; int wait = -1;
            for (int i = 0; i < n; i++)
            {
                float f = order[i] * hz, a0 = a[i];
                float g = (float)Math.Sqrt(share[i] * (tilt != 0 ? (float)Math.Pow(Math.Max(order[i], 0.1f), tilt) : 1f) / Math.Max(sum, 1e-9f));
                float a1 = amp * g * (1f + irr * (d1[i] * Synth.Sin(shaft + ph1[i]) + d2[i] * Synth.Sin(2 * shaft + ph2[i]) + d3[i] * Synth.Sin(3 * shaft + ph3[i])));
                if (colour != null && a1 > 0) a1 *= (float)Math.Sqrt(1 + wet - wet * colour.Response(f, sr));
                if (f < 16f || f > 0.45f * sr) a1 = 0;
                else if (f < 32f) a1 *= (f - 16f) / 16f;
                if (a1 > loud) loud = a1; else if (a1 < loud * 0.002f) a1 = 0;      // 54 dB under a louder partial: masked
                int step = (int)(uint)(Math.Max(f, 0) / sr * Synth.Turn);
                if (a0 <= 0 && a1 <= 0) { a[i] = 0; inc[i] = step; continue; }
                int st = inc[i] != 0 && a0 > 0 ? inc[i] : step, dst = (int)((step - (long)st) / len);
                st0[i] = st; dst0[i] = dst; v0[i] = a0; dv0[i] = (a1 - a0) * inv; a[i] = a1; inc[i] = step;
                if (wait < 0) wait = i; else { Two(wait, i, o, len); wait = -1; }
            }
            if (wait >= 0) Two(wait, wait, o, len);
        }

        readonly int[] st0, dst0; readonly float[] v0, dv0;
        // two partials at a time (or one, i == j): phase step and level glide over the block
        unsafe void Two(int i, int j, float[] o, int len)
        {
            uint q = ph[i], r = ph[j]; int s = st0[i], ds = dst0[i], t = st0[j], dt = dst0[j]; double v = v0[i], dv = dv0[i], w = v0[j], dw = dv0[j];
            fixed (float* po = o, tab = Synth.Sine)
                if (i == j) for (int k = 0; k < len; k++) { s += ds; v += dv; q += (uint)s; po[k] += (float)(tab[q >> Synth.TableShift] * v); }
                else for (int k = 0; k < len; k++) { s += ds; v += dv; q += (uint)s; t += dt; w += dw; r += (uint)t; po[k] += (float)(tab[q >> Synth.TableShift] * v + tab[r >> Synth.TableShift] * w); }
            ph[i] = q; if (i != j) ph[j] = r;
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
        float s1, s2, l1, l2, normF = -1, normQ, normL, norm = 1; internal float match = 1; float m, mFrom, mTo, mT = 1, a;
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
                // RMS of uniform white noise (variance 1/3) through the filters: their own response, summed over the spectrum in 1/8 octaves.
                // Heard through a body (Synth.Through, matched): also how much louder the body makes noise of just this colour.
                double e = 0, eb = 0, d = 1 - al; var body = into >= 0 && wet > 1 && into < s.voices.Count ? s.voices[into] as Body : null;
                double lo = Math.Max(f / 30, 8), up = Math.Pow(2, 1 / (8.0 * Math.Max(1, q))), dw = (up - 1) / Math.Sqrt(up) * 2 / sr;
                for (double x = lo; x < 0.499 * sr; x *= up)
                {
                    double t = Math.Tan(Math.PI * x / sr) / g, y = t * kq, bp = y * y / ((1 - t * t) * (1 - t * t) + y * y), h = 1;
                    if (fl > 0) { h = al * al / (1 + d * d - 2 * d * Math.Cos(2 * Math.PI * x / sr)); h *= h; }
                    double pw = bp * h * x * dw; e += pw; if (body != null) eb += pw * body.Gain((float)x, sr);
                }
                match = body != null && eb > 0 ? (float)Math.Sqrt(e / eb) : 1;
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
            float i1, i2, p1, p2;
            unsafe
            {
                double z1 = s1, z2 = s2, u1 = l1, u2 = l2, vv = v, dv = da, A1 = k1, A2 = k2, A3 = k3, kk = kq, aa = al; uint r = s.rng;
                fixed (float* po = o)
                    for (int i = 0; i < len; i++)
                    {
                        r ^= r << 13; r ^= r >> 17; r ^= r << 5;
                        double v3 = (int)r * (1.0 / 2147483648.0) - z2, v1 = A1 * z1 + A2 * v3, v2 = z2 + A2 * z1 + A3 * v3;
                        z1 = 2 * v1 - z1; z2 = 2 * v2 - z2; u1 += (v1 * kk - u1) * aa; u2 += (u1 - u2) * aa;
                        vv += dv; po[i] += (float)(u2 * vv);
                    }
                s.rng = r; i1 = (float)z1; i2 = (float)z2; p1 = (float)u1; p2 = (float)u2;
            }
            a = a1;
            if (float.IsNaN(i1 + i2 + p1 + p2)) i1 = i2 = p1 = p2 = 0;
            s1 = i1; s2 = i2; l1 = p1; l2 = p2;
        }
    }
}
