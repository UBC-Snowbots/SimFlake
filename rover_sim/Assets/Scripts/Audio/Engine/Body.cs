using System;
using System.Collections.Generic;

namespace SimFlake.Audio
{
    /// <summary>
    /// A thing that rings: any number of decaying modes (Hz, s, relative strength). Struck by hits, by a regular train of them (tread
    /// lugs, commutator bars, motor steps) or shaken by other voices (<see cref="Voice.into"/>).
    ///   - A hit has a contact time tc (Hertz: soft or slow = long): modes above ~1/tc hardly start. The same thing sounds dull tapped
    ///     softly and bright struck hard, without any filter knob.
    ///   - It lands somewhere (<c>spot</c> 0..1, random by default): modes with a node near it stay weaker, so no two hits are the same.
    ///   - A share <c>click</c> of its energy is the thump of the contact itself: one smooth cycle as long as the contact.
    ///   - Each member of a train (one lug, one commutator bar) has its own strength and place, the same every turn.
    ///   - Nothing pushes air below its lowest mode: a decaying sine that starts at 0 leans to one side, and a train of them added up to a rumble (60 % of a
    ///     stepper's sound under 200 Hz). A second-order high-pass at 0.7 x the lowest mode takes it out, as a small source's radiation does.
    /// cfg: click share, members per turn, how much they differ (0..1), then f, tau, gain per mode.
    /// Targets: train Hz, train watts, train tc (s), scale (x every mode's Hz), damp (x every decay: a hand on it).
    /// </summary>
    public sealed class Body : Voice
    {
        public const int TrainHz = 0, Watts = 1, TrainTc = 2, Scale = 3, Damp = 4;
        const int MaxHits = 64;
        readonly int m; readonly float[] f, tau, g, y1, y2, w;
        readonly float[] input = new float[Synth.Block]; bool fed; float feedNorm;
        readonly List<Ev> waiting = new List<Ev>(64);
        struct Knock { public float amp, t, tc; }                // the contact's own thump, may span blocks
        readonly Knock[] knocks = new Knock[24]; int nKnocks;
        readonly int[] hitAt = new int[MaxHits]; readonly float[][] hitAmp = new float[MaxHits][]; int nHits;
        readonly float[] pattern, offset; double trainT; int member;
        readonly float[] drive = new float[Synth.Block]; float energy; readonly float lowest = float.MaxValue; float h1, h2;

        internal static float[] Cfg(float click, int perRev, float differ, float[] modes)
        {
            var c = new float[3 + modes.Length]; c[0] = click; c[1] = perRev; c[2] = differ; modes.CopyTo(c, 3); return c;
        }

        public Body(int part, float[] cfg) : base(Kind.Body, part, cfg, 5)
        {
            m = (cfg.Length - 3) / 3;
            f = new float[m]; tau = new float[m]; g = new float[m]; y1 = new float[m]; y2 = new float[m]; w = new float[m];
            for (int i = 0; i < m; i++) { f[i] = cfg[3 + 3 * i]; tau[i] = cfg[4 + 3 * i]; g[i] = cfg[5 + 3 * i]; if (f[i] < lowest) lowest = f[i]; }
            for (int i = 0; i < MaxHits; i++) hitAmp[i] = new float[m];
            p[TrainTc] = 0.0005f; p[Scale] = 1; p[Damp] = 1;
            int per = Math.Max(1, Math.Min((int)cfg[1], 256)); pattern = new float[per]; offset = new float[per];
        }

        public int Modes => m;
        public float ModeHz(int i) => f[i];
        public override int WattsAt => Watts;
        internal override bool Ringing => energy > 1e-7f || nKnocks > 0 || waiting.Count > 0 || !events.IsEmpty;

        /// <summary>A hit that radiates <paramref name="joules"/> of sound in all, contact time <paramref name="tc"/> (s).</summary>
        public void Hit(float joules, float tc, float delay = 0, float spot = -1) { if (joules > 0) Post(new Ev { a = joules, b = tc, c = spot, delay = delay }); }
        /// <summary>A hit that would radiate <paramref name="joules"/> if it were infinitely sharp: a long contact doesn't reach the
        /// upper modes, so it is duller AND quieter.</summary>
        public void Strike(float joules, float tc, float delay = 0, float spot = -1) { if (joules > 0) Post(new Ev { a = joules, b = tc, c = spot, d = 1, delay = delay }); }
        /// <summary>Regular hits, <paramref name="hz"/> a second, carrying <paramref name="watts"/>.</summary>
        public void Train(float hz, float watts, float tc) { p[TrainHz] = hz; p[Watts] = hz > 0.5f ? watts : 0; p[TrainTc] = tc; }

        /// <summary>|spectrum| at f of a half-sine push of length tc and area 1.</summary>
        public static float Push(float f, float tc)
        {
            double x = 2 * f * tc, d = 1 - x * x;
            // the exact nulls above 1.5 / tc aren't in real (not quite half-sine) contacts: follow their envelope there
            if (x > 1) return (float)(1 / (1 + 1.27 * (x * x - 1) + 0.27));
            return Math.Abs(d) < 1e-3 ? 0.785f : (float)(Math.Cos(Math.PI * f * tc) / d);
        }

        internal void Feed(float[] x, int n, float gain) { for (int i = 0; i < n; i++) input[i] += x[i] * gain; fed = true; }

        void Place(float joules, float tc, float spot, bool strike, int at, float vol, float scale, float damp, float sr, Synth s)
        {
            if (spot < 0) spot = s.Rand01();
            float share = Math.Min(Math.Max(cfg[0], 0), 1);
            double full = 0, got = 0;
            for (int i = 0; i < m; i++)
            {
                double u = spot * (i + 1) * 0.618 + 0.37 * i; u -= Math.Floor(u);
                w[i] = g[i] * (0.35f + 0.65f * (float)Math.Sin(Math.PI * u));
                full += w[i] * w[i] * tau[i];
                w[i] *= Push(f[i] * scale, tc);
                got += w[i] * w[i] * tau[i];
            }
            float j = strike && full > 0 ? joules * (float)(got / full) : joules;
            if (nHits < MaxHits && got > 0)
            {
                // a mode p0 e^(-t/tau) sin radiates (4 pi / rho c) p0^2 tau / 4
                float amp = (float)Math.Sqrt(j * (1 - share) * RhoC / (Math.PI * got * damp)) * vol;
                hitAt[nHits] = at; var h = hitAmp[nHits++];
                for (int i = 0; i < m; i++) h[i] = amp * w[i];
            }
            if (share > 0 && nKnocks < knocks.Length)
            {
                float T = Math.Max(2f * tc, 3f / sr);            // one smooth cycle: push and release
                knocks[nKnocks++] = new Knock { amp = (float)Math.Sqrt(j * share * RhoC / (2 * Math.PI * T)) * vol, t = -at / sr, tc = T };
            }
        }

        internal override void Render(float[] o, int n, float sr, float vol, Synth s)
        {
            if (!started)
            {
                float sq = 0; for (int i = 0; i < pattern.Length; i++) { pattern[i] = Math.Max(0.1f, 1 + cfg[2] * s.Gauss() * 0.6f); offset[i] = cfg[2] * s.RandPm() * 0.12f; sq += pattern[i] * pattern[i]; }
                sq = (float)Math.Sqrt(sq / pattern.Length); for (int i = 0; i < pattern.Length; i++) pattern[i] /= sq;      // a turn carries the power asked for
            }
            Glide(n, sr);
            float ps = Synth.PitchScale, scale = Math.Max(c[Scale], 0.01f) * ps, damp = Math.Max(c[Damp], 0.01f), dt = n / sr;
            nHits = 0;
            while (events.TryDequeue(out var e)) if (waiting.Count < 512) waiting.Add(e);
            for (int i = waiting.Count - 1; i >= 0; i--)
            {
                var e = waiting[i];
                if (e.delay < dt) { Place(e.a, Math.Max(e.b, 1e-5f), e.c, e.d > 0, Math.Min((int)(e.delay * sr), n - 1), vol, scale, damp, sr, s); waiting[i] = waiting[waiting.Count - 1]; waiting.RemoveAt(waiting.Count - 1); }
                else { e.delay -= dt; waiting[i] = e; }
            }
            float hz = c[TrainHz] * ps, wt = 0.5f * (c[Watts] + c0[Watts]);
            if (hz > 0.5f && wt > 0)
            {
                double adv = hz * dt; int guard = 0;
                while (trainT < adv && guard++ < 40)
                {
                    int k = member; member = member + 1 >= pattern.Length ? 0 : member + 1;
                    Place(wt / hz * pattern[k] * pattern[k], c[TrainTc], pattern.Length > 1 ? (k * 0.618f) % 1f : -1, false, Math.Min((int)(trainT / hz * sr), n - 1), vol, scale, damp, sr, s);
                    trainT += 1 + offset[member] - offset[k] + (pattern.Length > 1 ? 0 : cfg[2] * s.RandPm() * 0.3f);
                }
                trainT = Math.Max(0, trainT - adv);
            }
            bool feed = fed; fed = false;
            if (nHits == 0 && nKnocks == 0 && !feed && energy < 1e-7f) { energy = 0; return; }

            if (feed && feedNorm <= 0)
            {
                // shaken by noise, the modes together give back the noise's own RMS
                double e = 0; for (int i = 0; i < m; i++) e += g[i] * g[i] * tau[i] * sr / 4; feedNorm = e > 0 ? 1f / (float)Math.Sqrt(e) : 0;
            }
            float peak = 0;
            for (int i = 0; i < m; i++)
            {
                float fi = f[i] * scale; if (fi > 0.45f * sr || fi < 10) { y1[i] = y2[i] = 0; continue; }
                bool hit = false; for (int h = 0; h < nHits; h++) if (hitAmp[h][i] > 1e-8f) { hit = true; break; }
                float z1 = y1[i], z2 = y2[i];
                if (!hit && !feed && Math.Abs(z1) + Math.Abs(z2) < 1e-8f) { y1[i] = y2[i] = 0; continue; }
                double th = 2 * Math.PI * fi / sr, r = Math.Exp(-1.0 / (Math.Max(tau[i] * damp, 1e-4f) * sr));
                float a1 = (float)(2 * r * Math.Cos(th)), a2 = (float)(-r * r), b = (float)Math.Sin(th);
                if (feed || hit)
                {
                    float bf = feed ? b * g[i] * feedNorm : 0; var x = drive;
                    if (feed) for (int k = 0; k < n; k++) x[k] = bf * input[k]; else Array.Clear(x, 0, n);
                    if (hit) for (int h = 0; h < nHits; h++) x[hitAt[h]] += b * hitAmp[h][i];
                    for (int k = 0; k < n; k++) { float y = a1 * z1 + a2 * z2 + x[k]; z2 = z1; z1 = y; o[k] += y; }
                }
                else for (int k = 0; k < n; k++) { float y = a1 * z1 + a2 * z2; z2 = z1; z1 = y; o[k] += y; }
                if (float.IsNaN(z1)) z1 = z2 = 0;
                y1[i] = z1; y2[i] = z2; float q = Math.Abs(z1) + Math.Abs(z2); if (q > peak) peak = q;
            }
            energy = peak;
            if (peak > 0 || Math.Abs(h1) + Math.Abs(h2) > 1e-8f)
            {
                double t = Math.Tan(Math.PI * Math.Min(Math.Max(0.7f * lowest * scale, 5f), 0.4f * sr) / sr);
                float k1 = (float)(1 / (1 + t * (t + 1.41421))), k2 = (float)t * k1, k3 = (float)t * k2, i1 = h1, i2 = h2;
                for (int k = 0; k < n; k++) { float v3 = o[k] - i2, v1 = k1 * i1 + k2 * v3, v2 = i2 + k2 * i1 + k3 * v3; i1 = 2 * v1 - i1; i2 = 2 * v2 - i2; o[k] -= 1.41421f * v1 + v2; }
                if (float.IsNaN(i1 + i2)) i1 = i2 = 0; h1 = i1; h2 = i2;
            }
            if (feed) Array.Clear(input, 0, input.Length);
            for (int j = nKnocks - 1; j >= 0; j--)
            {
                var q = knocks[j]; float inv = 1f / q.tc;
                for (int k = 0; k < n; k++) { float t = q.t + k / sr; if (t >= 0 && t < q.tc) o[k] += q.amp * Synth.Sin(t * inv); }
                q.t += dt; knocks[j] = q;
                if (q.t >= q.tc) knocks[j] = knocks[--nKnocks];
            }
        }
    }
}
