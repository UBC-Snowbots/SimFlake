using System;
using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.Audio
{
    /// <summary>
    /// Where a source is, and how its sound reaches the two ears: the time it takes (a delay line per source, so moving sources and
    /// ears shift in pitch by themselves: Doppler), 1/r, each ear's own distance and the head in the way, the reflection off the
    /// ground (a second, later path: the comb filter that says "outside, near the ground"), the air soaking up highs with distance.
    /// </summary>
    public sealed class Emitter
    {
        public readonly Synth synth;
        /// <summary>World position, ground height under it (NaN = no reflection). Written by the main thread.</summary>
        public Vector3 pos; public float groundY = float.NaN;
        /// <summary>0 = open, 1 = behind something thick (dull, 12 dB down).</summary>
        public float occluded;
        /// <summary>Heard inside the head / helmet: no space at all (breath).</summary>
        public bool inside;
        /// <summary>Inside: how much of it each ear gets (wind roars more in the ear it blows into).</summary>
        public float insideL = 1, insideR = 1;
        float iL = -1, iR;
        public bool enabled = true;
        /// <summary>Recorder: its own sound at the listener's distance (Pa, mono), appended here.</summary>
        public List<float> capture;

        const int N = 1 << 15, Mask = N - 1;           // 0.68 s at 48 kHz: 230 m
        float[] line; int at;
        readonly float[] block = new float[Synth.Block];
        // each path to each ear: delay in samples and gain at the end of the last block
        readonly float[] del = new float[4], gain = new float[4];
        // where they are heading: positions come once a frame (17 ms) or physics step, blocks are 2.7 ms. Moving there within one block would
        // squeeze a frame's motion into 2.7 ms: a 1.4 m/s walk would flutter every tone by 2.5 % sixty times a second. So both glide.
        const float Follow = 0.045f;
        float air, hsL, hsR, hxL, hxR, gLpL, gLpR; bool placed; int silent;

        public Emitter(Synth s) { synth = s; }
        /// <summary>Forget the paths (teleport): no pitch sweep.</summary>
        public void Snap() => placed = false;

        internal void Render(float[] L, float[] R, float[] inL, float[] inR, float[] send, int stemAt, int n, float sr, Ear e, float roomGain, float[][] stems, bool cut = false)
        {
            if (!enabled) { placed = false; return; }
            float loud = synth.Loudness(out bool ringing);
            Vector3 p = pos, d = p - e.pos; float r = d.magnitude;
            if (float.IsNaN(r)) return;
            float near = inside ? 1 : 1f / Math.Max(r, 0.3f);
            if (!ringing && loud * Math.Max(near, roomGain) < 1.2e-5f) { if (++silent * Synth.Block > Math.Max(Math.Max(del[0], del[1]), Math.Max(del[2], del[3])) + 0.03f * sr) { placed = false; if (capture != null) for (int i = 0; i < n; i++) capture.Add(0); return; } }   // under hearing: let the line run dry, then rest
            else silent = 0;
            synth.Render(block, n, sr, stems, stemAt, near);
            if (capture != null) for (int i = 0; i < n; i++) capture.Add(block[i] * near);
            if (inside)
            {
                if (iL < 0) { iL = insideL; iR = insideR; }
                float kl = (insideL - iL) / n * 0.2f, kr = (insideR - iR) / n * 0.2f;
                for (int i = 0; i < n; i++) { iL += kl; iR += kr; inL[i] += block[i] * iL; inR[i] += block[i] * iR; }
                return;
            }

            if (line == null) line = new float[N];
            if (!placed) Array.Clear(line, 0, N);
            // the air: about 0.012 dB/m at 2 kHz, 0.1 at 8 kHz (dry desert air), as a one-pole low-pass; something in the way: another
            float dB8 = Math.Max(0.1f * r, 1e-3f), fc = 8000f / (float)Math.Sqrt(Math.Pow(10, dB8 / 10) - 1), occ = Math.Min(Math.Max(occluded, 0), 1);
            if (occ > 0) fc = Math.Min(fc, 12000f * (float)Math.Pow(0.05, occ));
            float al = fc > 0.45f * sr ? 1 : 1f - (float)Math.Exp(-2 * Math.PI * fc / sr), og = 1 - 0.6f * occ, lp = air;
            int w = at;
            w = Store(w, n, ref lp, al, og, send, roomGain);
            air = float.IsNaN(lp) ? 0 : lp;

            // four paths: straight and off the ground, to the left and right ear
            float c = 343f, half = Ear.Half;
            Vector3 eL = e.pos - e.right * half, eR = e.pos + e.right * half;
            float dc = d.x * e.right.x + d.y * e.right.y + d.z * e.right.z, rr = Math.Max(r, 0.3f), sinA = Math.Min(1, Math.Max(-1, dc / Math.Max(r, 0.05f)));
            float t0 = Path(p, eL), t1 = Path(p, eR), t2 = -1, t3 = -1;
            if (!float.IsNaN(groundY)) { var q = new Vector3(p.x, 2 * Math.Min(groundY, p.y) - p.y, p.z); t2 = Path(q, eL); t3 = Path(q, eR); }
            float g1 = 1f / rr, rg = t2 > 0 ? 0.5f * (t2 + t3) : 0;
            float kg = t2 > 0 ? e.hard * 0.9f + (1 - e.hard) * 0.45f : 0, g2 = t2 > 0 ? kg / Math.Max(rg, 0.3f) : 0;
            Tap(0, t0, g1); Tap(1, t1, g1); Tap(2, t2, g2); Tap(3, t3, g2);
            // spherical head (Brown and Duda): the far ear loses highs, the near one gains a little
            float beta = 2 * c / half, thL = (float)Math.Acos(-sinA), thR = (float)Math.Acos(sinA);
            float aL = 1.05f + 0.95f * (float)Math.Cos(thL * 1.2f), aR = 1.05f + 0.95f * (float)Math.Cos(thR * 1.2f), K = 2 * sr, n0 = 1f / (K + beta);
            float bl0 = (aL * K + beta) * n0, bl1 = (beta - aL * K) * n0, br0 = (aR * K + beta) * n0, br1 = (beta - aR * K) * n0, a1 = (beta - K) * n0;
            float gl = 1f - (float)Math.Exp(-2 * Math.PI * (e.hard > 0.5f ? 9000f : 2200f) / sr), inv = 1f / n;
            float d0 = del[0], d1 = del[1], d2_ = del[2], d3 = del[3], G0 = gain[0], G1 = gain[1], G2 = gain[2], G3 = gain[3];
            inv *= 1f - (float)Math.Exp(-n / (Follow * sr));
            float k0 = (To(t0) - d0) * inv, k1 = (To(t1) - d1) * inv, k2 = (To(t2) - d2_) * inv, k3 = (To(t3) - d3) * inv;
            float h0 = (g1 - G0) * inv, h1 = (g1 - G1) * inv, h2 = (g2 - G2) * inv, h3 = (g2 - G3) * inv;
            // each path into its own buffer, then the head
            Along(pathL, at - (double)d0, 1 - (double)k0, G0, h0, n, true); Along(pathR, at - (double)d1, 1 - (double)k1, G1, h1, n, true);
            if (g2 > 0 || G2 > 0)
            {
                Along(bounce, at - (double)d2_, 1 - (double)k2, G2, h2, n, false); gLpL = LowInto(pathL, bounce, gLpL, gl, n);
                Along(bounce, at - (double)d3, 1 - (double)k3, G3, h3, n, false); gLpR = LowInto(pathR, bounce, gLpR, gl, n);
            }
            hsL = Head(pathL, L, hsL, ref hxL, bl0, bl1, a1, n); hsR = Head(pathR, R, hsR, ref hxR, br0, br1, a1, n);
            if (float.IsNaN(hsL + hsR + gLpL + gLpR)) hsL = hsR = gLpL = gLpR = hxL = hxR = 0;
            del[0] = d0 + k0 * n; del[1] = d1 + k1 * n; del[2] = d2_ + k2 * n; del[3] = d3 + k3 * n; gain[0] = G0 + h0 * n; gain[1] = G1 + h1 * n; gain[2] = G2 + h2 * n; gain[3] = G3 + h3 * n;
            at = w; placed = true;

            float Path(Vector3 a, Vector3 b) { float x = a.x - b.x, y = a.y - b.y, z = a.z - b.z; return (float)Math.Sqrt(x * x + y * y + z * z); }
            // a new path, or one that jumped (teleport: over 3 m from where it glides; a camera cut: snapped by the mixer): start there, no sweep
            void Tap(int i, float m, float g) { float s = To(m); if (!placed || cut || Math.Abs(s - del[i]) > 3f / c * sr) { del[i] = s; if (!placed || cut) gain[i] = g; } }
            float To(float m) => Math.Min(Math.Max(m, 0) / c * sr + 2f, N - Synth.Block - 8);
        }

        readonly float[] pathL = new float[Synth.Block], pathR = new float[Synth.Block], bounce = new float[Synth.Block];

        // n samples out of the delay line from x0 + step on, moving step a sample (Doppler), level gliding: cubic (Hermite) or straight between samples
        unsafe void Along(float[] o, double x0, double step, double g, double dg, int n, bool cubic)
        {
            // where it is as an integer sample + a fraction in 32.32: no floor, no rounding calls per sample
            long at32 = (long)((x0 + step - 1 + 2 * N) * 4294967296.0), st = (long)(step * 4294967296.0); const double F = 1 / 2147483648.0;
            fixed (float* b = line, po = o)
                if (cubic)
                    for (int i = 0; i < n; i++)
                    {
                        int k = (int)(at32 >> 32); double f = (int)((at32 >> 1) & 0x7fffffff) * F, ym = b[(k - 1) & Mask], y0 = b[k & Mask], y1 = b[(k + 1) & Mask], y2 = b[(k + 2) & Mask]; at32 += st; g += dg;
                        double c1 = 0.5 * (y1 - ym), c3 = 0.5 * (y2 - ym) + 1.5 * (y0 - y1), c2 = y1 - y0 - c1 - c3;
                        po[i] = (float)((((c3 * f + c2) * f + c1) * f + y0) * g);
                    }
                else
                    for (int i = 0; i < n; i++) { int k = (int)(at32 >> 32); double y0 = b[k & Mask]; g += dg; po[i] = (float)((y0 + (b[(k + 1) & Mask] - y0) * ((int)((at32 >> 1) & 0x7fffffff) * F)) * g); at32 += st; }
        }

        unsafe int Store(int w, int n, ref float low, float al, float og, float[] send, float room)
        {
            double y = low, a = al, g = og, q = room;
            fixed (float* pb = block, pl = line, ps = send)
                for (int i = 0; i < n; i++) { y += (pb[i] - y) * a; double v = y * g; pl[w] = (float)v; w = (w + 1) & Mask; if (room > 0) ps[i] += (float)(v * q); }
            low = (float)y; return w;
        }

        static unsafe float LowInto(float[] o, float[] x, float y0, float k, int n) { double y = y0, a = k; fixed (float* po = o, px = x) for (int i = 0; i < n; i++) { y += (px[i] - y) * a; po[i] += (float)y; } return (float)y; }
        static unsafe float Head(float[] x, float[] o, float y0, ref float x1, float b0, float b1, float a1, int n)
        { double y = y0, xp = x1, c0 = b0, c1 = b1, c2 = a1; fixed (float* px = x, po = o) for (int i = 0; i < n; i++) { double v = px[i]; y = c0 * v + c1 * xp - c2 * y; xp = v; po[i] += (float)y; } x1 = (float)xp; return (float)y; }
    }

    /// <summary>The listener's head: where, which way is right, on what ground, in what helmet.</summary>
    public struct Ear
    {
        public const float Half = 0.0875f;              // m, half a head
        public Vector3 pos, right;
        /// <summary>How well the ground reflects: 1 rock, asphalt, floors .. 0 loose sand.</summary>
        public float hard;
        /// <summary>0 = bare ears, 1 = inside the fishbowl helmet: the outside is duller and boxy.</summary>
        public float helmet;
    }

    /// <summary>
    /// Every source, mixed for one pair of ears, plus the room they are in. The game's AudioListener (SimAudioOutput) and the
    /// recorder both call <see cref="Render"/>, so a recording is what the player hears. Pressure in Pa.
    /// </summary>
    public sealed class Mixer
    {
        readonly List<Emitter> list = new List<Emitter>(); readonly List<Emitter> work = new List<Emitter>();
        public Ear ear = new Ear { right = Vector3.right, hard = 0.5f };
        /// <summary>The room: reverberation time (s, 0 = outdoors) and absorbing area (m^2): how loud its reverb is.</summary>
        public float roomRt60, roomAbsorption = 200f, roomSize = 12f;
        float[] tl = new float[Synth.Block], tr = new float[Synth.Block], il = new float[Synth.Block], ir = new float[Synth.Block], send = new float[Synth.Block];
        readonly Reverb reverb = new Reverb(); readonly Helmet helm = new Helmet(); float helmGlide;
        /// <summary>CPU (ms) per second of sound, a running mean.</summary>
        public float CostMs { get; private set; }
        /// <summary>The world stands still (time scale 0) or is muted: fades out in 5 ms, then nothing advances, so what was ringing goes
        /// on ringing afterwards.</summary>
        public volatile bool paused;
        float live = 1, lastMove; Ear heard; bool hearing, cut;
        readonly System.Diagnostics.Stopwatch watch = new System.Diagnostics.Stopwatch();

        public void Add(Emitter e) { lock (list) if (!list.Contains(e)) list.Add(e); }
        public void Remove(Emitter e) { lock (list) list.Remove(e); }
        public int Count { get { lock (list) return list.Count; } }

        /// <summary>n samples for each ear, overwritten. <paramref name="stems"/>: one array (length &gt;= n) per part, mono, at the listener's distance.</summary>
        public void Render(float[] L, float[] R, int n, float sr, float[][] stems = null)
        {
            watch.Restart();
            lock (list) { work.Clear(); work.AddRange(list); }
            Array.Clear(L, 0, n); Array.Clear(R, 0, n);
            if (stems != null) foreach (var s in stems) Array.Clear(s, 0, n);
            float room = roomRt60 > 0.05f ? (float)Math.Sqrt(16 * Math.PI / Math.Max(roomAbsorption, 5f)) : 0;
            for (int o = 0; o < n; o += Synth.Block)
            {
                int m = Math.Min(Synth.Block, n - o); Ear e = ear; bool hold = paused;
                // a camera cut (V, Tab, a camera view): every path to the ears jumps at once, a click. Two blocks out, over, two blocks in.
                // (A camera flying fast also moves over a metre a frame: only a move much longer than the last one is a cut.)
                float move = hearing ? (e.pos - heard.pos).magnitude : 0;
                if (hearing && (move > Math.Max(1f, 4f * lastMove) || Vector3.Dot(e.right, heard.right) < 0.6f))
                { if (live > 0.01f) { hold = true; e = heard; move = 0; } else cut = true; }
                if (hold && live <= 0) continue;
                if (move > 0) lastMove = move; heard = e; hearing = true;
                float v0 = live, v1 = live = hold ? Math.Max(0, live - 0.5f) : Math.Min(1, live + 0.5f);
                Array.Clear(tl, 0, m); Array.Clear(tr, 0, m); Array.Clear(il, 0, m); Array.Clear(ir, 0, m); Array.Clear(send, 0, m);
                foreach (var em in work) em.Render(tl, tr, il, ir, send, o, m, sr, e, room, stems, cut);
                cut = false;
                if (room > 0 || reverb.Ringing) reverb.Render(send, tl, tr, m, sr, roomRt60, roomSize);
                helmGlide += (e.helmet - helmGlide) * 0.03f;
                if (helmGlide > 0.005f) helm.Render(tl, tr, m, sr, helmGlide);
                for (int i = 0; i < m; i++) { float v = v0 + (v1 - v0) * i / m; L[o + i] = (tl[i] + il[i]) * v; R[o + i] = (tr[i] + ir[i]) * v; }
            }
            watch.Stop();
            CostMs += ((float)(watch.Elapsed.TotalMilliseconds * sr / n) - CostMs) * 0.05f;
        }
    }

    /// <summary>A diffuse room tail: eight delay lines feeding each other (Hadamard), losing 60 dB in rt60 (highs in half the time).</summary>
    public sealed class Reverb
    {
        static readonly float[] Len = { 1f, 1.17f, 1.31f, 1.47f, 1.61f, 1.79f, 1.93f, 2.11f };
        readonly float[][] d = new float[8][]; readonly int[] at = new int[8], len = new int[8]; readonly float[] lp = new float[8]; float level, sizeSet = -1;
        public bool Ringing => level > 1e-6f;
        public void Render(float[] x, float[] L, float[] R, int n, float sr, float rt, float size)
        {
            if (Math.Abs(size - sizeSet) > 0.5f)
            {
                sizeSet = size;
                for (int k = 0; k < 8; k++) { len[k] = Math.Max(64, (int)(Len[k] * Math.Max(size, 2f) / 343f * sr)); d[k] = new float[len[k]]; at[k] = 0; lp[k] = 0; }
            }
            rt = Math.Max(rt, 0.05f); float al = 1f - (float)Math.Exp(-2 * Math.PI * 5000f / sr), peak = 0; float e2 = 0;
            var g = stackG; for (int k = 0; k < 8; k++) { g[k] = (float)Math.Pow(10, -3.0 * len[k] / sr / rt); e2 += g[k] * g[k] / 8; }
            float inG = (float)Math.Sqrt(Math.Max(1 - e2, 0.01f)) * 0.3536f, outG = 0.7071f; var v = tmp;
            for (int i = 0; i < n; i++)
            {
                for (int k = 0; k < 8; k++) { lp[k] += (d[k][at[k]] - lp[k]) * al; v[k] = lp[k] * g[k]; }
                L[i] += (v[0] - v[2] + v[4] - v[6]) * outG; R[i] += (v[1] - v[3] + v[5] - v[7]) * outG;
                for (int s = 1; s < 8; s <<= 1) for (int a = 0; a < 8; a += 2 * s) for (int b = a; b < a + s; b++) { float p = v[b], q = v[b + s]; v[b] = p + q; v[b + s] = p - q; }
                for (int k = 0; k < 8; k++) { float y = v[k] * 0.353553f + ((k & 1) == 0 ? x[i] : -x[i]) * inG; d[k][at[k]] = y; if (++at[k] >= len[k]) at[k] = 0; if (y > peak) peak = y; }
            }
            if (float.IsNaN(peak)) { sizeSet = -1; peak = 0; }
            level = Math.Max(peak, level * 0.98f);
        }
        readonly float[] stackG = new float[8], tmp = new float[8];
    }

    /// <summary>Inside an acrylic fishbowl: highs lose ~10 dB coming through it, the ~0.35 m cavity booms softly around 500 Hz.</summary>
    public sealed class Helmet
    {
        float l1, r1, a1, a2, b1, b2;
        public void Render(float[] L, float[] R, int n, float sr, float k)
        {
            float al = 1f - (float)Math.Exp(-2 * Math.PI * 1800f / sr), f = (float)Math.Tan(Math.PI * 520f / sr), q = 1f / 1.6f, c1 = 1f / (1f + f * (f + q)), c2 = f * c1, c3 = f * c2;
            for (int i = 0; i < n; i++)
            {
                float x = L[i], y = R[i]; l1 += (x - l1) * al; r1 += (y - r1) * al;
                float v3 = x - a2, v1 = c1 * a1 + c2 * v3, v2 = a2 + c2 * a1 + c3 * v3; a1 = 2 * v1 - a1; a2 = 2 * v2 - a2;
                float w3 = y - b2, w1 = c1 * b1 + c2 * w3, w2 = b2 + c2 * b1 + c3 * w3; b1 = 2 * w1 - b1; b2 = 2 * w2 - b2;
                L[i] = x + k * (0.68f * (l1 - x) + 0.35f * v1 * q); R[i] = y + k * (0.68f * (r1 - y) + 0.35f * w1 * q);
            }
            if (float.IsNaN(l1 + r1 + a1 + a2 + b1 + b2)) l1 = r1 = a1 = a2 = b1 = b2 = 0;
        }
    }
}
