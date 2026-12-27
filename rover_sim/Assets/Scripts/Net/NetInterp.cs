using System;
using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// The client's estimate of the host's clock. Each snapshot carries the host time it was taken; host time minus local
    /// receive time is the clock offset minus that packet's delay. The least delayed packet gives the best estimate, so the
    /// offset follows the largest sample at once and only creeps down (1 ms per s) to follow clock drift or a host restart.
    /// The display delay adapts: every frame that had to hold the newest snapshot (it was late) adds 10 ms, up to
    /// <see cref="MaxDelay"/>; after 5 s without a late frame it gives 1 ms per s back, down to <see cref="NetProtocol.InterpDelay"/>.
    /// Wired networks stay at the minimum; Wi-Fi and ZeroTier jitter settle a little higher.
    /// </summary>
    public sealed class NetClock
    {
        public const double MaxDelay = 0.35;
        double offset; bool valid; double lastLocal;
        double lastReport, calmSince;

        /// <summary>How far behind the host the client shows the world, s.</summary>
        public double Delay { get; private set; } = NetProtocol.InterpDelay;

        /// <summary>Once per frame, after sampling: was the newest snapshot too old for the render time?</summary>
        public void Report(bool late)
        {
            double now = LocalNow, dt = lastReport > 0 ? Math.Min(now - lastReport, 0.1) : 0;
            lastReport = now;
            if (late) { Delay = Math.Min(MaxDelay, Delay + 0.01); calmSince = now; }
            else if (now - calmSince > 5.0) Delay = Math.Max(NetProtocol.InterpDelay, Delay - dt * 0.001);
        }

        public bool Valid => valid;
        public static double LocalNow => Time.realtimeSinceStartupAsDouble;

        static double frameBase; static int baseFrame = -1, baseOff;
        /// <summary>When this frame began, on <see cref="LocalNow"/>'s clock. What moves with the frames (an astronaut, the picture) is where it is at this
        /// time, not at the time somewhere in the frame when a packet is written: stamped with that, a steady walk came out 7 % faster and slower by turns.</summary>
        public static double FrameNow
        {
            get
            {
                if (baseFrame != Time.frameCount)
                {
                    // the two clocks differ by a constant: the least seen, as reading this one takes place some way into the frame
                    double d = LocalNow - Time.unscaledTimeAsDouble;
                    baseOff = d - frameBase > 0.5 ? baseOff + 1 : 0;                     // much more for many frames: that clock stood still (a pause)
                    if (baseFrame < 0 || d < frameBase || baseOff > 20) { frameBase = d; baseOff = 0; }
                    baseFrame = Time.frameCount;
                }
                return Time.unscaledTimeAsDouble + frameBase;
            }
        }
        /// <summary>The time the physics is at (its last step, 0-5 ms before the frame): when the rover and loose things are where they are.</summary>
        public static double PhysicsNow => FrameNow - (Time.timeScale > 0.01f ? Math.Min(0.05, Math.Max(0, Time.timeAsDouble - Time.fixedTimeAsDouble) / Time.timeScale) : 0);

        public void Reset() { valid = false; Delay = NetProtocol.InterpDelay; }

        public void Sample(double hostTime)
        {
            double now = LocalNow, s = hostTime - now;
            if (!valid) { offset = s; valid = true; lastLocal = now; return; }
            offset -= (now - lastLocal) * 0.001;
            lastLocal = now;
            if (s > offset) offset = s;
            if (s < offset - 1.0) offset = s;      // the host's clock jumped back (it restarted): start over
        }

        /// <summary>The host time the client should be showing now.</summary>
        public double RenderTime => FrameNow + offset - Delay;
        /// <summary>The host time it is now, best guess.</summary>
        public double HostNow => LocalNow + offset;
    }

    /// <summary>
    /// The curve through the snapshots: a cubic that passes each one with the speed of its neighbours, so things don't change speed in steps 30 times a
    /// second as they do on straight pieces. The speeds are limited (Fritsch-Carlson) so that it never leaves the range between two snapshots:
    /// a thing that stops doesn't overshoot. Over a gap (a lost burst, a respawn) it is the straight piece it always was. --net-linear: straight everywhere.
    /// </summary>
    public static class PoseCurve
    {
        const double Gap = 0.2;             // s between two snapshots (30 Hz = 0.033): longer = no curve over it
        public static bool Linear = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-linear") >= 0;

        /// <summary>The weights of one piece t0..t1, with the snapshots before and after it (NaN: none).</summary>
        public readonly struct Piece
        {
            public readonly bool Curved, HasPrev, HasNext;
            readonly float u, h00, h10, h01, h11, prev, next;     // prev, next: that piece's length over this one's

            public Piece(double tPrev, double t0, double t1, double tNext, double t)
            {
                double h = t1 - t0;
                u = h > 0 ? (float)((t - t0) / h) : 0;
                Curved = !Linear && h > 0 && h < Gap;
                HasPrev = t0 - tPrev > 1e-6 && t0 - tPrev < Gap; HasNext = tNext - t1 > 1e-6 && tNext - t1 < Gap;
                prev = HasPrev ? (float)((t0 - tPrev) / h) : 1; next = HasNext ? (float)((tNext - t1) / h) : 1;
                float u2 = u * u, u3 = u2 * u;
                h00 = 2 * u3 - 3 * u2 + 1; h10 = u3 - 2 * u2 + u; h01 = 3 * u2 - 2 * u3; h11 = u3 - u2;
            }

            static float Slope(float a, float b, float la, float lb)
            {
                if (a * b <= 0) return 0;
                float m = (a * lb + b * la) / (la + lb), max = 3 * Mathf.Min(Mathf.Abs(a), Mathf.Abs(b));
                return Mathf.Clamp(m, -max, max);
            }

            float At(float p, float a, float b, float n)
            {
                float d = b - a;
                float m0 = HasPrev ? Slope((a - p) / prev, d, prev, 1) : d, m1 = HasNext ? Slope(d, (n - b) / next, 1, next) : d;
                return h00 * a + h10 * m0 + h01 * b + h11 * m1;
            }

            public Vector3 Pos(in Vector3 p, in Vector3 a, in Vector3 b, in Vector3 n) =>
                Curved ? new Vector3(At(p.x, a.x, b.x, n.x), At(p.y, a.y, b.y, n.y), At(p.z, a.z, b.z, n.z)) : Vector3.LerpUnclamped(a, b, u);

            public Quaternion Rot(Quaternion p, in Quaternion a, Quaternion b, Quaternion n)
            {
                if (!Curved) return Quaternion.Slerp(a, b, u);
                float ab = Quaternion.Dot(a, b);
                if (Mathf.Abs(ab) < 0.92f) return Quaternion.Slerp(a, b, u);          // over 45 deg between two snapshots: the arc itself matters more
                if (ab < 0) b = Neg(b);
                if (Quaternion.Dot(p, a) < 0) p = Neg(p);
                if (Quaternion.Dot(b, n) < 0) n = Neg(n);
                return new Quaternion(At(p.x, a.x, b.x, n.x), At(p.y, a.y, b.y, n.y), At(p.z, a.z, b.z, n.z), At(p.w, a.w, b.w, n.w)).normalized;
            }
            static Quaternion Neg(in Quaternion q) => new Quaternion(-q.x, -q.y, -q.z, -q.w);
        }
    }

    /// <summary>Recent pose snapshots of one entity (a set of transforms), for interpolation at the client's render time.</summary>
    public sealed class SnapshotBuffer
    {
        public sealed class Snap { public double t; public Vector3[] pos; public Quaternion[] rot; }

        readonly List<Snap> snaps = new List<Snap>();
        readonly Stack<Snap> pool = new Stack<Snap>();
        public int Received { get; private set; }
        /// <summary>How the last <see cref="Sample"/> went: 0 interpolated, 1 held the newest (late), -1 before the oldest, -2 empty.</summary>
        public int LastState { get; private set; } = -2;
        public double Newest => snaps.Count > 0 ? snaps[snaps.Count - 1].t : double.NegativeInfinity;

        /// <summary>A fresh snapshot of <paramref name="n"/> poses to fill and then <see cref="Add"/>.</summary>
        public Snap Rent(int n)
        {
            var s = pool.Count > 0 ? pool.Pop() : new Snap();
            if (s.pos == null || s.pos.Length != n) { s.pos = new Vector3[n]; s.rot = new Quaternion[n]; }
            return s;
        }

        public void Add(Snap s)
        {
            Received++;
            // keep time order; drop duplicates and anything older than a second behind the newest
            int i = snaps.Count;
            while (i > 0 && snaps[i - 1].t > s.t) i--;
            if (i > 0 && snaps[i - 1].t == s.t) { pool.Push(s); return; }
            snaps.Insert(i, s);
            while (snaps.Count > 2 && snaps[0].t < s.t - 1.0) { pool.Push(snaps[0]); snaps.RemoveAt(0); }
        }

        /// <summary>The same snapshots for another list of transforms: entry i was entry <paramref name="from"/>[i].</summary>
        public void Remap(int[] from)
        {
            foreach (var s in snaps)
            {
                var p = new Vector3[from.Length]; var r = new Quaternion[from.Length];
                for (int i = 0; i < from.Length; i++) { p[i] = s.pos[from[i]]; r[i] = s.rot[from[i]]; }
                s.pos = p; s.rot = r;
            }
        }

        public void Clear() { foreach (var s in snaps) pool.Push(s); snaps.Clear(); LastState = -2; }

        /// <summary>Poses at host time <paramref name="t"/> into <paramref name="pos"/>/<paramref name="rot"/> (length = snapshot size).</summary>
        public bool Sample(double t, Vector3[] pos, Quaternion[] rot)
        {
            if (snaps.Count == 0) { LastState = -2; return false; }
            Snap a, b, p, q;
            if (t <= snaps[0].t) { a = b = p = q = snaps[0]; LastState = -1; }
            else if (t >= snaps[snaps.Count - 1].t) { a = b = p = q = snaps[snaps.Count - 1]; LastState = 1; }
            else
            {
                int i = 1;
                while (snaps[i].t < t) i++;
                a = snaps[i - 1]; b = snaps[i];
                p = i > 1 ? snaps[i - 2] : a; q = i + 1 < snaps.Count ? snaps[i + 1] : b;
                LastState = 0;
            }
            int n = Mathf.Min(pos.Length, Mathf.Min(a.pos.Length, b.pos.Length));
            if (p.pos.Length < n) p = a;                 // another layout
            if (q.pos.Length < n) q = b;
            var piece = new PoseCurve.Piece(p.t, a.t, b.t, q.t, t);
            for (int k = 0; k < n; k++)
            {
                pos[k] = piece.Pos(p.pos[k], a.pos[k], b.pos[k], q.pos[k]);
                rot[k] = piece.Rot(p.rot[k], a.rot[k], b.rot[k], q.rot[k]);
            }
            return true;
        }
    }
}
