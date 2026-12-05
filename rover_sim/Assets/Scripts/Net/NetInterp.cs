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
        public double RenderTime => LocalNow + offset - Delay;
        /// <summary>The host time it is now, best guess.</summary>
        public double HostNow => LocalNow + offset;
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

        public void Clear() { foreach (var s in snaps) pool.Push(s); snaps.Clear(); LastState = -2; }

        /// <summary>Poses at host time <paramref name="t"/> into <paramref name="pos"/>/<paramref name="rot"/> (length = snapshot size).</summary>
        public bool Sample(double t, Vector3[] pos, Quaternion[] rot)
        {
            if (snaps.Count == 0) { LastState = -2; return false; }
            Snap a, b; float u;
            if (t <= snaps[0].t) { a = b = snaps[0]; u = 0; LastState = -1; }
            else if (t >= snaps[snaps.Count - 1].t) { a = b = snaps[snaps.Count - 1]; u = 0; LastState = 1; }
            else
            {
                int i = 1;
                while (snaps[i].t < t) i++;
                a = snaps[i - 1]; b = snaps[i];
                u = (float)((t - a.t) / (b.t - a.t));
                LastState = 0;
            }
            int n = Mathf.Min(pos.Length, Mathf.Min(a.pos.Length, b.pos.Length));
            for (int k = 0; k < n; k++)
            {
                pos[k] = Vector3.LerpUnclamped(a.pos[k], b.pos[k], u);
                rot[k] = Quaternion.Slerp(a.rot[k], b.rot[k], u);
            }
            return true;
        }
    }
}
