using System.Collections.Generic;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace SimFlake.Net
{
    /// <summary>The last poses of one thing with their host times, sampled at the client's render time (<see cref="PoseCurve"/> between them, the newest
    /// when the render time is past it). For things that move now and then (props, stones, debris). It holds as many as the longest display delay
    /// needs (0.35 s at 30 Hz): with only the last two, both were newer than the 0.1 s old render time and the thing jumped from snapshot to snapshot.</summary>
    public sealed class NetPoseTrack
    {
        const int N = 12; const double Tick = 1.0 / NetProtocol.SnapshotHz;
        struct Pose { public double t; public Vector3 p; public Quaternion r; }
        Pose[] ring;                    // made with the first pose: most things never move
        int last = -1, count;
        /// <summary>Time.unscaledTime of the last sample.</summary>
        public float Received { get; private set; }

        ref Pose Back(int i) => ref ring[(last - i + N) % N];
        void Push(double t, in Vector3 p, in Quaternion r)
        {
            last = (last + 1) % N; count = Mathf.Min(count + 1, N);
            ring[last] = new Pose { t = t, p = p, r = r };
        }

        public void Add(double t, Vector3 p, Quaternion r)
        {
            Received = Time.unscaledTime;
            ring ??= new Pose[N];
            if (count > 0)
            {
                ref var b = ref Back(0);
                if (t <= b.t) return;                                                   // an older one arriving late
                // nothing is sent while it lies still: it lay there until just now, it didn't creep here all that time
                if (t - b.t > 0.5) Push(t - Tick, b.p, b.r);
            }
            Push(t, p, r);
        }

        public bool Sample(double rt, out Vector3 p, out Quaternion r)
        {
            p = Vector3.zero; r = Quaternion.identity;
            if (count == 0) return false;
            int i = 0;                                                                  // Back(i): the first one not after rt
            while (i < count && Back(i).t > rt) i++;
            if (i == 0 || i == count) { ref var e = ref Back(i == 0 ? 0 : count - 1); p = e.p; r = e.r; return true; }
            ref var a = ref Back(i); ref var b = ref Back(i - 1);
            ref var o = ref Back(i + 1 < count ? i + 1 : i); ref var n = ref Back(i > 1 ? i - 2 : i - 1);
            var piece = new PoseCurve.Piece(o.t, a.t, b.t, n.t, rt);
            p = piece.Pos(o.p, a.p, b.p, n.p); r = piece.Rot(o.r, a.r, b.r, n.r);
            return true;
        }
    }

    /// <summary>
    /// Host: the world's loose physical things that aren't the rover, an astronaut or a stone: prop parts (keys, buttons,
    /// switches, knobs, the valve, the lock key), the hammer, anything else with a Rigidbody in the scene. Each is known by
    /// the hash of its scene path (<see cref="NetPaths"/>). Only what moves is sent, and for half a second after it stops (a
    /// lost last packet would leave it a little off); a player who joins gets every one that isn't where the world made it.
    /// </summary>
    public sealed class NetBodiesHost
    {
        public sealed class B
        {
            public uint Id; public Transform T; public int Depth;
            public Vector3 P0, LastP; public Quaternion R0, LastR;
            public float ChangedAt = -10; public bool Active = true;
        }

        readonly List<B> list = new List<B>();
        readonly Dictionary<uint, B> byId = new Dictionary<uint, B>();
        readonly HashSet<int> known = new HashSet<int>();
        public int Count => list.Count;

        public void Clear() { list.Clear(); byId.Clear(); known.Clear(); }

        /// <summary>Is this body one of the world's synced things (not the rover, an astronaut, a puppet or a stone)?</summary>
        public static bool Synced(Rigidbody rb, Transform rover)
        {
            if (rb == null || rb.gameObject.scene != SceneManager.GetActiveScene()) return false;
            var t = rb.transform;
            if (rover != null && t.IsChildOf(rover)) return false;
            // things made at run time (dropped items: NetItems shares those; spent shells: only here) have no path the clients know
            if (rb.TryGetComponent(out ItemPickup k) && k.Runtime) return false;
            if (rb.name == "Spent shell" || rb.name.StartsWith(SoilPush.ObjectName)) return false;
            return rb.GetComponentInParent<Actor>(true) == null && rb.GetComponentInParent<NetPuppetTag>(true) == null
                   && rb.GetComponentInParent<StoneField>(true) == null && rb.GetComponentInParent<ArticulationBody>(true) == null;
        }

        /// <summary>Pick up bodies made since the last scan (props make theirs in Start). Returns how many are new.</summary>
        public int Scan(Transform rover)
        {
            int added = 0;
            foreach (var rb in Object.FindObjectsOfType<Rigidbody>(true))
            {
                if (!known.Add(rb.GetInstanceID()) || !Synced(rb, rover)) continue;
                var t = rb.transform;
                uint id = NetPaths.Hash(NetPaths.Of(t));
                if (byId.ContainsKey(id)) continue;          // two things with one path: neither machine could tell them apart
                t.GetPositionAndRotation(out var p, out var r);
                var b = new B { Id = id, T = t, P0 = p, R0 = r, LastP = p, LastR = r, Active = t.gameObject.activeInHierarchy };
                for (var x = t; x != null; x = x.parent) b.Depth++;
                byId[id] = b; list.Add(b); added++;
            }
            if (added > 0) list.Sort((a, c) => a.Depth.CompareTo(c.Depth));      // parents before children
            return added;
        }

        /// <summary>The bodies to send now: moved since the last call, or within half a second of it. Also the ones whose
        /// active state flipped (a carried hammer in the backpack) into <paramref name="flipped"/>.</summary>
        public void Collect(List<B> into, List<B> flipped, float now)
        {
            into.Clear(); flipped.Clear();
            foreach (var b in list)
            {
                if (b.T == null) continue;
                bool active = b.T.gameObject.activeInHierarchy;
                if (active != b.Active) { b.Active = active; flipped.Add(b); }
                b.T.GetPositionAndRotation(out var p, out var r);
                if ((p - b.LastP).sqrMagnitude > 2e-4f * 2e-4f || Quaternion.Angle(r, b.LastR) > 0.05f) { b.ChangedAt = now; b.LastP = p; b.LastR = r; }
                if (now - b.ChangedAt < 0.5f) into.Add(b);
            }
        }

        /// <summary>Every body not where the world made it (or hidden): for a player who joins.</summary>
        public void Moved(List<B> into)
        {
            into.Clear();
            foreach (var b in list)
            {
                if (b.T == null) continue;
                b.T.GetPositionAndRotation(out var p, out var r);
                if ((p - b.P0).sqrMagnitude > 1e-6f || Quaternion.Angle(r, b.R0) > 0.05f || !b.Active) into.Add(b);
            }
        }

        public const int PerPacket = 44;     // 24 B each: fits LiteNetLib's ~1160 B unreliable packet

        public static void Write(NetWriter w, int worldSeq, double t, List<B> bodies, int start, int n)
        {
            w.Reset();
            w.U8(NetProtocol.BodySnap); w.U16(worldSeq); w.F64(t); w.U8((byte)n);
            for (int i = start; i < start + n; i++)
            {
                var b = bodies[i];
                b.T.GetPositionAndRotation(out var p, out var r);
                w.U32(b.Id); w.Vec3(p); w.Rot(r);
            }
        }
    }

    /// <summary>Client: the same bodies (same scene paths), posed from the host's snapshots, interpolated like the rover.</summary>
    public sealed class NetBodiesClient
    {
        sealed class B { public Transform T; public readonly NetPoseTrack Track = new NetPoseTrack(); public int Depth; }

        readonly Dictionary<uint, B> byId = new Dictionary<uint, B>();
        readonly HashSet<int> known = new HashSet<int>();
        readonly List<B> active = new List<B>();
        /// <summary>Things this client moves itself (the hammer it carries): the host's poses for them are ignored.</summary>
        public readonly HashSet<Transform> Mine = new HashSet<Transform>();
        float nextScan;
        public int Count => byId.Count;
        public int Unknown { get; private set; }

        public void Clear() { byId.Clear(); known.Clear(); active.Clear(); Mine.Clear(); Unknown = 0; }

        public int Scan(Transform rover)
        {
            int added = 0;
            foreach (var rb in Object.FindObjectsOfType<Rigidbody>(true))
            {
                if (!known.Add(rb.GetInstanceID()) || !NetBodiesHost.Synced(rb, rover)) continue;
                uint id = NetPaths.Hash(NetPaths.Of(rb.transform));
                if (byId.ContainsKey(id)) continue;
                rb.interpolation = RigidbodyInterpolation.None;      // nothing simulates here: the transform is what we write
                var b = new B { T = rb.transform };
                for (var x = b.T; x != null; x = x.parent) b.Depth++;
                byId[id] = b; added++;
            }
            return added;
        }

        public void Receive(uint id, double t, Vector3 p, Quaternion r, Transform rover)
        {
            if (!byId.TryGetValue(id, out var b))
            {
                // made after our last scan (props start late): look again, at most once a second
                if (Time.unscaledTime > nextScan) { nextScan = Time.unscaledTime + 1f; Scan(rover); }
                if (!byId.TryGetValue(id, out b)) { Unknown++; return; }
            }
            if (b.Track.Received <= 0) { active.Add(b); active.Sort((x, y) => x.Depth.CompareTo(y.Depth)); }
            b.Track.Add(t, p, r);
        }

        public void SetActive(uint id, bool on)
        {
            if (byId.TryGetValue(id, out var b) && b.T != null && !Mine.Contains(b.T)) b.T.gameObject.SetActive(on);
        }

        public void Apply(double rt)
        {
            for (int i = active.Count - 1; i >= 0; i--)
            {
                var b = active[i];
                if (b.T == null) { active.RemoveAt(i); continue; }
                if (Mine.Contains(b.T)) continue;
                if (b.Track.Sample(rt, out var p, out var r)) b.T.SetPositionAndRotation(p, r);
            }
        }
    }

    /// <summary>Host: loose stones the rover or a boot set moving (<see cref="StoneField"/> knows them by patch and index), sent
    /// like bodies: while they move and half a second after.</summary>
    public sealed class NetStonesHost
    {
        sealed class S { public long Cell; public int Index; public Vector3 LastP; public Quaternion LastR; public float ChangedAt; }
        readonly Dictionary<(long, int), S> tracked = new Dictionary<(long, int), S>();
        readonly List<(long cell, int index, Transform t)> moving = new List<(long, int, Transform)>();
        readonly List<(long, int)> drop = new List<(long, int)>();
        public readonly List<(long cell, int index, Vector3 p, Quaternion r)> Out = new List<(long, int, Vector3, Quaternion)>();

        public void Clear() => tracked.Clear();

        public void Collect(StoneField f, float now)
        {
            Out.Clear();
            if (f == null) return;
            f.NetMoving(moving);
            foreach (var (cell, index, t) in moving)
                if (!tracked.ContainsKey((cell, index))) tracked[(cell, index)] = new S { Cell = cell, Index = index, ChangedAt = now, LastP = new Vector3(1e9f, 0, 0) };
            drop.Clear();
            foreach (var kv in tracked)
            {
                var s = kv.Value;
                var t = f.NetStone(s.Cell, s.Index);
                if (t == null) { drop.Add(kv.Key); continue; }
                t.GetPositionAndRotation(out var p, out var r);
                if ((p - s.LastP).sqrMagnitude > 2e-4f * 2e-4f || Quaternion.Angle(r, s.LastR) > 0.1f) { s.ChangedAt = now; s.LastP = p; s.LastR = r; }
                if (now - s.ChangedAt < 0.5f) Out.Add((s.Cell, s.Index, p, r));
                else drop.Add(kv.Key);
            }
            foreach (var k in drop) tracked.Remove(k);
        }

        public const int PerPacket = 36;     // 30 B each

        public static void Write(NetWriter w, int worldSeq, double t, List<(long cell, int index, Vector3 p, Quaternion r)> stones, int start, int n)
        {
            w.Reset();
            w.U8(NetProtocol.StoneSnap); w.U16(worldSeq); w.F64(t); w.U8((byte)n);
            for (int i = start; i < start + n; i++)
            {
                var s = stones[i];
                w.I32((int)s.cell); w.I32((int)(s.cell >> 32)); w.U16(s.index); w.Vec3(s.p); w.Rot(s.r);
            }
        }
    }

    /// <summary>Client: stones posed from the host (interpolated while they move; a stone whose patch isn't built here yet is
    /// put there when it is).</summary>
    public sealed class NetStonesClient
    {
        readonly Dictionary<(long, int), NetPoseTrack> tracks = new Dictionary<(long, int), NetPoseTrack>();
        readonly List<(long, int)> done = new List<(long, int)>();
        readonly HashSet<(long, int)> heard = new HashSet<(long, int)>();
        public IEnumerable<(long, int)> Keys => heard;
        public void Clear() { tracks.Clear(); heard.Clear(); }

        public void Receive(long cell, int index, double t, Vector3 p, Quaternion r)
        {
            heard.Add((cell, index));
            if (!tracks.TryGetValue((cell, index), out var k)) tracks[(cell, index)] = k = new NetPoseTrack();
            k.Add(t, p, r);
        }

        public void Apply(StoneField f, double rt)
        {
            if (f == null) return;
            done.Clear();
            foreach (var kv in tracks)
            {
                if (!kv.Value.Sample(rt, out var p, out var r)) continue;
                f.NetPlace(kv.Key.Item1, kv.Key.Item2, p, r);
                if (Time.unscaledTime - kv.Value.Received > 2f) done.Add(kv.Key);      // at rest: its last pose is placed
            }
            foreach (var k in done) tracks.Remove(k);
        }
    }
}
