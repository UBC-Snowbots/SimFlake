using System.Collections.Generic;
using System.Text;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>Shared helpers for finding the rover and naming its parts the same way on both ends.</summary>
    public static class NetRover
    {
        /// <summary>The scene's rover root (one rover per scene), or null.</summary>
        public static GameObject FindRoot()
        {
            foreach (var mc in Object.FindObjectsOfType<MotorController>(true))
                if (mc.gameObject.activeInHierarchy) return mc.transform.root.gameObject;
            return null;
        }

        public static int KindOf(GameObject root)
        {
            var cat = RoverCatalog.Load();
            return cat != null && root != null ? cat.IndexOf(root) : -1;
        }

        public static int ConfigOf(GameObject root)
        {
            var p = root != null ? root.GetComponent<RoverPayload>() : null;
            return p != null ? (int)p.configuration : 0;
        }

        /// <summary>A name as one path part: '%', '/' and '#' escaped (object names may hold them: "... /sim/hammer/*").</summary>
        public static string Part(string name) =>
            name.IndexOfAny(Special) < 0 ? name : name.Replace("%", "%25").Replace("/", "%2F").Replace("#", "%23");
        static readonly char[] Special = { '%', '/', '#' };

        /// <summary>Path of <paramref name="t"/> below <paramref name="root"/> by names; a repeated sibling name gets "#k"
        /// (its rank among siblings of that name), so the same hierarchy gives the same paths on every machine.</summary>
        public static string PathOf(Transform t, Transform root)
        {
            var parts = new List<string>();
            for (var c = t; c != null && c != root; c = c.parent)
            {
                int rank = 0;
                if (c.parent != null)
                    for (int i = 0; i < c.GetSiblingIndex(); i++)
                        if (c.parent.GetChild(i).name == c.name) rank++;
                parts.Add(rank > 0 ? Part(c.name) + "#" + rank : Part(c.name));
            }
            parts.Reverse();
            return string.Join("/", parts);
        }

        public static Transform Find(Transform root, string path)
        {
            if (string.IsNullOrEmpty(path)) return root;
            var t = root;
            foreach (var part in path.Split('/'))
            {
                string name = part; int rank = 0;
                int hash = part.LastIndexOf('#');
                if (hash > 0 && int.TryParse(part.Substring(hash + 1), out rank)) name = part.Substring(0, hash);
                Transform next = null;
                for (int i = 0, seen = 0; i < t.childCount; i++)
                {
                    var c = t.GetChild(i);
                    if (Part(c.name) != name) continue;
                    if (seen++ == rank) { next = c; break; }
                }
                if (next == null) return null;
                t = next;
            }
            return t;
        }
    }

    /// <summary>Host side: which of the rover's transforms are sent (every articulation link, the arm's too) and their poses.</summary>
    public sealed class NetRoverHost
    {
        public GameObject Root { get; private set; }
        public int LayoutId { get; private set; }
        public int Kind { get; private set; } = -1;
        public int Config { get; private set; }
        public int LinkCount => links.Length;

        Transform[] links = new Transform[0];
        string[] paths = new string[0];
        int signature;

        /// <summary>Look at the scene again. True if what is sent changed (another rover, the arm on or off, a part broken off).</summary>
        public bool Refresh()
        {
            var root = NetRover.FindRoot();
            var bodies = root != null ? root.GetComponentsInChildren<ArticulationBody>() : new ArticulationBody[0];
            int sig = root != null ? root.GetInstanceID() : 0;
            unchecked { foreach (var b in bodies) sig = sig * 31 + b.GetInstanceID(); }
            // the catalog knows a rover by its wheels: once they have broken off it can't tell, so keep what this rover was
            int kind = root != null && root == Root && Kind >= 0 ? Kind : NetRover.KindOf(root), config = NetRover.ConfigOf(root);
            if (sig == signature && root == Root && kind == Kind && config == Config) return false;
            // links of this rover that left it but still exist came off (ChassisBreakage, ArmBreakage): debris
            if (root != null && root == Root)
            {
                var now = new HashSet<Transform>();
                foreach (var b in bodies) now.Add(b.transform);
                for (int i = 0; i < links.Length; i++)
                {
                    var t = links[i];
                    if (t == null || now.Contains(t) || t.IsChildOf(root.transform) || debrisOf.ContainsKey(t)) continue;
                    var d = (nextDebris++ & 0xFFFF, paths[i], t);
                    debrisOf[t] = d.Item1; Debris.Add(d); DebrisAdded.Add(d);
                }
            }
            signature = sig; Root = root; Kind = kind; Config = config;
            links = new Transform[bodies.Length];
            paths = new string[bodies.Length];
            for (int i = 0; i < bodies.Length; i++) { links[i] = bodies[i].transform; paths[i] = NetRover.PathOf(links[i], root.transform); }
            LayoutId = (LayoutId + 1) & 0xFFFF;
            return true;
        }

        // ------------------------------------------------------------ debris

        /// <summary>Parts that came off and still exist: id, their path in the rover they came from, the part.</summary>
        public readonly List<(int id, string path, Transform t)> Debris = new List<(int, string, Transform)>();
        /// <summary>Found by the last <see cref="Refresh"/> / <see cref="RefreshDebris"/> (the caller sends and clears them).</summary>
        public readonly List<(int id, string path, Transform t)> DebrisAdded = new List<(int, string, Transform)>();
        public readonly List<int> DebrisGone = new List<int>();
        readonly Dictionary<Transform, int> debrisOf = new Dictionary<Transform, int>();
        int nextDebris = 1;

        /// <summary>Debris that is gone (destroyed, or back on the rover: FIX) into <see cref="DebrisGone"/>.</summary>
        public void RefreshDebris()
        {
            for (int i = Debris.Count - 1; i >= 0; i--)
            {
                var (id, _, t) = Debris[i];
                if (t != null && (Root == null || !t.IsChildOf(Root.transform))) continue;
                DebrisGone.Add(id); Debris.RemoveAt(i);
                if (t != null) debrisOf.Remove(t);
                else { var dead = new List<Transform>(); foreach (var kv in debrisOf) if (kv.Key == null) dead.Add(kv.Key); foreach (var k in dead) debrisOf.Remove(k); }
            }
        }

        public void ClearDebris() { Debris.Clear(); DebrisAdded.Clear(); DebrisGone.Clear(); debrisOf.Clear(); }

        public static void WriteDebris(NetWriter w, int worldSeq, int id, string path)
        {
            w.Reset();
            w.U8(NetProtocol.Debris); w.U16(worldSeq); w.U16(id); w.Str(path);
        }

        /// <summary>Poses of the debris (world), as many as fit one packet from <paramref name="start"/>; returns the next start.</summary>
        public int WriteDebrisSnap(NetWriter w, int worldSeq, double t, int start)
        {
            w.Reset();
            w.U8(NetProtocol.DebrisSnap); w.U16(worldSeq); w.F64(t);
            int n = Mathf.Min(Debris.Count - start, 48);
            w.U8((byte)n);
            for (int i = start; i < start + n; i++)
            {
                var (id, _, tr) = Debris[i];
                w.U16(id);
                if (tr != null) { tr.GetPositionAndRotation(out var p, out var r); w.Vec3(p); w.Rot(r); }
                else { w.Vec3(Vector3.zero); w.Rot(Quaternion.identity); }
            }
            return start + n;
        }

        public void WriteLayout(NetWriter w, int worldSeq)
        {
            w.Reset();
            w.U8(NetProtocol.RoverLayout);
            w.U16(worldSeq); w.U16(LayoutId); w.I16(Kind); w.U8((byte)Config);
            w.U16(paths.Length);
            foreach (var p in paths) w.Str(p);
        }

        /// <summary>False when there is nothing to send (no rover, or a link was destroyed: the next Refresh sends a new layout).</summary>
        public bool WriteSnap(NetWriter w, int worldSeq, double hostTime)
        {
            if (Root == null || links.Length == 0) return false;
            w.Reset();
            w.U8(NetProtocol.RoverSnap);
            w.U16(worldSeq); w.U16(LayoutId); w.F64(hostTime);
            w.U16(links.Length);
            foreach (var t in links)
            {
                if (t == null) return false;
                t.GetPositionAndRotation(out var p, out var r);
                w.Vec3(p); w.Rot(r);
            }
            return true;
        }
    }

    /// <summary>Client side: the local copy of the rover, frozen, posed from the host's snapshots.</summary>
    public sealed class NetRoverPuppet
    {
        public GameObject Root { get; private set; }
        public int LayoutId { get; private set; } = -1;
        public int Kind { get; private set; } = -1;
        public int Config { get; private set; }
        public int Missing { get; private set; }
        public readonly SnapshotBuffer Buffer = new SnapshotBuffer();

        string[] paths = new string[0];
        Transform[] links = new Transform[0];
        readonly List<Renderer> hidden = new List<Renderer>();
        Vector3[] pos = new Vector3[0];
        Quaternion[] rot = new Quaternion[0];

        public int LinkCount => paths.Length;

        // ------------------------------------------------------------ debris (parts that came off on the host)

        sealed class Piece { public string Path; public Transform T, Parent; public Vector3 LocalP; public Quaternion LocalR; public readonly NetPoseTrack Track = new NetPoseTrack(); }
        readonly Dictionary<int, Piece> debris = new Dictionary<int, Piece>();
        public int DebrisCount => debris.Count;

        /// <summary>The host's part at <paramref name="path"/> came off: ours leaves the rover too and follows the host's poses.</summary>
        public void AddDebris(int id, string path)
        {
            if (Root == null || debris.ContainsKey(id)) return;
            var t = NetRover.Find(Root.transform, path);
            // a part of a part that came off earlier (the arm's links under its base): look in that piece
            Piece best = null;
            if (t == null)
                foreach (var d0 in debris.Values)
                    if (d0.T != null && path.StartsWith(d0.Path + "/") && (best == null || d0.Path.Length > best.Path.Length)) best = d0;
            if (best != null) t = NetRover.Find(best.T, path.Substring(best.Path.Length + 1));
            if (t == null) { Debug.Log($"[Net] debris {path}: not on our rover"); return; }
            var d = new Piece { Path = path, T = t, Parent = t.parent, LocalP = t.localPosition, LocalR = t.localRotation };
            t.SetParent(null, true);
            Unhide(t);
            debris[id] = d;
            Debug.Log($"[Net] {t.name} came off the host's rover: ours follows it");
        }

        /// <summary>The host's debris is gone (FIX CHASSIS put it back, or it was cleared): ours goes back where it came from.</summary>
        public void RemoveDebris(int id)
        {
            if (!debris.TryGetValue(id, out var d)) return;
            debris.Remove(id);
            if (d.T == null) return;
            if (d.Parent != null) { d.T.SetParent(d.Parent, false); d.T.localPosition = d.LocalP; d.T.localRotation = d.LocalR; }
            else Object.Destroy(d.T.gameObject);
        }

        public void ReadDebrisSnap(NetReader r, double t)
        {
            int n = r.U8();
            for (int i = 0; i < n; i++)
            {
                int id = r.U16(); var p = r.Vec3(); var q = r.Rot();
                if (debris.TryGetValue(id, out var d)) d.Track.Add(t, p, q);
            }
        }

        public void ApplyDebris(double rt)
        {
            foreach (var d in debris.Values)
                if (d.T != null && d.Track.Sample(rt, out var p, out var q)) d.T.SetPositionAndRotation(p, q);
        }

        public void ClearDebris() => debris.Clear();

        /// <summary>Show a part <see cref="HideUnsynced"/> hid (it came off: it is debris now, posed by itself).</summary>
        void Unhide(Transform t)
        {
            for (int i = hidden.Count - 1; i >= 0; i--)
                if (hidden[i] == null || hidden[i].transform.IsChildOf(t)) { if (hidden[i] != null) hidden[i].enabled = true; hidden.RemoveAt(i); }
        }

        /// <summary>The host's new layout. Then either swap the local rover (<see cref="NeedsSwap"/>) or <see cref="Resolve"/>.</summary>
        public void SetLayout(NetReader r)
        {
            int kind = Kind, config = Config; var had = paths;
            LayoutId = r.U16(); Kind = r.I16(); Config = r.U8();
            int n = r.U16();
            paths = new string[n];
            for (int i = 0; i < n; i++) paths[i] = r.Str();
            pos = new Vector3[n]; rot = new Quaternion[n];
            // the same rover with parts gone: go on with the snapshots we have (dropped, it jumped 0.1 s ahead and stood still that long)
            var from = new int[n]; bool same = kind == Kind && config == Config;
            for (int i = 0; i < n && same; i++) same = (from[i] = System.Array.IndexOf(had, paths[i])) >= 0;
            if (same) Buffer.Remap(from); else Buffer.Clear();
        }

        /// <summary>True when the local rover is not the kind / configuration the host has (the caller swaps it, then calls <see cref="Resolve"/>).</summary>
        public bool NeedsSwap(out GameObject local)
        {
            local = NetRover.FindRoot();
            if (local == null || LayoutId < 0) return false;
            return (Kind >= 0 && NetRover.KindOf(local) != Kind) || NetRover.ConfigOf(local) != Config;
        }

        /// <summary>Find the local rover and each of the host's links in it, and freeze it.</summary>
        public void Resolve()
        {
            Root = NetRover.FindRoot();
            links = new Transform[paths.Length];
            Missing = 0;
            var sb = new StringBuilder();
            for (int i = 0; i < paths.Length; i++)
            {
                links[i] = Root != null ? NetRover.Find(Root.transform, paths[i]) : null;
                if (links[i] == null) { Missing++; if (Missing <= 5) sb.Append(' ').Append(paths[i]); }
            }
            int frozen = NetPuppetTag.Freeze(Root);
            int gone = HideUnsynced();
            // PhysX keeps articulation links where it last simulated them, whatever their transforms say: without the
            // articulation the colliders are plain static ones that follow the poses we write (our astronaut walks against them)
            int bodies = SetArticulations(Root, false);
            Debug.Log($"[Net] rover puppet {(Root != null ? Root.name : "none")}: {paths.Length - Missing}/{paths.Length} links found" +
                      (Missing > 0 ? ", missing:" + sb : "") + $", {frozen} scripts/sounds off" +
                      (gone > 0 ? $", {gone} parts the host's rover no longer has (broken off) hidden" : "") +
                      $", {bodies} articulation bodies off");
        }

        /// <summary>Switch the articulation bodies under <paramref name="root"/> on or off; returns how many changed.
        /// On before swapping the rover or its payload (they work on the articulation), off again in <see cref="Resolve"/>.</summary>
        public static int SetArticulations(GameObject root, bool on)
        {
            if (root == null) return 0;
            int n = 0;
            foreach (var ab in root.GetComponentsInChildren<ArticulationBody>(true))
                if (ab.enabled != on) { ab.enabled = on; n++; }
            return n;
        }

        /// <summary>Links of our rover that the host's no longer has (a wheel or bogie broke off there and is debris now, not
        /// synced until phase 3): hide them rather than show them still attached. A later layout that has them again (FIX
        /// CHASSIS on the host) shows them again. Returns how many links are hidden.</summary>
        int HideUnsynced()
        {
            foreach (var r in hidden) if (r != null) r.enabled = true;
            hidden.Clear();
            if (Root == null) return 0;
            var synced = new HashSet<Transform>();
            foreach (var t in links) if (t != null) synced.Add(t);
            int n = 0;
            foreach (var ab in Root.GetComponentsInChildren<ArticulationBody>(true))
            {
                if (synced.Contains(ab.transform)) continue;
                n++;
                foreach (var r in ab.GetComponentsInChildren<Renderer>(true))
                {
                    var owner = r.transform;
                    while (owner != null && !owner.TryGetComponent(out ArticulationBody _)) owner = owner.parent;
                    if (owner != ab.transform || !r.enabled) continue;      // belongs to a deeper (maybe synced) link
                    r.enabled = false;
                    hidden.Add(r);
                }
            }
            return n;
        }

        public void ReadSnap(NetReader r, int layoutId, double hostTime)
        {
            int n = r.U16();
            if (layoutId != LayoutId || n != paths.Length) return;
            var s = Buffer.Rent(n);
            s.t = hostTime;
            for (int i = 0; i < n; i++) { s.pos[i] = r.Vec3(); s.rot[i] = r.Rot(); }
            Buffer.Add(s);
        }

        public void Apply(double renderTime)
        {
            if (Root == null || links.Length == 0 || !Buffer.Sample(renderTime, pos, rot)) return;
            // GetComponentsInChildren order: parents before children, so setting world poses in order is exact
            for (int i = 0; i < links.Length; i++)
                if (links[i] != null) links[i].SetPositionAndRotation(pos[i], rot[i]);
        }
    }
}
