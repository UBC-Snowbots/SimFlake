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
                parts.Add(rank > 0 ? c.name + "#" + rank : c.name);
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
                    if (c.name != name) continue;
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
            signature = sig; Root = root; Kind = kind; Config = config;
            links = new Transform[bodies.Length];
            paths = new string[bodies.Length];
            for (int i = 0; i < bodies.Length; i++) { links[i] = bodies[i].transform; paths[i] = NetRover.PathOf(links[i], root.transform); }
            LayoutId = (LayoutId + 1) & 0xFFFF;
            return true;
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

        /// <summary>The host's new layout. Then either swap the local rover (<see cref="NeedsSwap"/>) or <see cref="Resolve"/>.</summary>
        public void SetLayout(NetReader r)
        {
            LayoutId = r.U16(); Kind = r.I16(); Config = r.U8();
            int n = r.U16();
            paths = new string[n];
            for (int i = 0; i < n; i++) paths[i] = r.Str();
            pos = new Vector3[n]; rot = new Quaternion[n];
            Buffer.Clear();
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
