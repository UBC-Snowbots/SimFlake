using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// Host: things lying in the world that were made at run time (<see cref="ItemPickup.Runtime"/>: a shotgun called up with
    /// the command device, one dropped where its holder died). They have no scene path the clients know, so each gets an id:
    /// <see cref="NetProtocol.ItemSpawn"/> (kind + pose), <see cref="NetProtocol.ItemSnap"/> while it moves,
    /// <see cref="NetProtocol.ItemDespawn"/> when someone takes it. Only kinds registered with <see cref="ItemPickup.RegisterKind"/>.
    /// </summary>
    public sealed class NetItemsHost
    {
        public sealed class I { public int Id; public ItemPickup K; public string Label; public Vector3 P; public Quaternion R; public float MovedAt = -10; }
        readonly Dictionary<ItemPickup, I> byPickup = new Dictionary<ItemPickup, I>();
        readonly Dictionary<int, I> byId = new Dictionary<int, I>();
        int nextId = 1;
        public const int PerPacket = 40;
        public int Count => byId.Count;
        public IEnumerable<I> All => byId.Values;

        public void Clear() { byPickup.Clear(); byId.Clear(); }

        public ItemPickup Find(int id) => byId.TryGetValue(id, out var i) && i.K != null ? i.K : null;

        public void Refresh(List<I> added, List<int> gone)
        {
            foreach (var k in ItemPickup.All)
            {
                if (k == null || !k.Runtime || k.make == null || byPickup.ContainsKey(k) || !ItemPickup.Kinds.ContainsKey(k.label)) continue;
                var i = new I { Id = nextId++ & 0xFFFF, K = k, Label = k.label, P = k.transform.position, R = k.transform.rotation };
                if (i.Id == 0) i.Id = nextId++;
                byPickup[k] = i; byId[i.Id] = i; added.Add(i);
            }
            var drop = new List<I>();
            foreach (var i in byId.Values) if (i.K == null || !i.K.isActiveAndEnabled || i.K.make == null) drop.Add(i);
            foreach (var i in drop) { byId.Remove(i.Id); if (i.K != null) byPickup.Remove(i.K); else Prune(); gone.Add(i.Id); }
        }

        void Prune()
        {
            var dead = new List<ItemPickup>();
            foreach (var kv in byPickup) if (kv.Key == null) dead.Add(kv.Key);
            foreach (var k in dead) byPickup.Remove(k);
        }

        /// <summary>The ones that moved (or settled less than 0.5 s ago).</summary>
        public void Collect(List<I> into, float now)
        {
            into.Clear();
            foreach (var i in byId.Values)
            {
                if (i.K == null) continue;
                var t = i.K.transform;
                if ((t.position - i.P).sqrMagnitude > 1e-8f || Quaternion.Angle(t.rotation, i.R) > 0.05f) { i.P = t.position; i.R = t.rotation; i.MovedAt = now; }
                if (now - i.MovedAt < 0.5f) into.Add(i);
            }
        }

        public static void WriteSpawn(NetWriter w, int seq, I i)
        {
            w.Reset(); w.U8(NetProtocol.ItemSpawn); w.U16(seq); w.U16(i.Id); w.Str(i.Label);
            w.Vec3(i.K.transform.position); w.Rot(i.K.transform.rotation);
        }

        public static void WriteSnap(NetWriter w, int seq, double t, List<I> list, int from, int n)
        {
            w.Reset(); w.U8(NetProtocol.ItemSnap); w.U16(seq); w.F64(t); w.U8((byte)n);
            for (int k = from; k < from + n; k++) { w.U16(list[k].Id); w.Vec3(list[k].P); w.Rot(list[k].R); }
        }
    }

    /// <summary>Client: copies of the host's runtime items (kinematic: physics is the host's), posed from its snapshots. E on
    /// one asks the host for it (<see cref="NetProtocol.ItemTake"/>).</summary>
    public sealed class NetItemsClient
    {
        sealed class C { public ItemPickup K; public readonly NetPoseTrack Track = new NetPoseTrack(); }
        readonly Dictionary<int, C> items = new Dictionary<int, C>();
        public int Count => items.Count;

        public void Clear()
        {
            foreach (var c in items.Values) if (c.K != null) Object.Destroy(c.K.gameObject);
            items.Clear();
        }

        public ItemPickup Find(int id) => items.TryGetValue(id, out var c) ? c.K : null;

        public void Spawn(int id, string label, Vector3 p, Quaternion r)
        {
            Despawn(id);
            if (!ItemPickup.Kinds.TryGetValue(label, out var kind)) { Debug.LogWarning($"[Net] the host has a {label}, which this build doesn't know"); return; }
            var model = kind.Model();
            if (model == null) return;
            var k = ItemPickup.Drop(model, label, kind.Make, p, r, kind.Mass);
            k.NetId = id; k.Runtime = false;          // a copy: not ours to share
            if (k.TryGetComponent(out Rigidbody rb)) { rb.isKinematic = true; rb.interpolation = RigidbodyInterpolation.None; }
            k.gameObject.AddComponent<NetPuppetTag>();
            items[id] = new C { K = k };
        }

        public void Despawn(int id)
        {
            if (!items.TryGetValue(id, out var c)) return;
            if (c.K != null) Object.Destroy(c.K.gameObject);
            items.Remove(id);
        }

        /// <summary>Taken by us: the copy goes (PickUp destroyed it already).</summary>
        public void Forget(int id) => items.Remove(id);

        public void Receive(int id, double t, Vector3 p, Quaternion r) { if (items.TryGetValue(id, out var c)) c.Track.Add(t, p, r); }

        public void Apply(double rt)
        {
            foreach (var c in items.Values)
            {
                if (c.K == null || !c.Track.Sample(rt, out var p, out var r)) continue;
                c.K.transform.SetPositionAndRotation(p, r);
            }
        }
    }
}
