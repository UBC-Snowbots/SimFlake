using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// Host side: every astronaut in the host's world (any <see cref="Actor"/> with a <see cref="CharacterLook"/>), its look and
    /// its pose. The pose is sent as the bones themselves, after animation and IK (<see cref="NetCapture"/> runs last), so a
    /// raised sign arm or a crouch looks the same on every screen, and in phase 2 the host can show clients' astronauts the
    /// same way to its rover cameras.
    /// </summary>
    public sealed class NetActorsHost
    {
        public sealed class Entry
        {
            public int Id, Layout;
            public Actor Actor;
            public CharacterLook Look;
            public Transform Skeleton;
            /// <summary>The suit camera (the action camera taped to it is part of the look and must follow it).</summary>
            public Transform SuitCam;
            public Transform[] Bones = new Transform[0];
            public bool Dirty = true;
            public System.Action OnChanged;
        }

        readonly Dictionary<Actor, Entry> entries = new Dictionary<Actor, Entry>();
        int nextId = 1;
        public IEnumerable<Entry> Entries => entries.Values;
        public int Count => entries.Count;

        public void Clear()
        {
            foreach (var e in entries.Values) if (e.Look != null) e.Look.Changed -= e.OnChanged;
            entries.Clear();
        }

        /// <summary>Track new astronauts, drop gone ones (their ids into <paramref name="gone"/>), rebuild the bone list of any
        /// whose look changed (<paramref name="changed"/>: needs a new spawn message).</summary>
        public void Refresh(List<int> gone, List<Entry> changed)
        {
            foreach (var a in Actor.All)
            {
                if (a == null || entries.ContainsKey(a) || !a.TryGetComponent(out CharacterLook look)) continue;
                var e = new Entry { Id = nextId++, Actor = a, Look = look };
                e.OnChanged = () => e.Dirty = true;
                look.Changed += e.OnChanged;
                entries[a] = e;
            }
            List<Actor> drop = null;
            foreach (var kv in entries)
            {
                var e = kv.Value;
                if (kv.Key == null || !kv.Key.isActiveAndEnabled) { (drop ??= new List<Actor>()).Add(kv.Key); gone.Add(e.Id); continue; }
                if (e.Look.skeleton != e.Skeleton) e.Dirty = true;     // a body type swap replaces the model
                if (!e.Dirty) continue;
                e.Dirty = false;
                e.Skeleton = e.Look.skeleton;
                e.SuitCam = e.Actor.TryGetComponent(out AstronautController ctl) && ctl.suitCamera != null ? ctl.suitCamera.transform : null;
                e.Bones = BonesOf(e.Actor.gameObject, e.Skeleton);
                e.Layout = (e.Layout + 1) & 0xFF;
                changed.Add(e);
            }
            if (drop != null)
                foreach (var a in drop)
                {
                    var e = entries[a];
                    if (e.Look != null) e.Look.Changed -= e.OnChanged;
                    entries.Remove(a);
                }
        }

        /// <summary>The bones the visible meshes are skinned to, in hierarchy order (parents first).</summary>
        public static Transform[] BonesOf(GameObject actor, Transform skeleton)
        {
            if (skeleton == null) return new Transform[0];
            var used = new HashSet<Transform>();
            foreach (var smr in actor.GetComponentsInChildren<SkinnedMeshRenderer>())
                foreach (var b in smr.bones)
                    if (b != null && b.IsChildOf(skeleton) && b != skeleton) used.Add(b);
            var list = new List<Transform>();
            foreach (var t in skeleton.GetComponentsInChildren<Transform>(true)) if (used.Contains(t)) list.Add(t);
            return list.ToArray();
        }

        public static void WriteSpawn(NetWriter w, int worldSeq, Entry e)
        {
            w.Reset();
            w.U8(NetProtocol.ActorSpawn);
            w.U16(worldSeq); w.U16(e.Id); w.U8((byte)e.Layout);
            w.Str(e.Actor.displayName);
            w.Str(JsonUtility.ToJson(e.Look.Get()));
            int n = Mathf.Min(e.Bones.Length, 255);
            w.U8((byte)n);
            for (int i = 0; i < n; i++) w.Str(e.Bones[i].name);
        }

        public static void WriteDespawn(NetWriter w, int worldSeq, int id)
        {
            w.Reset();
            w.U8(NetProtocol.ActorDespawn);
            w.U16(worldSeq); w.U16(id);
        }

        public static bool WriteSnap(NetWriter w, int worldSeq, double hostTime, Entry e)
        {
            if (e.Actor == null || e.Skeleton == null) return false;
            w.Reset();
            w.U8(NetProtocol.ActorSnap);
            w.U16(worldSeq); w.U16(e.Id); w.U8((byte)e.Layout); w.F64(hostTime);
            e.Actor.transform.GetPositionAndRotation(out var p, out var r);
            w.Vec3(p); w.Rot(r);
            w.SmallVec3(e.Skeleton.localPosition); w.Rot(e.Skeleton.localRotation);
            w.Bool(e.SuitCam != null);
            if (e.SuitCam != null) { w.SmallVec3(e.SuitCam.localPosition); w.Rot(e.SuitCam.localRotation); }
            int n = Mathf.Min(e.Bones.Length, 255);
            w.U8((byte)n);
            for (int i = 0; i < n; i++)
            {
                var b = e.Bones[i];
                if (b == null) return false;
                w.SmallVec3(b.localPosition); w.Rot(b.localRotation);
            }
            return true;
        }
    }

    /// <summary>
    /// Client side: one of the host's astronauts, shown with the same look. A copy of the astronaut prefab stripped like the
    /// character creator's preview (no controller, items, cameras, colliders or sounds, so Tab can't pick it and nothing is
    /// published), its Animator off: the bones come from the snapshots. Snapshot slot 0 = root (world), 1 = skeleton (local),
    /// 2 = suit camera (local, carries the taped action camera), then the bones (local).
    /// </summary>
    public sealed class NetActorPuppet
    {
        const string AstronautResource = "Actors/Astronaut";

        public int Id { get; private set; }
        public int Layout { get; private set; } = -1;
        public string Name { get; private set; }
        public GameObject Go { get; private set; }
        public readonly SnapshotBuffer Buffer = new SnapshotBuffer();
        public int MissingBones { get; private set; }

        CharacterLook look;
        Transform suitCam;
        bool hasSuit;
        string lookJson;
        string[] boneNames = new string[0];
        Transform[] bones = new Transform[0];
        Transform mappedSkeleton;
        Vector3[] pos = new Vector3[0];
        Quaternion[] rot = new Quaternion[0];

        public NetActorPuppet(int id) { Id = id; }

        public void Spawn(NetReader r)
        {
            Layout = r.U8();
            Name = r.Str();
            string json = r.Str();
            int n = r.U8();
            boneNames = new string[n];
            for (int i = 0; i < n; i++) boneNames[i] = r.Str();
            pos = new Vector3[n + 3]; rot = new Quaternion[n + 3];
            Buffer.Clear();

            var data = new CharacterLook.Data();
            try { JsonUtility.FromJsonOverwrite(json, data); } catch (System.Exception) { }
            if (Go == null) Go = Build(Name, data, out look, out suitCam);
            else if (json != lookJson && look != null) look.Set(data);     // a new look: Apply swaps the model if the body type changed
            lookJson = json;
            if (Go != null) Go.name = "Net Astronaut: " + Name;
            MapBones();
        }

        static GameObject Build(string name, CharacterLook.Data data, out CharacterLook look, out Transform suitCam)
        {
            look = null; suitCam = null;
            var prefab = Resources.Load<GameObject>(AstronautResource);
            if (prefab == null) { Debug.LogWarning("[Net] no astronaut prefab at Resources/" + AstronautResource); return null; }
            var staging = new GameObject("net puppet staging");
            staging.SetActive(false);                       // nothing on the copy wakes up before it is stripped
            var go = Object.Instantiate(prefab, staging.transform);
            var ctl = go.GetComponent<AstronautController>();
            suitCam = ctl != null && ctl.suitCamera != null ? ctl.suitCamera.transform : null;
            var items = go.transform.Find("Items");
            if (items != null) Object.DestroyImmediate(items.gameObject);
            foreach (var mb in go.GetComponentsInChildren<MonoBehaviour>(true)) if (!(mb is CharacterLook)) Object.DestroyImmediate(mb);
            foreach (var c in go.GetComponentsInChildren<Collider>(true)) Object.DestroyImmediate(c);   // incl. the CharacterController
            foreach (var c in go.GetComponentsInChildren<Camera>(true)) Object.DestroyImmediate(c);
            foreach (var s in go.GetComponentsInChildren<AudioSource>(true)) Object.DestroyImmediate(s);
            look = go.GetComponent<CharacterLook>();
            if (look != null)
            {
                look.useSavedLook = false;
                look.suitCameraOverride = suitCam;
                look.Set(data, false);                      // Awake applies it
            }
            go.AddComponent<NetPuppetTag>();
            go.transform.SetParent(null, false);           // into the active scene, awake
            Object.Destroy(staging);
            return go;
        }

        void MapBones()
        {
            bones = new Transform[boneNames.Length];
            MissingBones = 0;
            var skel = mappedSkeleton = Skeleton;
            if (skel == null) { MissingBones = boneNames.Length; return; }
            var byName = new Dictionary<string, Transform>();
            foreach (var t in skel.GetComponentsInChildren<Transform>(true)) if (!byName.ContainsKey(t.name)) byName[t.name] = t;
            for (int i = 0; i < boneNames.Length; i++)
                if (!byName.TryGetValue(boneNames[i], out bones[i])) MissingBones++;
            // the host's bones are already animated: ours must not be
            foreach (var a in Go.GetComponentsInChildren<Animator>(true)) a.enabled = false;
        }

        Transform Skeleton => look != null && look.skeleton != null ? look.skeleton : null;

        public void ReadSnap(NetReader r, int layout, double hostTime)
        {
            var s = Buffer.Rent(pos.Length);
            s.t = hostTime;
            s.pos[0] = r.Vec3(); s.rot[0] = r.Rot();
            s.pos[1] = r.SmallVec3(); s.rot[1] = r.Rot();
            hasSuit = r.Bool();
            if (hasSuit) { s.pos[2] = r.SmallVec3(); s.rot[2] = r.Rot(); }
            else { s.pos[2] = Vector3.zero; s.rot[2] = Quaternion.identity; }
            int n = r.U8();
            if (layout != Layout || n != boneNames.Length) return;      // a spawn with a new bone list is on its way
            for (int i = 0; i < n; i++) { s.pos[i + 3] = r.SmallVec3(); s.rot[i + 3] = r.Rot(); }
            Buffer.Add(s);
        }

        public void Apply(double renderTime)
        {
            if (Go == null || !Buffer.Sample(renderTime, pos, rot)) return;
            if (Skeleton != mappedSkeleton) MapBones();     // the model was swapped (another body type)
            Go.transform.SetPositionAndRotation(pos[0], rot[0]);
            var skel = Skeleton;
            if (skel != null) skel.SetLocalPositionAndRotation(pos[1], rot[1]);
            if (hasSuit && suitCam != null) suitCam.SetLocalPositionAndRotation(pos[2], rot[2]);
            for (int i = 0; i < bones.Length; i++)
                if (bones[i] != null) bones[i].SetLocalPositionAndRotation(pos[i + 3], rot[i + 3]);
        }

        public void Destroy() { if (Go != null) Object.Destroy(Go); Go = null; }
    }
}
