using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// The astronauts one machine sends (see <c>claude/multiplayer.md</c>). On the host: every astronaut in its world (any
    /// <see cref="Actor"/> with a <see cref="CharacterLook"/>) plus every client's astronaut it shows (relayed to the other
    /// clients). On a client: its own astronaut(s), sent to the host. Each one's look and pose. The pose is sent as the bones
    /// themselves, after animation and IK (<see cref="NetCapture"/> runs last), so a raised sign, a pose or a crouch looks the
    /// same on every screen and to the host's rover cameras.
    /// </summary>
    public sealed class NetActorsHost
    {
        public const int HostOwner = 0xFFFF;

        public sealed class Entry
        {
            public int Id, Layout;
            /// <summary>Peer id of the client that plays it (host side), or <see cref="HostOwner"/>: this machine's own.</summary>
            public int Owner = HostOwner;
            public Actor Actor;
            public CharacterLook Look;
            /// <summary>Host only: a client's astronaut, shown here as a puppet and relayed from its interpolated pose.</summary>
            public NetActorPuppet Remote;
            public Transform Skeleton;
            /// <summary>The suit camera (the action camera taped to it is part of the look and must follow it).</summary>
            public Transform SuitCam;
            public Transform[] Bones = new Transform[0];
            public bool Dirty = true;
            /// <summary>What the last spawn said: dead (a body), and the hotbar's item names (a picked-up shotgun shows on the puppet).</summary>
            public bool SentDead; public string SentItems = "";
            public System.Action OnChanged;
            public bool Dead => Remote != null ? Remote.Dead : Actor is AstronautController a && a.Dead;
            /// <summary>Item names in hotbar order ("" for none), joined by '|'.</summary>
            public string Items
            {
                get
                {
                    if (Dead) return "";
                    if (Remote != null) return string.Join("|", Remote.ItemLabels);
                    var hb = Actor is AstronautController a ? a.Hotbar : null;
                    if (hb == null) return "";
                    var sb = new System.Text.StringBuilder();
                    for (int i = 0; i < hb.items.Count; i++) { if (i > 0) sb.Append('|'); sb.Append(hb.items[i] != null ? hb.items[i].itemName : ""); }
                    return sb.ToString();
                }
            }
            public Transform Root => Actor != null ? Actor.transform : Remote != null && Remote.Go != null ? Remote.Go.transform : null;
        }

        // keyed by the Actor (this machine's astronauts) or the NetActorPuppet (clients' astronauts, host side)
        readonly Dictionary<object, Entry> entries = new Dictionary<object, Entry>();
        int nextId = 1;
        public IEnumerable<Entry> Entries => entries.Values;
        /// <summary>The entry of an Actor (this machine's) or a NetActorPuppet (a client's, host side), or null.</summary>
        public Entry EntryOf(object key) => key != null && entries.TryGetValue(key, out var e) ? e : null;
        public int Count => entries.Count;
        /// <summary>Astronauts of this machine's own (not other players' relayed through it).</summary>
        public int LocalCount { get { int n = 0; foreach (var e in entries.Values) if (e.Remote == null) n++; return n; } }

        public void Clear()
        {
            foreach (var e in entries.Values) if (e.Look != null) e.Look.Changed -= e.OnChanged;
            entries.Clear();
        }

        /// <summary>Host: show a client's astronaut to everyone else too (a spawn goes out at the next <see cref="Refresh"/>).</summary>
        public Entry AddRemote(NetActorPuppet p, int owner)
        {
            if (entries.TryGetValue(p, out var e)) { e.Dirty = true; return e; }
            e = new Entry { Id = nextId++, Remote = p, Owner = owner };
            entries[p] = e;
            return e;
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
            List<object> drop = null;
            foreach (var kv in entries)
            {
                var e = kv.Value;
                bool alive = e.Remote != null ? e.Remote.Go != null : e.Actor != null && e.Actor.isActiveAndEnabled;
                if (!alive) { (drop ??= new List<object>()).Add(kv.Key); gone.Add(e.Id); continue; }
                if (e.Dead != e.SentDead || e.Items != e.SentItems) e.Dirty = true;
                if (e.Remote != null)
                {
                    if (!e.Dirty) continue;
                    e.Dirty = false;
                    e.Layout = (e.Layout + 1) & 0xFF;
                    changed.Add(e);
                    continue;
                }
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
                foreach (var k in drop)
                {
                    var e = entries[k];
                    if (e.Look != null) e.Look.Changed -= e.OnChanged;
                    entries.Remove(k);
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

        // ------------------------------------------------------------ messages

        /// <summary>Host -> clients: one astronaut's look and bone list.</summary>
        public static void WriteSpawn(NetWriter w, int worldSeq, Entry e)
        {
            w.Reset();
            w.U8(NetProtocol.ActorSpawn);
            w.U16(worldSeq); w.U16(e.Id); w.U16(e.Owner);
            w.U8((byte)(e.Dead ? 1 : 0));
            WriteSpawnBody(w, e);
        }

        /// <summary>Client -> host: its own astronaut's look and bone list (<paramref name="e"/>.Id is the client's own id).</summary>
        public static void WriteOwnSpawn(NetWriter w, int worldSeq, Entry e)
        {
            w.Reset();
            w.U8(NetProtocol.OwnSpawn);
            w.U16(worldSeq); w.U16(e.Id);
            WriteSpawnBody(w, e);
        }

        /// <summary>Layout, name, look JSON, bone names: what <see cref="NetActorPuppet.Spawn"/> reads.</summary>
        static void WriteSpawnBody(NetWriter w, Entry e)
        {
            w.U8((byte)e.Layout);
            e.SentDead = e.Dead; e.SentItems = e.Items;
            if (e.Remote != null)
            {
                w.Str(e.Remote.Name); w.Str(e.Remote.LookJson);
                var names = e.Remote.BoneNames;
                w.U8((byte)names.Length);
                foreach (var n in names) w.Str(n);
                w.Str(e.SentItems);
                return;
            }
            // the host's own astronauts carry the host player's name (its tag on the clients), as clients' carry theirs
            string name = e.Actor.displayName;
            if (NetSession.IsHost && NetSession.Instance != null)
                name = NetSession.Instance.HostActorsLocal > 1 ? $"{NetSession.PlayerName} ({name})" : NetSession.PlayerName;
            w.Str(name);
            w.Str(JsonUtility.ToJson(e.Look.Get()));
            int count = Mathf.Min(e.Bones.Length, 255);
            w.U8((byte)count);
            for (int i = 0; i < count; i++) w.Str(e.Bones[i].name);
            w.Str(e.SentItems);
        }

        public static void WriteDespawn(NetWriter w, int worldSeq, int id, byte msg = NetProtocol.ActorDespawn)
        {
            w.Reset();
            w.U8(msg);
            w.U16(worldSeq); w.U16(id);
        }

        /// <summary>Host -> clients (<see cref="NetProtocol.ActorSnap"/>) or client -> host (<see cref="NetProtocol.OwnSnap"/>,
        /// <paramref name="time"/> = the client's clock): the pose now.</summary>
        public static bool WriteSnap(NetWriter w, byte msg, int worldSeq, double time, Entry e)
        {
            w.Reset();
            w.U8(msg);
            w.U16(worldSeq); w.U16(e.Id); w.U8((byte)e.Layout); w.F64(time);
            if (e.Remote != null) return e.Remote.WriteSampled(w);
            if (e.Actor == null || e.Skeleton == null) return false;
            var root = e.Actor.transform;
            root.GetPositionAndRotation(out var p, out var r);
            w.Vec3(p); w.Rot(r);
            w.SmallVec3(e.Skeleton.localPosition); w.Rot(e.Skeleton.localRotation);
            // suit camera and held item in the actor's frame: on the puppet they hang from other parents
            w.Bool(e.SuitCam != null);
            if (e.SuitCam != null) WriteInRoot(w, root, e.SuitCam);
            // what is really in the hand (while switching items still the old one, or nothing), not the slot chosen
            var holder = e.Actor is AstronautController ac && !ac.Dead && ac.Hotbar != null && ac.Hotbar.enabled ? ac : null;
            var item = holder != null && holder.SlotInHand >= 0 ? holder.ItemInHand : null;
            var model = item != null ? item.WorldModel : null;
            if (model != null && model.activeInHierarchy)
            {
                w.U8((byte)holder.SlotInHand); w.I32(item.NetState);
                WriteInRoot(w, root, model.transform);
            }
            else w.U8(255);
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

        static void WriteInRoot(NetWriter w, Transform root, Transform t)
        {
            w.SmallVec3(root.InverseTransformPoint(t.position));
            w.Rot(Quaternion.Inverse(root.rotation) * t.rotation);
        }
    }

    /// <summary>
    /// Someone else's astronaut, shown with the same look: on a client the host's and the other clients' astronauts, on the host
    /// each client's. A copy of the astronaut prefab stripped like the character creator's preview (no controller, hotbar,
    /// cameras, colliders or sounds, so Tab can't pick it and nothing is published), its Animator off: the bones come from
    /// the snapshots. The prefab's items stay (models only: the snapshot says which one is in hand, its state and where it is).
    /// On the host the puppet also gets a capsule on layer NetPuppet, which collides with nothing but is hit by rays (the rover's
    /// lidar sees the person; the rover's body and tyres pass through: the client's astronaut is the one stopped by the rover,
    /// on the client, and a kinematic body here would shove the rover with unlimited force). It keeps its suit camera,
    /// published on ROS as <c>/astronautN/camera/...</c> like a local astronaut's (rendered only while subscribed).
    /// Snapshot slot 0 = root (world), 1 = skeleton (local), 2 = suit camera (actor frame), 3 = item in hand (actor frame),
    /// then the bones (local).
    /// </summary>
    public sealed class NetActorPuppet
    {
        const string AstronautResource = "Actors/Astronaut";
        const int Slots = 4;

        public int Id { get; private set; }
        public int Layout { get; private set; } = -1;
        public string Name { get; private set; }
        public GameObject Go { get; private set; }
        public readonly SnapshotBuffer Buffer = new SnapshotBuffer();
        public int MissingBones { get; private set; }
        public string LookJson => lookJson;
        public string[] BoneNames => boneNames;
        /// <summary>Host side: the ROS topic prefix of this puppet's suit camera ("/astronaut2"), or null.</summary>
        public string RosPrefix { get; private set; }
        /// <summary>The item shown in hand, or null.</summary>
        public ActorItem HeldItem => shownSlot >= 0 && shownSlot < items.Length ? items[shownSlot] : null;
        public Camera SuitCamera => suitCam != null ? suitCam.GetComponent<Camera>() : null;
        /// <summary>For prints this astronaut made on its own machine (<see cref="Footprints.RemotePlant"/>).</summary>
        public Footprints Footprints { get; private set; }
        /// <summary>Hit tests for weapons (ActorHealth; the host decides damage for every player's astronaut).</summary>
        public ActorHealth Health { get; private set; }
        /// <summary>A body: on the host its ragdoll moves it (not the snapshots any more); on a client the spawn said so.</summary>
        public bool Dead { get; private set; }
        /// <summary>Host: the player went limp (K): the host's ragdoll moves it until they get up (<see cref="SetLimp"/>).</summary>
        public bool Limp { get; private set; }
        /// <summary>Posed from at least one snapshot (not standing in the prefab's rest pose).</summary>
        public bool Shown => sampled;
        /// <summary>The sender's hotbar, item names in order (a runtime item, e.g. the shotgun, is shown from its kind).</summary>
        public string[] ItemLabels { get; private set; } = new string[0];

        /// <summary>Where the item in its hand is now (world), and whether it is one of the prefab's items (else something it
        /// picked up: the hammer). False with empty hands.</summary>
        public bool HeldPose(out Vector3 p, out Quaternion r, out bool prefabItem)
        {
            p = Vector3.zero; r = Quaternion.identity; prefabItem = false;
            if (Go == null || !sampled || itemSlot == 255) return false;
            var root = Go.transform;
            p = root.TransformPoint(pos[3]); r = root.rotation * rot[3];
            prefabItem = itemSlot < items.Length && items[itemSlot] != null;     // something the puppet shows itself (not the hammer)
            return true;
        }

        readonly bool forHost;
        CharacterLook look;
        Transform suitCam;
        Rigidbody body;
        ActorItem[] items = new ActorItem[0];
        string lookJson;
        string[] boneNames = new string[0];
        Transform[] bones = new Transform[0];
        Transform mappedSkeleton;
        Vector3[] pos = new Vector3[0];
        Quaternion[] rot = new Quaternion[0];
        // latest (not interpolated) per-snapshot values
        bool hasSuit, sampled;
        int itemSlot = 255, itemState, shownSlot = -1, appliedState = int.MinValue;

        public NetActorPuppet(int id, bool forHost = false) { Id = id; this.forHost = forHost; }

        /// <summary>Spawn flags (ActorSpawn only, before the body): dead.</summary>
        public void SpawnFlags(int flags) { if ((flags & 1) != 0) Dead = true; }

        public void Spawn(NetReader r)
        {
            Layout = r.U8();
            Name = r.Str();
            string json = r.Str();
            int n = r.U8();
            boneNames = new string[n];
            for (int i = 0; i < n; i++) boneNames[i] = r.Str();
            pos = new Vector3[n + Slots]; rot = new Quaternion[n + Slots];
            Buffer.Clear(); sampled = false;

            var data = new CharacterLook.Data();
            try { JsonUtility.FromJsonOverwrite(json, data); } catch (System.Exception) { }
            if (Go == null) Go = Build(data);
            else if (json != lookJson && look != null) look.Set(data);     // a new look: Apply swaps the model if the body type changed
            lookJson = json;
            if (Go != null) Go.name = "Net Astronaut: " + Name;
            MapBones();
            string items = r.Remaining > 0 ? r.Str() : "";
            ItemLabels = items == "" ? new string[0] : items.Split('|');
            SetupItems();
            if (Health != null) Health.Name = Name;
        }

        /// <summary>One item per hotbar slot: the prefab's own where they match, else a runtime one of a registered kind (the
        /// shotgun: a real ShotgunItem with nobody holding it, a model the snapshots pose), else none (the hammer: the host
        /// poses its real one).</summary>
        void SetupItems()
        {
            if (Go == null) return;
            var parent = prefabItems.Length > 0 && prefabItems[0] != null ? prefabItems[0].transform.parent : Go.transform;
            var next = new ActorItem[ItemLabels.Length];
            var spare = new List<ActorItem>(runtimeItems);
            for (int i = 0; i < ItemLabels.Length; i++)
            {
                string l = ItemLabels[i];
                if (i < prefabItems.Length && prefabItems[i] != null && prefabItems[i].itemName == l) { next[i] = prefabItems[i]; continue; }
                var have = spare.Find(x => x != null && x.itemName == l);
                if (have != null) { spare.Remove(have); next[i] = have; continue; }
                if (ItemPickup.Kinds.TryGetValue(l, out var kind))
                {
                    next[i] = kind.Make(parent);
                    runtimeItems.Add(next[i]);
                }
            }
            foreach (var x in spare) { runtimeItems.Remove(x); if (x != null) Object.Destroy(x.gameObject); }
            if (shownSlot >= 0 && shownSlot < items.Length && items[shownSlot] != null && System.Array.IndexOf(next, items[shownSlot]) != shownSlot)
                items[shownSlot].SetSelected(false);
            // prefab items not in the list any more (none today) stay put away
            items = ItemLabels.Length > 0 ? next : prefabItems;
            shownSlot = -1;
        }
        readonly List<ActorItem> runtimeItems = new List<ActorItem>();
        ActorItem[] prefabItems = new ActorItem[0];

        /// <summary>Host: this player's astronaut died. Its pose is the ragdoll's from now on (ActorHealth made it), and it holds nothing.</summary>
        public void Die()
        {
            Dead = true;
            // what can lie in the world (the shotgun) falls where they fell: someone else can pick it up
            if (forHost && Go != null)
            {
                Vector3 at = Go.transform.position + Vector3.up * 1.1f + Go.transform.forward * 0.3f;
                foreach (var l in ItemLabels) ItemPickup.DropKind(l, at, Go.transform.rotation * Quaternion.Euler(0, 90, 90), Vector3.zero);
            }
            if (shownSlot >= 0 && shownSlot < items.Length && items[shownSlot] != null) items[shownSlot].SetSelected(false);
            ItemLabels = new string[0];
            foreach (var x in runtimeItems) if (x != null) Object.Destroy(x.gameObject);
            runtimeItems.Clear();
            items = prefabItems; shownSlot = -1; itemSlot = 255;
            if (body != null) { Object.Destroy(body); body = null; }
            if (Go != null && Go.TryGetComponent(out CapsuleCollider cap)) Object.Destroy(cap);
        }

        /// <summary>Host: the player's astronaut goes limp (a ragdoll here, physics is the host's, moving at <paramref name="velocity"/>)
        /// or gets up (the ragdoll comes apart; the client animates the getting up, the snapshots pose it again).</summary>
        public void SetLimp(bool on, Vector3 velocity)
        {
            if (!forHost || Dead || Go == null || Health == null || on == Limp) return;
            Limp = on;
            var cap = Go.GetComponent<CapsuleCollider>();
            if (cap != null) cap.enabled = !on;                 // the lidar sees the ragdoll's colliders meanwhile
            if (on) Health.MakeRagdoll(velocity);
            else Health.RemoveRagdoll();
        }

        GameObject Build(CharacterLook.Data data)
        {
            look = null; suitCam = null;
            var prefab = Resources.Load<GameObject>(AstronautResource);
            if (prefab == null) { Debug.LogWarning("[Net] no astronaut prefab at Resources/" + AstronautResource); return null; }
            var staging = new GameObject("net puppet staging");
            staging.SetActive(false);                       // nothing on the copy wakes up before it is stripped
            var go = Object.Instantiate(prefab, staging.transform);
            var ctl = go.GetComponent<AstronautController>();
            var cam = ctl != null ? ctl.suitCamera : null;
            if (ctl != null && ctl.suitLight != null) ActorItem.PuppetTemplate = ctl.suitLight;   // items' materials, as on a real astronaut
            suitCam = cam != null ? cam.transform : null;
            foreach (var mb in go.GetComponentsInChildren<MonoBehaviour>(true))
            {
                if (mb is CharacterLook || mb is ActorItem || mb is Footprints) continue;     // prints made elsewhere are pressed and heard here
                if (forHost && mb is RGBCameraCapture && cam != null && mb.transform == cam.transform) continue;
                Object.DestroyImmediate(mb);
            }
            foreach (var c in go.GetComponentsInChildren<Collider>(true)) Object.DestroyImmediate(c);   // incl. the CharacterController
            foreach (var c in go.GetComponentsInChildren<Camera>(true)) if (!forHost || c != cam) Object.DestroyImmediate(c);
            foreach (var s in go.GetComponentsInChildren<AudioSource>(true)) Object.DestroyImmediate(s);
            items = prefabItems = go.GetComponentsInChildren<ActorItem>(true);   // hotbar order (sibling order under Items)
            Footprints = go.GetComponent<Footprints>();
            look = go.GetComponent<CharacterLook>();
            if (look != null)
            {
                look.useSavedLook = false;
                look.suitCameraOverride = suitCam;
                look.Set(data, false);                      // Awake applies it
            }
            if (forHost)
            {
                // what the rover's lidar meets: a person-sized capsule that collides with nothing (see above)
                var cap = go.AddComponent<CapsuleCollider>();
                cap.radius = 0.28f; cap.height = 1.8f; cap.center = new Vector3(0, 0.9f, 0);
                int layer = PuppetLayer;
                if (layer >= 0) go.layer = layer; else cap.isTrigger = true;
                body = go.AddComponent<Rigidbody>();
                body.isKinematic = true; body.interpolation = RigidbodyInterpolation.None;
                if (cam != null && cam.TryGetComponent(out RGBCameraCapture capture)) RosPrefix = RenameTopics(capture);
            }
            go.AddComponent<NetPuppetTag>();
            Health = go.AddComponent<ActorHealth>();
            Health.Tag = this;
            Health.Dying += () => { if (forHost) Die(); };
            go.transform.SetParent(null, false);           // into the active scene, awake
            Object.Destroy(staging);
            return go;
        }

        /// <summary>Layer "NetPuppet" (ProjectSettings/TagManager), set to collide with no layer; -1 if the build lacks it.</summary>
        static int PuppetLayer
        {
            get
            {
                int l = LayerMask.NameToLayer("NetPuppet");
                if (l >= 0 && !Physics.GetIgnoreLayerCollision(l, 0))
                    for (int i = 0; i < 32; i++) Physics.IgnoreLayerCollision(l, i, true);
                return l;
            }
        }

        /// <summary>Give the suit camera the first free <c>/astronautN/</c> topics (the host's own astronauts have theirs).</summary>
        static string RenameTopics(RGBCameraCapture cap)
        {
            var used = new HashSet<string>();
            foreach (var c in Object.FindObjectsOfType<RGBCameraCapture>(true))
                if (c != cap && c.imageTopic != null && c.imageTopic.StartsWith("/astronaut"))
                    used.Add(c.imageTopic.Substring(0, c.imageTopic.IndexOf('/', 1) < 0 ? c.imageTopic.Length : c.imageTopic.IndexOf('/', 1)));
            int n = 2;
            while (used.Contains("/astronaut" + n)) n++;
            string prefix = "/astronaut" + n;
            cap.imageTopic = cap.imageTopic.Replace("/astronaut/", prefix + "/");
            cap.cameraInfoTopic = cap.cameraInfoTopic.Replace("/astronaut/", prefix + "/");
            cap.frameid = cap.frameid.Replace("astronaut_", $"astronaut{n}_");
            return prefix;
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
            // the sender's bones are already animated: ours must not be
            foreach (var a in Go.GetComponentsInChildren<Animator>(true)) a.enabled = false;
        }

        Transform Skeleton => look != null && look.skeleton != null ? look.skeleton : null;

        public void ReadSnap(NetReader r, int layout, double time)
        {
            var s = Buffer.Rent(pos.Length);
            s.t = time;
            s.pos[0] = r.Vec3(); s.rot[0] = r.Rot();
            s.pos[1] = r.SmallVec3(); s.rot[1] = r.Rot();
            bool suit = r.Bool();
            if (suit) { s.pos[2] = r.SmallVec3(); s.rot[2] = r.Rot(); }
            else { s.pos[2] = Vector3.zero; s.rot[2] = Quaternion.identity; }
            int slot = r.U8(), state = 0;
            if (slot != 255) { state = r.I32(); s.pos[3] = r.SmallVec3(); s.rot[3] = r.Rot(); }
            else { s.pos[3] = Vector3.zero; s.rot[3] = Quaternion.identity; }
            int n = r.U8();
            if (layout != Layout || n != boneNames.Length || s.pos.Length != n + Slots) return;     // a spawn with a new bone list is on its way
            for (int i = 0; i < n; i++) { s.pos[i + Slots] = r.SmallVec3(); s.rot[i + Slots] = r.Rot(); }
            if (time >= Buffer.Newest) { hasSuit = suit; itemSlot = slot; itemState = state; }
            Buffer.Add(s);
        }

        public void Apply(double renderTime)
        {
            if (forHost && (Dead || Limp)) return;          // the ragdoll has it
            if (Go == null || !Buffer.Sample(renderTime, pos, rot)) return;
            sampled = true;
            if (Skeleton != mappedSkeleton) MapBones();     // the model was swapped (another body type)
            var root = Go.transform;
            if (body != null) { body.MovePosition(pos[0]); body.MoveRotation(rot[0]); }
            root.SetPositionAndRotation(pos[0], rot[0]);
            var skel = Skeleton;
            if (skel != null) skel.SetLocalPositionAndRotation(pos[1], rot[1]);
            if (hasSuit && suitCam != null) suitCam.SetPositionAndRotation(root.TransformPoint(pos[2]), root.rotation * rot[2]);
            ApplyItem(root);
            for (int i = 0; i < bones.Length; i++)
                if (bones[i] != null) bones[i].SetLocalPositionAndRotation(pos[i + Slots], rot[i + Slots]);
        }

        void ApplyItem(Transform root)
        {
            int slot = itemSlot < items.Length && items[itemSlot] != null ? itemSlot : -1;     // one we can't show (the hammer: the host poses its own): hands only
            if (slot != shownSlot)
            {
                if (shownSlot >= 0 && items[shownSlot] != null) items[shownSlot].SetSelected(false);
                shownSlot = slot;
                appliedState = int.MinValue;
                if (slot >= 0 && items[slot] != null) items[slot].SetSelected(true);
            }
            if (slot < 0 || items[slot] == null) return;
            var it = items[slot];
            if (itemState != appliedState) { appliedState = itemState; it.NetState = itemState; }
            var model = it.WorldModel;
            if (model == null) return;
            if (!model.activeSelf) model.SetActive(true);
            model.transform.SetPositionAndRotation(root.TransformPoint(pos[3]), root.rotation * rot[3]);
        }

        /// <summary>Host relaying a client's astronaut: the pose it shows now (the last <see cref="Apply"/>), in the snapshot layout.</summary>
        public bool WriteSampled(NetWriter w)
        {
            if (Go == null || !sampled) return false;
            if (Dead || Limp) return WriteBody(w);
            w.Vec3(pos[0]); w.Rot(rot[0]);
            w.SmallVec3(pos[1]); w.Rot(rot[1]);
            w.Bool(hasSuit);
            if (hasSuit) { w.SmallVec3(pos[2]); w.Rot(rot[2]); }
            if (itemSlot != 255) { w.U8((byte)itemSlot); w.I32(itemState); w.SmallVec3(pos[3]); w.Rot(rot[3]); }
            else w.U8(255);
            w.U8((byte)boneNames.Length);
            for (int i = 0; i < boneNames.Length; i++) { w.SmallVec3(pos[i + Slots]); w.Rot(rot[i + Slots]); }
            return true;
        }

        /// <summary>Host: a dead (or limp) player's body as it lies now (the ragdoll moves the bones), in the snapshot layout.</summary>
        public bool WriteBody(NetWriter w)
        {
            var root = Go.transform;
            var skel = Skeleton;
            w.Vec3(root.position); w.Rot(root.rotation);
            w.SmallVec3(skel != null ? skel.localPosition : Vector3.zero); w.Rot(skel != null ? skel.localRotation : Quaternion.identity);
            w.Bool(false);
            w.U8(255);
            w.U8((byte)bones.Length);
            for (int i = 0; i < bones.Length; i++)
            {
                var b = bones[i];
                w.SmallVec3(b != null ? b.localPosition : pos[i + Slots]); w.Rot(b != null ? b.localRotation : rot[i + Slots]);
            }
            return true;
        }

        public void Destroy() { if (Go != null) Object.Destroy(Go); Go = null; }
    }
}
