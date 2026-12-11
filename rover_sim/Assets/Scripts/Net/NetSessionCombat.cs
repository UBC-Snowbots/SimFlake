using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// Phase 5 of <see cref="NetSession"/> (see <c>claude/multiplayer.md</c>): things made at run time lying in the world
    /// (<see cref="NetItemsHost"/>: the shotgun), weapons and people's health. The host is the referee: a client that fires
    /// sends the shot (muzzle, direction, pellet seed, the gun's numbers) and the host runs the same pellets in its world, so
    /// damage to the rover and to people is the host's (<see cref="ActorHealth"/>); everyone else gets the shot to see and hear
    /// it. When a player's astronaut dies the host makes its ragdoll, the body becomes the host's (owner 0xFFFF, sent to everyone
    /// including that player) and the player is told (<see cref="NetProtocol.Died"/>): they watch from then on. No respawn in
    /// that world, even after rejoining; a new world (the host loads one) starts everyone alive.
    /// </summary>
    public partial class NetSession
    {
        // host
        readonly NetItemsHost itemsHost = new NetItemsHost();
        readonly List<NetItemsHost.I> itemsAdded = new List<NetItemsHost.I>(), itemsMoving = new List<NetItemsHost.I>();
        readonly List<int> itemsGone = new List<int>();
        /// <summary>Players who died in this world (by name: rejoining doesn't bring them back).</summary>
        readonly HashSet<string> deadNames = new HashSet<string>();
        /// <summary>Dead players' bodies (puppets the host's ragdolls move), kept when they leave.</summary>
        readonly List<NetActorPuppet> bodies = new List<NetActorPuppet>();
        // client
        readonly NetItemsClient itemsClient = new NetItemsClient();
        /// <summary>Client: our astronaut died in this world (we watch now).</summary>
        public bool YouAreDead { get; private set; }
        public int ItemsShared => role == Role.Host ? itemsHost.Count : itemsClient.Count;
        public IReadOnlyCollection<string> DeadPlayers => deadNames;

        void CombatHook(bool on)
        {
            ActorHealth.Hurt -= OnHurt; ActorHealth.Died -= OnDied;
            if (on) { ActorHealth.Hurt += OnHurt; ActorHealth.Died += OnDied; }
        }

        void CombatReset()
        {
            itemsHost.Clear(); itemsClient.Clear();
            foreach (var b in bodies) b.Destroy();
            bodies.Clear();
            deadNames.Clear();
            YouAreDead = false;
        }

        static void WriteSpec(NetWriter w, ShotgunItem.BlastSpec s)
        {
            w.U8((byte)Mathf.Clamp(s.pellets, 0, 64)); w.F32(s.spreadDeg); w.F32(s.pelletDamage); w.F32(s.fullDamageRange); w.F32(s.range); w.F32(s.pelletImpulse);
        }

        static ShotgunItem.BlastSpec ReadSpec(NetReader r) => new ShotgunItem.BlastSpec
        {
            pellets = r.U8(), spreadDeg = Mathf.Clamp(r.F32(), 0, 30), pelletDamage = r.F32(), fullDamageRange = r.F32(),
            range = Mathf.Clamp(r.F32(), 0, 500), pelletImpulse = r.F32()
        };

        // ============================================================ host

        Peer PeerOf(NetActorPuppet a)
        {
            foreach (var p in peers.Values) foreach (var x in p.Own.Values) if (x == a) return p;
            return null;
        }

        /// <summary>The player's living astronaut as shown here, or null (dead, not spawned yet).</summary>
        static NetActorPuppet AliveOwn(Peer p)
        {
            foreach (var a in p.Own.Values) if (a.Go != null && !a.Dead) return a;
            return null;
        }

        bool IsDeadPeer(Peer p) => deadNames.Contains(p.Name);

        void OnHurt(ActorHealth h, float dmg)
        {
            if (role != Role.Host || !(h.Tag is NetActorPuppet a)) return;
            var p = PeerOf(a);
            if (p == null) return;
            w.Reset(); w.U8(NetProtocol.Hurt); w.F32(dmg);
            transport.Send(p.Id, w.Data, w.Length, NetDelivery.Reliable);
        }

        void OnDied(ActorHealth h, string cause)
        {
            if (role != Role.Host) return;
            if (h.Tag is NetActorPuppet a)
            {
                var p = PeerOf(a);
                if (p == null) return;
                // the body is the host's now: out of the player's own (an OwnDespawn won't take it away), to everyone
                int key = -1;
                foreach (var kv in p.Own) if (kv.Value == a) key = kv.Key;
                if (key >= 0) p.Own.Remove(key);
                bodies.Add(a);
                var e = actorsHost.EntryOf(a);
                if (e != null) { e.Owner = NetActorsHost.HostOwner; e.Dirty = true; }
                nextRefresh = 0;
                deadNames.Add(p.Name);
                p.Finger.Drop();
                if (p.Holds != null) ReleaseHeld(p, p.Holds, p.Holds.transform.position, p.Holds.transform.rotation, Vector3.zero, Vector3.zero);
                w.Reset(); w.U8(NetProtocol.Died); w.U16(worldSeq); w.Str(cause ?? "");
                transport.Send(p.Id, w.Data, w.Length, NetDelivery.Reliable);
                Debug.Log($"[Net] {p.Name} died ({cause}): their body is the host's now");
                Notice($"{p.Name} died");
                SimMenu.NetToast($"{p.Name.ToUpperInvariant()} DIED");
            }
            else if (h.GetComponent<AstronautController>() != null)
            {
                var e = actorsHost.EntryOf(h.GetComponent<Actor>());
                string who = actorsHost.LocalCount > 1 ? h.Name : PlayerName;
                Notice($"{who} died");
                if (e != null) { e.Dirty = true; nextRefresh = 0; }
            }
        }

        /// <summary>Host, with the snapshots: each limp client astronaut's ragdoll (the puppet here) back to its player.</summary>
        void HostLimpPoses(double t)
        {
            foreach (var p in peers.Values)
            {
                if (!p.Ready || p.WorldSeq != worldSeq) continue;
                foreach (var kv in p.Own)
                {
                    var a = kv.Value;
                    if (!a.Limp || a.Dead || a.Go == null) continue;
                    w.Reset(); w.U8(NetProtocol.LimpPose); w.U16(worldSeq); w.U16(kv.Key); w.F64(t);
                    if (!a.WriteBody(w) || w.Length > transport.MaxUnreliable) continue;
                    transport.Send(p.Id, w.Data, w.Length, NetDelivery.Unreliable);
                }
            }
        }

        /// <summary>The host's own astronaut fired (ShotgunItem): show it to everyone.</summary>
        public void HostShot(Actor shooter, Vector3 origin, Vector3 dir, int seed, ShotgunItem.BlastSpec spec)
        {
            if (role != Role.Host || !worldReady) return;
            var e = actorsHost.EntryOf(shooter);
            WriteShot(e != null ? e.Id : 0xFFFF, origin, dir, seed, spec);
            SendToReady(NetDelivery.Reliable);
        }

        void WriteShot(int shooterId, Vector3 origin, Vector3 dir, int seed, ShotgunItem.BlastSpec spec)
        {
            w.Reset(); w.U8(NetProtocol.Shot); w.U16(worldSeq); w.U16(shooterId); w.Vec3(origin); w.Vec3(dir); w.I32(seed);
            WriteSpec(w, spec);
        }

        void HostItemsRefresh()
        {
            itemsAdded.Clear(); itemsGone.Clear();
            itemsHost.Refresh(itemsAdded, itemsGone);
            foreach (int id in itemsGone) { NetActorsHost.WriteDespawn(w, worldSeq, id, NetProtocol.ItemDespawn); SendToReady(NetDelivery.Reliable); }
            foreach (var i in itemsAdded) { NetItemsHost.WriteSpawn(w, worldSeq, i); SendToReady(NetDelivery.Reliable); Debug.Log($"[Net] item #{i.Id}: {i.Label}"); }
        }

        void HostItemsCapture(double t)
        {
            itemsHost.Collect(itemsMoving, Time.unscaledTime);
            for (int i = 0; i < itemsMoving.Count; i += NetItemsHost.PerPacket)
            {
                NetItemsHost.WriteSnap(w, worldSeq, t, itemsMoving, i, Mathf.Min(NetItemsHost.PerPacket, itemsMoving.Count - i)); SendSnap();
            }
        }

        void SendItemsState(int peer)
        {
            HostItemsRefresh();
            foreach (var i in itemsHost.All)
                if (i.K != null) { NetItemsHost.WriteSpawn(w, worldSeq, i); transport.Send(peer, w.Data, w.Length, NetDelivery.Reliable); }
            foreach (var h in HammerItem.Spawned)
                if (h != null) { WriteHammerSpawn(h, ""); transport.Send(peer, w.Data, w.Length, NetDelivery.Reliable); }
        }

        /// <summary>A hammer was made here (the item menu): the clients make the same one (by name), then it syncs as a body.</summary>
        public void HostHammerSpawned(RockPickHammer h, string forWhom)
        {
            if (!IsHost || h == null) return;
            bodiesHost.Scan(RoverRoot);
            WriteHammerSpawn(h, forWhom);
            SendToReady(NetDelivery.Reliable);
        }

        void WriteHammerSpawn(RockPickHammer h, string forWhom)
        {
            w.Reset(); w.U8(NetProtocol.HammerSpawn); w.U16(worldSeq);
            w.Str(NetPaths.Of(h.transform)); w.Str(h.name); w.Vec3(h.transform.position); w.Rot(h.transform.rotation); w.Str(forWhom ?? "");
        }

        /// <summary>Host: messages about items, shots and the dead. True when handled.</summary>
        bool HostCombatReceive(Peer p, byte id)
        {
            bool dead = IsDeadPeer(p);
            switch (id)
            {
                case NetProtocol.OwnSpawn:
                    if (!dead) return false;
                    // died earlier in this world: no new astronaut
                    w.Reset(); w.U8(NetProtocol.Died); w.U16(worldSeq); w.Str("you died earlier in this world");
                    transport.Send(p.Id, w.Data, w.Length, NetDelivery.Reliable);
                    return true;
                case NetProtocol.DriveInput:
                case NetProtocol.Poke:
                case NetProtocol.PickupRequest:
                    return dead;                     // the dead don't touch anything
                case NetProtocol.Fire:
                {
                    if (r.U16() != worldSeq || dead) return true;
                    Vector3 origin = r.Vec3(), dir = r.Vec3().normalized; int seed = r.I32(); var spec = ReadSpec(r);
                    var a = AliveOwn(p);
                    if (a == null || (origin - a.Go.transform.position).sqrMagnitude > 9f) return true;     // a gun is in someone's hands
                    ShotgunItem.Report(origin, dir, spec);
                    string what = ShotgunItem.Blast(origin, dir, seed, spec, a.Go.transform, p.Name, true);
                    Debug.Log($"[Net] {p.Name} fired from {origin:F2}: {what}");
                    var e = actorsHost.EntryOf(a);
                    WriteShot(e != null ? e.Id : 0xFFFF, origin, dir, seed, spec);
                    SendToReady(NetDelivery.Reliable, p.Id);
                    return true;
                }
                case NetProtocol.Limp:
                {
                    if (r.U16() != worldSeq || dead) return true;
                    int own = r.U16(); bool on = r.U8() != 0; Vector3 v = r.Vec3();
                    if (!(v.sqrMagnitude < 400f)) v = Vector3.zero;          // NaN or silly: drop where it stands
                    if (p.Own.TryGetValue(own, out var a) && !a.Dead && a.Go != null)
                    {
                        a.SetLimp(on, v);
                        Debug.Log($"[Net] {p.Name} {(on ? $"went limp ({v.magnitude:0.0} m/s)" : "is getting up")}");
                    }
                    return true;
                }
                case NetProtocol.ItemTake:
                {
                    if (r.U16() != worldSeq) return true;
                    int iid = r.U16();
                    var k = itemsHost.Find(iid);
                    bool ok = !dead && k != null && AliveOwn(p) != null;
                    if (ok) { Debug.Log($"[Net] {p.Name} took the {k.label} (#{iid})"); k.make = null; Object.Destroy(k.gameObject); }
                    w.Reset(); w.U8(NetProtocol.ItemGranted); w.U16(worldSeq); w.U16(iid); w.U8((byte)(ok ? 1 : 0));
                    transport.Send(p.Id, w.Data, w.Length, NetDelivery.Reliable);
                    if (ok) HostItemsRefresh();                  // the others stop seeing it now
                    return true;
                }
                case NetProtocol.ItemDropRequest:
                {
                    if (r.U16() != worldSeq) return true;
                    string label = r.Str();
                    var a = AliveOwn(p);
                    if (dead || a == null || System.Array.IndexOf(a.ItemLabels, label) >= 0) return true;
                    if (label == HammerItem.Label) HammerItem.SpawnFor(a.Go.transform, p.Name);
                    else if (ItemPickup.Kinds.ContainsKey(label)) { ShotgunItem.DropAt(a.Go.transform, p.Name, label); HostItemsRefresh(); }
                    return true;
                }
            }
            return false;
        }

        // ============================================================ client

        /// <summary>Our astronaut fired (ShotgunItem, after showing it here): the host runs it.</summary>
        public void SendFire(Vector3 origin, Vector3 dir, int seed, ShotgunItem.BlastSpec spec)
        {
            if (!IsClient || !clientReady || YouAreDead) return;
            w.Reset(); w.U8(NetProtocol.Fire); w.U16(clientSeq); w.Vec3(origin); w.Vec3(dir); w.I32(seed);
            WriteSpec(w, spec);
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
        }

        /// <summary>K on a client: our astronaut goes limp (the host makes the ragdoll and sends it back as
        /// <see cref="NetProtocol.LimpPose"/>) or gets up. False if the host doesn't know that astronaut yet.</summary>
        public bool SendLimp(Actor a, bool on, Vector3 velocity)
        {
            if (!IsClient || !clientReady || YouAreDead || hostPeer < 0) return false;
            var e = ownActors.EntryOf(a);
            if (e == null || e.Layout == 0) return false;          // not sent to the host yet
            w.Reset(); w.U8(NetProtocol.Limp); w.U16(clientSeq); w.U16(e.Id); w.U8((byte)(on ? 1 : 0)); w.Vec3(velocity);
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
            limpPoseT = double.NegativeInfinity;
            return true;
        }
        double limpPoseT = double.NegativeInfinity;
        Vector3[] limpPos = new Vector3[0]; Quaternion[] limpRot = new Quaternion[0];

        /// <summary>The command device's code on a client: the host drops the thing (everyone sees the same one).</summary>
        public void RequestItemDrop(string label)
        {
            if (!IsClient || !clientReady || YouAreDead) return;
            w.Reset(); w.U8(NetProtocol.ItemDropRequest); w.U16(clientSeq); w.Str(label);
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
        }

        /// <summary>E on a copy of a host's runtime item: ask for it.</summary>
        bool RequestItem(ItemPickup k)
        {
            if (k.NetId == 0) return false;
            var me = OwnAstronaut as AstronautController;
            if (me == null || YouAreDead) return true;
            if (me.Hotbar != null && me.Hotbar.items.Count >= ActorHotbar.Slots) { SimMenu.Notify("HOTBAR FULL"); return true; }
            w.Reset(); w.U8(NetProtocol.ItemTake); w.U16(clientSeq); w.U16(k.NetId);
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
            return true;
        }

        /// <summary>Client: the host's items, shots and our health. True when handled.</summary>
        bool ClientCombatReceive(byte id)
        {
            switch (id)
            {
                case NetProtocol.ItemSpawn:
                {
                    if (r.U16() != clientSeq) return true;
                    int iid = r.U16(); string label = r.Str(); var p = r.Vec3(); var q = r.Rot();
                    itemsClient.Spawn(iid, label, p, q);
                    return true;
                }
                case NetProtocol.ItemDespawn: if (r.U16() == clientSeq) itemsClient.Despawn(r.U16()); return true;
                case NetProtocol.HammerSpawn:
                {
                    if (r.U16() != clientSeq) return true;
                    string path = r.Str(), name = r.Str(); var p = r.Vec3(); var q = r.Rot(); string forWhom = r.Str();
                    var t = NetPaths.Find(path);
                    var h = t != null ? t.GetComponent<RockPickHammer>() : HammerItem.Make(name, p, q);
                    bodiesClient.Scan(RoverRoot);
                    Debug.Log($"[Net] hammer '{name}' {(t != null ? "known" : "made")}{(forWhom != "" ? " for " + forWhom : "")}");
                    // ours (asked for from the item menu): pick it up as soon as it is here
                    if (forWhom == PlayerName && !YouAreDead && h != null && h.TryGetComponent(out ItemPickup k)) RequestPickup(k);
                    return true;
                }
                case NetProtocol.ItemSnap:
                {
                    if (r.U16() != clientSeq) return true;
                    double t = r.F64(); clock.Sample(t);
                    int n = r.U8();
                    for (int i = 0; i < n; i++) { int iid = r.U16(); var p = r.Vec3(); var q = r.Rot(); itemsClient.Receive(iid, t, p, q); }
                    return true;
                }
                case NetProtocol.ItemGranted:
                {
                    if (r.U16() != clientSeq) return true;
                    int iid = r.U16(); bool ok = r.U8() != 0;
                    var k = itemsClient.Find(iid);
                    var me = OwnAstronaut as AstronautController;
                    if (!ok || k == null || me == null) { SimMenu.Notify("SOMEONE ELSE HAS IT"); return true; }
                    itemsClient.Forget(iid);
                    k.PickUp(me);
                    Debug.Log($"[Net] picked up the {k.label} (#{iid})");
                    return true;
                }
                case NetProtocol.Shot:
                {
                    if (r.U16() != clientSeq) return true;
                    int sid = r.U16(); Vector3 origin = r.Vec3(), dir = r.Vec3(); int seed = r.I32(); var spec = ReadSpec(r);
                    Transform shooter = puppets.TryGetValue(sid, out var sp) && sp.Go != null ? sp.Go.transform : null;
                    ShotgunItem.Report(origin, dir, spec);
                    ShotgunItem.Blast(origin, dir, seed, spec, shooter, sp != null ? sp.Name : "", false);
                    return true;
                }
                case NetProtocol.LimpPose:
                {
                    if (r.U16() != clientSeq) return true;
                    int own = r.U16(); double t = r.F64();
                    if (t <= limpPoseT) return true;                     // an older one, late
                    NetActorsHost.Entry e = null;
                    foreach (var x in ownActors.Entries) if (x.Id == own) e = x;
                    if (e == null || !(e.Actor is AstronautController ac) || ac.LimpNow != AstronautController.LimpState.Limp) return true;
                    limpPoseT = t;
                    Vector3 rp = r.Vec3(); Quaternion rq = r.Rot(); Vector3 sp = r.SmallVec3(); Quaternion sq = r.Rot();
                    if (r.Bool()) { r.SmallVec3(); r.Rot(); }
                    if (r.U8() != 255) { r.I32(); r.SmallVec3(); r.Rot(); }
                    int n = r.U8();
                    if (n != e.Bones.Length) return true;                // a new look on the way: its bone list differs
                    if (limpPos.Length < n) { limpPos = new Vector3[n]; limpRot = new Quaternion[n]; }
                    for (int i = 0; i < n; i++) { limpPos[i] = r.SmallVec3(); limpRot[i] = r.Rot(); }
                    ac.NetLimpPose(rp, rq, sp, sq, e.Bones, limpPos, limpRot, n);
                    return true;
                }
                case NetProtocol.Hurt:
                {
                    float dmg = r.F32();
                    SimMenu.HurtFlash(dmg);
                    return true;
                }
                case NetProtocol.Died:
                {
                    if (r.U16() != clientSeq) return true;
                    string cause = r.Str();
                    ClientDied(cause);
                    return true;
                }
            }
            return false;
        }

        /// <summary>Client: the head bone of our body (the host's puppet of it, dead, posed), or null until it is here.</summary>
        Transform OwnBodyHead()
        {
            foreach (var p in puppets.Values)
                if (p.Dead && p.Shown && p.Go != null && p.Name == PlayerName)
                    foreach (var t in p.Go.GetComponentsInChildren<Transform>()) if (t.name == "Head") return t;
            return null;
        }

        void ClientDied(string cause)
        {
            if (YouAreDead) return;
            YouAreDead = true;
            var own = OwnAstronaut;
            OwnAstronaut = null;
            bool view = false;
            if (own != null)
            {
                bool controlled = own.IsControlled;
                if (controlled) own.Release();
                // our view stays in the eyes: on the host's body (it comes as an astronaut of its own a moment later) as it falls
                if (controlled && SimMenu.Instance != null && own is AstronautController ac && ac.HeadBone != null)
                {
                    SimMenu.Instance.StartDeathView(ac.Look, ac.HeadBone, OwnBodyHead);
                    view = true;
                }
                Destroy(own.gameObject);                 // the host's ragdoll is our body now
            }
            Debug.Log($"[Net] you died: {cause}");
            if (!view) { SimMenu.NetToast("YOU DIED"); if (SimMenu.Instance != null) SimMenu.Instance.NetSpectate(); }
        }
    }
}
