using System;
using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// Phase 3 of <see cref="NetSession"/> (see <c>claude/multiplayer.md</c>): the world itself. The host sends its soil (tiles),
    /// prop parts and other bodies, moved stones, parts that broke off the rover and its sounds; footprints travel as events;
    /// clients press and turn props through the host's finger, borrow the hammer, and drive the rover if the host allows it.
    /// </summary>
    public partial class NetSession
    {
        // ------------------------------------------------------------ settings

        /// <summary>Host: joined players may drive the rover with the arrow keys. Off unless the host allows it (Esc > NETWORK,
        /// <c>--net-allow-drive</c>): by default a player who joins only controls their astronaut.</summary>
        public static bool PlayersMayDrive = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-allow-drive") >= 0;
        /// <summary>Client: the host lets players drive.</summary>
        public bool HostLetsDrive { get; private set; }
        int sentSettings = -1;

        sealed partial class Peer
        {
            public readonly PropPoke.Finger Finger = new PropPoke.Finger();
            public RockPickHammer Holds;
            public float DriveFwd, DriveTurn, DriveAt = -10;
            public bool DriveFast;
        }

        // ------------------------------------------------------------ host state

        readonly NetBodiesHost bodiesHost = new NetBodiesHost();
        readonly NetStonesHost stonesHost = new NetStonesHost();
        readonly NetSoilHost soilHost = new NetSoilHost();
        readonly NetSoundHost soundHost = new NetSoundHost();
        readonly List<NetBodiesHost.B> bodyOut = new List<NetBodiesHost.B>(), bodyFlip = new List<NetBodiesHost.B>();
        readonly List<NetSoundHost.E> soundAdded = new List<NetSoundHost.E>();
        readonly List<int> soundGone = new List<int>();
        readonly List<(long cell, int index, Vector3 p, Quaternion r)> stoneList = new List<(long, int, Vector3, Quaternion)>();
        float nextBodyScan, nextSoundRefresh, nextSoundSnap;
        bool remoteDriving;
        string remoteDriver;
        StoneField stoneField;
        Transform RoverRoot => role == Role.Host ? (roverHost.Root != null ? roverHost.Root.transform : null)
                                                 : (rover.Root != null ? rover.Root.transform : null);
        public int BodiesTracked => role == Role.Host ? bodiesHost.Count : bodiesClient.Count;
        public int SoilTilesSent => soilHost.Sent;
        public long SoilBytesSent => soilHost.BytesSent;
        public int SoundsShared => role == Role.Host ? soundHost.Entries.Count : soundClient.Playing;
        public int DebrisShown => role == Role.Host ? roverHost.Debris.Count : rover.DebrisCount;

        // ------------------------------------------------------------ client state

        readonly NetBodiesClient bodiesClient = new NetBodiesClient();
        readonly NetStonesClient stonesClient = new NetStonesClient();
        readonly NetSoundClient soundClient = new NetSoundClient();
        float nextDriveSend; int driveZeros; bool driveWarned, lastDriveActive;
        public int BodiesUnknown => bodiesClient.Unknown;
        /// <summary>Client: stones the host has moved that we were told about (patch key, index): tests.</summary>
        public IEnumerable<(long cell, int index)> StonesHeardOf => stonesClient.Keys;
        /// <summary>Host: prints clients made (pressed into our soil). Client: other people's prints pressed into ours.</summary>
        public int PrintsIn { get; private set; }
        /// <summary>Client: copies of the host's sounds that are making a sound now.</summary>
        public int SoundsAudible => soundClient.Audible;

        // ============================================================ both

        void WorldReset()
        {
            bodiesHost.Clear(); stonesHost.Clear(); soilHost.Clear(); soundHost.Clear(); roverHost.ClearDebris();
            bodiesClient.Clear(); stonesClient.Clear(); soundClient.Clear(); rover.ClearDebris(); NetSoilClient.Reset();
            SimFlake.Audio.Synth.RecordEvents = false;
            CombatReset();
            stoneField = null; remoteDriving = false; sentSettings = -1;
            foreach (var p in peers.Values) { p.Finger.Drop(); p.Holds = null; }
        }

        /// <summary>A print by an astronaut of this machine: to everyone else.</summary>
        void OnStamped(Footprints f, Vector3 c, Vector3 fwd, float pressure, float load, float heel)
        {
            if (transport == null) return;
            var actor = f.GetComponent<Actor>();
            if (actor == null) return;
            if (role == Role.Host && worldReady)
            {
                var e = actorsHost.EntryOf(actor);
                if (e == null) return;
                WritePrint(NetProtocol.Print, worldSeq, e.Id, c, fwd, pressure, load, heel);
                SendToReady(NetDelivery.Reliable);
            }
            else if (role == Role.Client && clientReady)
            {
                var e = ownActors.EntryOf(actor);
                if (e == null) return;
                WritePrint(NetProtocol.OwnPrint, clientSeq, e.Id, c, fwd, pressure, load, heel);
                transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
            }
        }

        void WritePrint(byte msg, int seq, int id, Vector3 c, Vector3 fwd, float pressure, float load, float heel)
        {
            w.Reset();
            w.U8(msg); w.U16(seq); w.U16(id); w.Vec3(c); w.F32(fwd.x); w.F32(fwd.z); w.F32(pressure); w.F32(load); w.F32(heel);
        }

        static void ReadPrint(NetReader r, out Vector3 c, out Vector3 fwd, out float pressure, out float load, out float heel)
        {
            c = r.Vec3(); fwd = new Vector3(r.F32(), 0, r.F32()); pressure = r.F32(); load = r.F32(); heel = r.F32();
        }

        // ============================================================ host

        void HostWorldReady()
        {
            bodiesHost.Scan(RoverRoot);
            soilHost.Hook();
            stoneField = FindObjectOfType<StoneField>();
            SimFlake.Audio.Synth.RecordEvents = true;
            Debug.Log($"[Net] world sync: {bodiesHost.Count} bodies, soil {(soilHost.Cell > 0 ? $"{soilHost.Cell * 100:0.##} cm cells" : "off")}, stones {(stoneField != null ? "on" : "none")}");
        }

        int SettingsCode => (PlayersMayDrive ? 1 : 0) | (SoilWorld.Instance != null ? (int)SoilWorld.Instance.quality : 0) << 1;

        void WriteSettings()
        {
            w.Reset();
            w.U8(NetProtocol.Settings); w.U8((byte)(PlayersMayDrive ? 1 : 0));
            w.U8((byte)(SoilWorld.Instance != null ? (int)SoilWorld.Instance.quality : 255));
        }

        /// <summary>Twice a second with the rest of HostRefresh: settings, debris, new bodies and sounds.</summary>
        void HostWorldRefresh()
        {
            if (SettingsCode != sentSettings) { sentSettings = SettingsCode; WriteSettings(); SendToReady(NetDelivery.Reliable); }
            roverHost.RefreshDebris();
            SendDebrisChanges(-1);
            HostItemsRefresh();
            if (Time.unscaledTime > nextBodyScan) { nextBodyScan = Time.unscaledTime + 2f; bodiesHost.Scan(RoverRoot); if (stoneField == null) stoneField = FindObjectOfType<StoneField>(); }
            if (Time.unscaledTime > nextSoundRefresh)
            {
                nextSoundRefresh = Time.unscaledTime + 1f;
                soundAdded.Clear(); soundGone.Clear();
                soundHost.Refresh(soundAdded, soundGone);
                foreach (int id in soundGone) { NetActorsHost.WriteDespawn(w, worldSeq, id, NetProtocol.SoundDespawn); SendToReady(NetDelivery.Reliable); }
                foreach (var e in soundAdded) { NetSoundHost.WriteSpawn(w, worldSeq, e, RoverRoot); SendToReady(NetDelivery.Reliable); }
            }
        }

        void SendDebrisChanges(int onlyPeer)
        {
            foreach (var (id, path, _) in roverHost.DebrisAdded)
            {
                NetRoverHost.WriteDebris(w, worldSeq, id, path);
                if (onlyPeer < 0) SendToReady(NetDelivery.Reliable);
                Debug.Log($"[Net] debris #{id}: {path}");
            }
            roverHost.DebrisAdded.Clear();
            foreach (int id in roverHost.DebrisGone) { NetActorsHost.WriteDespawn(w, worldSeq, id, NetProtocol.DebrisGone); SendToReady(NetDelivery.Reliable); }
            roverHost.DebrisGone.Clear();
        }

        /// <summary>A client came into the world: everything that isn't as the world was made.</summary>
        void SendWorldState(int peer)
        {
            void Send() => transport.Send(peer, w.Data, w.Length, NetDelivery.Reliable);
            WriteSettings(); Send();
            int tiles = 0;
            foreach (var _ in soilHost.WriteAll(w, worldSeq)) { Send(); tiles++; }
            SendDebrisChanges(-1);
            foreach (var (id, path, _) in roverHost.Debris) { NetRoverHost.WriteDebris(w, worldSeq, id, path); Send(); }
            double now = NetClock.PhysicsNow;
            bodiesHost.Moved(bodyOut);
            for (int i = 0; i < bodyOut.Count; i += NetBodiesHost.PerPacket)
            {
                NetBodiesHost.Write(w, worldSeq, now, bodyOut, i, Mathf.Min(NetBodiesHost.PerPacket, bodyOut.Count - i)); Send();
            }
            foreach (var b in bodyOut) if (!b.Active) { w.Reset(); w.U8(NetProtocol.BodyActive); w.U16(worldSeq); w.U32(b.Id); w.U8(0); Send(); }
            int stones = 0;
            if (stoneField != null)
            {
                stoneField.NetMovedStones(stoneList);
                for (int i = 0; i < stoneList.Count; i += NetStonesHost.PerPacket)
                {
                    NetStonesHost.Write(w, worldSeq, now, stoneList, i, Mathf.Min(NetStonesHost.PerPacket, stoneList.Count - i)); Send();
                }
                stones = stoneList.Count;
            }
            foreach (var e in soundHost.Entries) { NetSoundHost.WriteSpawn(w, worldSeq, e, RoverRoot); Send(); }
            SendItemsState(peer);
            Debug.Log($"[Net] world state to {(peers.TryGetValue(peer, out var p) ? p.Name : "?")}: {tiles} soil tiles, {bodyOut.Count} moved bodies, " +
                      $"{stones} moved stones, {roverHost.Debris.Count} debris, {soundHost.Entries.Count} sounds");
        }

        /// <summary>In LateCapture, with the poses: bodies, stones, debris (30 Hz), sounds (15 Hz).</summary>
        void HostWorldCapture(double t, double tp)
        {
            float now = Time.unscaledTime;
            bodiesHost.Collect(bodyOut, bodyFlip, now);
            for (int i = 0; i < bodyOut.Count; i += NetBodiesHost.PerPacket)
            {
                NetBodiesHost.Write(w, worldSeq, tp, bodyOut, i, Mathf.Min(NetBodiesHost.PerPacket, bodyOut.Count - i)); SendSnap();
            }
            foreach (var b in bodyFlip) { w.Reset(); w.U8(NetProtocol.BodyActive); w.U16(worldSeq); w.U32(b.Id); w.U8((byte)(b.Active ? 1 : 0)); SendToReady(NetDelivery.Reliable); }
            stonesHost.Collect(stoneField, now);
            var st = stonesHost.Out;
            for (int i = 0; i < st.Count; i += NetStonesHost.PerPacket)
            {
                NetStonesHost.Write(w, worldSeq, tp, st, i, Mathf.Min(NetStonesHost.PerPacket, st.Count - i)); SendSnap();
            }
            for (int i = 0; i < roverHost.Debris.Count;) { i = roverHost.WriteDebrisSnap(w, worldSeq, tp, i); SendSnap(); }
            HostItemsCapture(tp);
            if (now >= nextSoundSnap)
            {
                nextSoundSnap = Mathf.Max(nextSoundSnap + 1f / NetSoundHost.Hz, now - 1f / NetSoundHost.Hz);
                foreach (var e in soundHost.Entries)
                    if (e.Em != null && NetSoundHost.WriteSnap(w, worldSeq, t, e, now)) SendSnap();
            }
        }

        /// <summary>Every frame: soil tiles due, players' driving, the hammers clients carry.</summary>
        void HostWorldUpdate()
        {
            if (!worldReady) return;
            soilHost.Hook();
            foreach (var t in soilHost.Due(Time.unscaledTime)) if (soilHost.WriteChange(w, worldSeq, t)) SendToReady(NetDelivery.Reliable);
            HostDrive();
            foreach (var p in peers.Values)
            {
                var h = p.Holds;
                if (h == null) continue;
                NetActorPuppet a = null;
                foreach (var x in p.Own.Values) { a = x; break; }
                // in the hand when the client holds an item its prefab doesn't have (the hammer is the one it can borrow), else put away
                bool inHand = a != null && a.HeldPose(out var hp, out var hr, out bool prefabItem) && !prefabItem;
                if (h.gameObject.activeSelf != inHand) h.gameObject.SetActive(inHand);
                if (!inHand) continue;
                a.HeldPose(out hp, out hr, out _);
                h.transform.SetPositionAndRotation(hp, hr);
                if (h.Body != null) { h.Body.position = hp; h.Body.rotation = hr; }
            }
        }

        void HostDrive()
        {
            Peer driver = null;
            if (PlayersMayDrive)
                foreach (var p in peers.Values)
                    if (Time.unscaledTime - p.DriveAt < 0.3f && (p.DriveFwd != 0 || p.DriveTurn != 0) && (driver == null || p.DriveAt > driver.DriveAt)) driver = p;
            if (driver == null)
            {
                if (remoteDriving) { DriveRover(0, 0, false); remoteDriving = false; remoteDriver = null; }
                return;
            }
            if (remoteDriver != driver.Name) { remoteDriver = driver.Name; SimMenu.NetToast($"{driver.Name.ToUpperInvariant()} IS DRIVING"); Debug.Log($"[Net] {driver.Name} is driving"); }
            remoteDriving = true;
            DriveRover(driver.DriveFwd, driver.DriveTurn, driver.DriveFast);
        }

        void DriveRover(float fwd, float turn, bool fast)
        {
            var root = roverHost.Root;
            var mc = root != null ? root.GetComponentInChildren<MotorController>() : null;
            if (mc == null) return;
            var menu = SimMenu.Instance;
            float speed = menu != null ? menu.keyboardSpeed : 1.0f, rate = menu != null ? menu.keyboardTurnRate : 1.2f, boost = fast ? 2f : 1f;
            var twist = new geometry_msgs.msg.Twist();
            twist.linear.x = fwd * speed * boost;
            twist.angular.z = turn * rate * boost;
            mc.CmdVelCallback(twist);
        }

        void FixedUpdate()
        {
            if (role != Role.Host) return;
            foreach (var p in peers.Values) p.Finger.Step();
        }

        /// <summary>The player left or the world changed: let go of props, put the hammer down where it is.</summary>
        void DropPeerWorld(Peer p)
        {
            p.Finger.Drop();
            if (p.Holds != null) { ReleaseHeld(p, p.Holds, p.Holds.transform.position, p.Holds.transform.rotation, Vector3.zero, Vector3.zero); }
        }

        void ReleaseHeld(Peer p, RockPickHammer h, Vector3 pos, Quaternion rot, Vector3 vel, Vector3 spin)
        {
            p.Holds = null;
            if (h == null) return;
            h.gameObject.SetActive(true);
            h.transform.SetPositionAndRotation(pos, rot);
            if (h.Body != null) { h.Body.position = pos; h.Body.rotation = rot; }
            h.SetHeld(false);
            Physics.SyncTransforms();
            if (h.Body != null) { h.Body.velocity = vel; h.Body.angularVelocity = spin; }
            HammerItem.MakePickable(h);
            Debug.Log($"[Net] {p.Name} let go of the hammer at {pos:F2} ({vel.magnitude:0.0} m/s)");
        }

        bool HostWorldReceive(Peer p, byte id)
        {
            if (HostCombatReceive(p, id)) return true;
            switch (id)
            {
                case NetProtocol.OwnPrint:
                {
                    if (r.U16() != worldSeq) return true;
                    int own = r.U16();
                    ReadPrint(r, out var c, out var fwd, out float pressure, out float load, out float heel);
                    if (!p.Own.TryGetValue(own, out var a)) return true;
                    if (a.Footprints != null) { a.Footprints.RemotePlant(c, fwd, pressure, load, heel); PrintsIn++; }      // our soil and our ears
                    var e = actorsHost.EntryOf(a);
                    if (e != null) { WritePrint(NetProtocol.Print, worldSeq, e.Id, c, fwd, pressure, load, heel); SendToReady(NetDelivery.Reliable, p.Id); }
                    return true;
                }
                case NetProtocol.Poke:
                {
                    if (r.U16() != worldSeq) return true;
                    int kind = r.U8();
                    if (kind == 1) { p.Finger.Release(); return true; }
                    var t = NetPaths.Find(r.Str());
                    if (kind == 0)
                    {
                        bool pull = r.U8() != 0;
                        var target = t != null ? t.GetComponent<IPressable>() : null;
                        if (target != null) p.Finger.Press(target, pull);
                    }
                    else
                    {
                        float sign = r.F32(), seconds = Mathf.Clamp(r.F32(), 0, 2f);
                        var target = t != null ? t.GetComponent<ITurnable>() : null;
                        if (target != null) p.Finger.TurnFor(target, sign, seconds);
                    }
                    return true;
                }
                case NetProtocol.PickupRequest:
                {
                    if (r.U16() != worldSeq) return true;
                    string path = r.Str();
                    var t = NetPaths.Find(path);
                    var h = t != null ? t.GetComponent<RockPickHammer>() : null;
                    var k = h != null ? h.GetComponent<ItemPickup>() : null;
                    bool ok = h != null && !h.Held && p.Holds == null && k != null && k.enabled && k.make != null;
                    if (ok)
                    {
                        h.SetHeld(true);
                        k.enabled = false;
                        p.Holds = h;
                        Debug.Log($"[Net] {p.Name} picked up the hammer");
                    }
                    w.Reset(); w.U8(NetProtocol.PickupAnswer); w.U16(worldSeq); w.Str(path); w.U8((byte)(ok ? 1 : 0));
                    transport.Send(p.Id, w.Data, w.Length, NetDelivery.Reliable);
                    return true;
                }
                case NetProtocol.HammerRelease:
                {
                    if (r.U16() != worldSeq) return true;
                    var t = NetPaths.Find(r.Str());
                    var pos = r.Vec3(); var rot = r.Rot(); var vel = r.Vec3(); var spin = r.Vec3(); r.U8();
                    var h = t != null ? t.GetComponent<RockPickHammer>() : null;
                    if (h != null && p.Holds == h) ReleaseHeld(p, h, pos, rot, vel, spin);
                    return true;
                }
                case NetProtocol.DriveInput:
                {
                    p.DriveFwd = (sbyte)r.U8() / 100f; p.DriveTurn = (sbyte)r.U8() / 100f; p.DriveFast = r.U8() != 0;
                    p.DriveAt = Time.unscaledTime;
                    return true;
                }
            }
            return false;
        }

        // ============================================================ client

        void ClientWorldReady()
        {
            bodiesClient.Scan(RoverRoot);
            Debug.Log($"[Net] world sync: {bodiesClient.Count} bodies here");
        }

        void ClientWorldUpdate(double rt)
        {
            rover.ApplyDebris(rt);
            bodiesClient.Apply(rt);
            stonesClient.Apply(stoneField != null ? stoneField : (stoneField = FindObjectOfType<StoneField>()), rt);
            soundClient.Apply(rt);
            itemsClient.Apply(rt);
        }

        bool ClientWorldReceive(byte id)
        {
            switch (id)
            {
                case NetProtocol.Settings:
                {
                    HostLetsDrive = r.U8() != 0;
                    int q = r.U8();
                    var soil = SoilWorld.Instance;
                    if (q < 5 && soil != null && (int)soil.quality != q) { soil.SetQuality((SoilQuality)q); NetSoilClient.Reset(); Debug.Log($"[Net] soil quality {soil.quality} (the host's)"); }
                    return true;
                }
            }
            if (!clientReady) return false;
            if (ClientCombatReceive(id)) return true;
            switch (id)
            {
                case NetProtocol.SoilTile: if (r.U16() == clientSeq) NetSoilClient.Read(r); return true;
                case NetProtocol.Debris:
                {
                    if (r.U16() != clientSeq) return true;
                    int did = r.U16(); string path = r.Str();
                    rover.AddDebris(did, path);
                    return true;
                }
                case NetProtocol.DebrisGone:
                {
                    if (r.U16() != clientSeq) return true;
                    rover.RemoveDebris(r.U16());
                    if (!swapping) rover.Resolve();       // the part is back on: map it again
                    return true;
                }
                case NetProtocol.DebrisSnap:
                {
                    if (r.U16() != clientSeq) return true;
                    double t = r.F64(); clock.Sample(t);
                    rover.ReadDebrisSnap(r, t);
                    return true;
                }
                case NetProtocol.BodySnap:
                {
                    if (r.U16() != clientSeq) return true;
                    double t = r.F64(); clock.Sample(t);
                    int n = r.U8();
                    for (int i = 0; i < n; i++) { uint bid = r.U32(); var p = r.Vec3(); var q = r.Rot(); bodiesClient.Receive(bid, t, p, q, RoverRoot); }
                    return true;
                }
                case NetProtocol.BodyActive:
                {
                    if (r.U16() != clientSeq) return true;
                    uint bid = r.U32(); bodiesClient.SetActive(bid, r.U8() != 0);
                    return true;
                }
                case NetProtocol.StoneSnap:
                {
                    if (r.U16() != clientSeq) return true;
                    double t = r.F64(); clock.Sample(t);
                    int n = r.U8();
                    for (int i = 0; i < n; i++)
                    {
                        long cell = (long)(uint)r.I32() | (long)r.I32() << 32;
                        int idx = r.U16(); var p = r.Vec3(); var q = r.Rot();
                        stonesClient.Receive(cell, idx, t, p, q);
                    }
                    return true;
                }
                case NetProtocol.SoundSpawn: if (r.U16() == clientSeq) soundClient.Spawn(r, RoverRoot); return true;
                case NetProtocol.SoundDespawn: if (r.U16() == clientSeq) soundClient.Despawn(r.U16()); return true;
                case NetProtocol.SoundSnap: if (r.U16() == clientSeq) soundClient.Snap(r, 0); return true;
                case NetProtocol.Print:
                {
                    if (r.U16() != clientSeq) return true;
                    int aid = r.U16();
                    ReadPrint(r, out var c, out var fwd, out float pressure, out float load, out float heel);
                    if (puppets.TryGetValue(aid, out var a) && a.Footprints != null) { a.Footprints.RemotePlant(c, fwd, pressure, load, heel); PrintsIn++; }
                    return true;
                }
                case NetProtocol.PickupAnswer:
                {
                    if (r.U16() != clientSeq) return true;
                    string path = r.Str(); bool ok = r.U8() != 0;
                    ClientPickupAnswer(path, ok);
                    return true;
                }
            }
            return false;
        }

        // ------------------------------------------------------------ client requests (props, hammer, driving)

        string PathOf(object component) => component is Component c && c != null ? NetPaths.Of(c.transform) : null;

        /// <summary>Press (or pull) a prop: the host's finger does it.</summary>
        public void Poke(IPressable p, bool pull)
        {
            string path = PathOf(p);
            if (!IsClient || !clientReady || path == null || YouAreDead) return;
            w.Reset(); w.U8(NetProtocol.Poke); w.U16(clientSeq); w.U8(0); w.Str(path); w.U8((byte)(pull ? 1 : 0));
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
        }

        public void PokeRelease()
        {
            if (!IsClient || !clientReady) return;
            w.Reset(); w.U8(NetProtocol.Poke); w.U16(clientSeq); w.U8(1);
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
        }

        public void PokeTurn(ITurnable t, float sign, float seconds)
        {
            string path = PathOf(t);
            if (!IsClient || !clientReady || path == null || YouAreDead) return;
            w.Reset(); w.U8(NetProtocol.Poke); w.U16(clientSeq); w.U8(2); w.Str(path); w.F32(sign); w.F32(seconds);
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
        }

        /// <summary>E on something lying in the world: the hammer is asked for (the host hands it over if nobody has it); other
        /// things (dropped at run time on the host) can't be picked up by a client.</summary>
        public void RequestPickup(ItemPickup k)
        {
            if (k == null || !clientReady) return;
            if (RequestItem(k)) return;                         // a runtime item (the shotgun): by its id
            var h = k.GetComponent<RockPickHammer>();
            if (h == null) { SimMenu.Notify("ONLY THE HOST CAN PICK THAT UP"); return; }
            w.Reset(); w.U8(NetProtocol.PickupRequest); w.U16(clientSeq); w.Str(NetPaths.Of(h.transform));
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
        }

        void ClientPickupAnswer(string path, bool ok)
        {
            var t = NetPaths.Find(path);
            var h = t != null ? t.GetComponent<RockPickHammer>() : null;
            if (!ok || h == null) { SimMenu.Notify("SOMEONE ELSE HAS IT"); return; }
            var k = h.GetComponent<ItemPickup>();
            var me = OwnAstronaut as AstronautController;
            var item = k != null && me != null ? k.PickUp(me) : null;
            if (item == null)
            {
                // couldn't take it after all (hotbar full): give it back where it is
                ReleaseHammer(h, h.transform.position, h.transform.rotation, Vector3.zero, Vector3.zero, false);
                return;
            }
            bodiesClient.Mine.Add(h.transform);
        }

        /// <summary>The hammer this client carried is put down or thrown (HammerItem): the host simulates it from here.</summary>
        public void ReleaseHammer(RockPickHammer h, Vector3 pos, Quaternion rot, Vector3 vel, Vector3 spin, bool thrown)
        {
            if (h == null || !IsClient) return;
            bodiesClient.Mine.Remove(h.transform);
            if (!clientReady) return;
            w.Reset(); w.U8(NetProtocol.HammerRelease); w.U16(clientSeq); w.Str(NetPaths.Of(h.transform));
            w.Vec3(pos); w.Rot(rot); w.Vec3(vel); w.Vec3(spin); w.U8((byte)(thrown ? 1 : 0));
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
        }

        /// <summary>Arrow keys on a client (SimMenu.KeyboardDrive): sent to the host 20 times a second while held (it drives
        /// only if it lets players drive), then a few stops.</summary>
        public void ClientDrive(float fwd, float turn, bool fast)
        {
            if (!clientReady || transport == null || YouAreDead) return;
            bool active = fwd != 0 || turn != 0;
            if (active && !HostLetsDrive)
            {
                if (!driveWarned) SimMenu.NetToast("THE HOST HASN'T LET PLAYERS DRIVE (ESC > NETWORK ON THE HOST)");
                driveWarned = true;
                return;
            }
            if (!active) driveWarned = false;
            if (active) driveZeros = 3;
            else if (driveZeros <= 0) return;
            if (Time.unscaledTime < nextDriveSend && active == lastDriveActive) return;
            nextDriveSend = Time.unscaledTime + 0.05f;
            lastDriveActive = active;
            if (!active) driveZeros--;
            w.Reset(); w.U8(NetProtocol.DriveInput);
            w.U8((byte)(sbyte)Mathf.RoundToInt(Mathf.Clamp(fwd, -1, 1) * 100)); w.U8((byte)(sbyte)Mathf.RoundToInt(Mathf.Clamp(turn, -1, 1) * 100));
            w.U8((byte)(fast ? 1 : 0));
            transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Unreliable);
        }
    }
}
