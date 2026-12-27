namespace SimFlake.Net
{
    /// <summary>
    /// Message ids and constants of the SimFlake multiplayer protocol (see <c>claude/multiplayer.md</c>). Every message starts
    /// with its id byte. Reliable messages: world, layouts, spawns, settings. Unreliable: pose snapshots, one per entity, each
    /// stamped with the host's clock so the client can interpolate. Bump <see cref="Version"/> on any change to a layout.
    /// </summary>
    public static class NetProtocol
    {
        public const int Version = 11;   // 7: Welcome carries the task (TaskSite); 8: the SERVICING task (an older client wouldn't know it); 9: Limp / LimpPose; 10: the arm's flex bodies (32 links with the arm, were 24); 11: the new sound engine's voices
        public const int DefaultPort = 9400;
        public const string HelloMagic = "SIMFLAKE";

        /// <summary>Pose snapshots per second (rover and each actor).</summary>
        public const float SnapshotHz = 30f;
        /// <summary>The client shows the world this far behind the newest snapshot (3 snapshots: rides out a lost packet).</summary>
        public const double InterpDelay = 0.1;

        // ---- reliable, host -> client
        /// <summary>world seq u16, scene name (empty: the host is on the title screen), rover kind i16, config u8,
        /// time of day u8, weather u8, host name, your peer id u16 (owner of your astronauts in ActorSpawn), soil quality u8</summary>
        public const byte Welcome = 1;
        /// <summary>world seq u16, layout id u16, kind i16, config u8, link count u16, link paths (relative to the rover root)</summary>
        public const byte RoverLayout = 3;
        /// <summary>time of day u8, weather u8</summary>
        public const byte Sky = 4;
        /// <summary>world seq u16, actor id u16, owner u16 (a client's peer id, 0xFFFF the host's own), flags u8 (1: dead, a body),
        /// layout u8, name, look JSON, bone count u8, bone names, hotbar item names ('|'-joined). Clients don't get spawns of
        /// their own living astronauts (a dead one's body is the host's: owner 0xFFFF).</summary>
        public const byte ActorSpawn = 5;
        /// <summary>world seq u16, actor id u16</summary>
        public const byte ActorDespawn = 6;
        /// <summary>count u8, then per player: name, role u8 (0 host, 1 client), round trip ms i16</summary>
        public const byte Players = 7;
        /// <summary>players may drive u8, soil quality u8 (the host's settings that matter to clients)</summary>
        public const byte Settings = 10;
        /// <summary>world seq u16, cell size f32, tile x i32, tile z i32, length i32, deflated (64 x 64 deformation int16 0.1 mm,
        /// then 64 x 64 disturbance u8)</summary>
        public const byte SoilTile = 11;
        /// <summary>world seq u16, debris id u16, path of the part in the rover it came off</summary>
        public const byte Debris = 12;
        /// <summary>world seq u16, debris id u16</summary>
        public const byte DebrisGone = 13;
        /// <summary>world seq u16, actor id u16, sole centre vec3, toe direction x f32, z f32, pressure f32 (Pa), load f32 (N),
        /// heel speed f32: a footprint (pressed into the soil, and heard)</summary>
        public const byte Print = 14;
        /// <summary>world seq u16, scene path, granted u8: the answer to PickupRequest</summary>
        public const byte PickupAnswer = 16;
        /// <summary>world seq u16, sound id u16, on the rover u8 (0 = path in the rover, 1 = scene path), parent path, local
        /// position vec3, then the voices: tones (count u8; part u8, jitter f32, flutter f32), bands (count; part, freq, q),
        /// rings (count; part, pulse jitter f32, modes u8, freq / decay / gain f32 each)</summary>
        public const byte SoundSpawn = 17;
        /// <summary>world seq u16, sound id u16</summary>
        public const byte SoundDespawn = 18;
        /// <summary>world seq u16, body id u32, active u8 (a carried hammer put away)</summary>
        public const byte BodyActive = 19;

        /// <summary>kind u8 (bit 0: a notice from the host (joined, left, removed), else a player's line; bit 1: history, said
        /// before you joined: a joiner gets the last 20), name, text: a chat line for everyone (the sender's own comes back too)</summary>
        public const byte ChatLine = 27;

        // ---- phase 5: items made at run time, weapons, health (reliable, host -> client)
        /// <summary>world seq u16, item id u16, kind (ItemPickup label: "SHOTGUN"), position, rotation: a thing lying in the world</summary>
        public const byte ItemSpawn = 40;
        /// <summary>world seq u16, item id u16: taken (or gone)</summary>
        public const byte ItemDespawn = 41;
        /// <summary>world seq u16, item id u16, granted u8: the answer to ItemTake (granted: pick up your copy)</summary>
        public const byte ItemGranted = 42;
        /// <summary>world seq u16, shooter's actor id u16 (0xFFFF none), muzzle vec3, direction vec3, seed i32, then the blast
        /// (pellets u8, spread f32, pellet damage f32, full-damage range f32, range f32, impulse f32): someone fired; show it</summary>
        public const byte Shot = 43;
        /// <summary>damage f32: your astronaut was hit (health stays hidden: a flash)</summary>
        public const byte Hurt = 44;
        /// <summary>world seq u16, cause: your astronaut died (its body is the host's now). No respawn in this world.</summary>
        public const byte Died = 45;
        /// <summary>A hammer made at run time (the item menu): path, name, position, rotation, who asked for it (they pick it up).</summary>
        public const byte HammerSpawn = 47;

        // ---- reliable, client -> host
        /// <summary>world seq u16, item id u16: may I take it?</summary>
        public const byte ItemTake = 50;
        /// <summary>world seq u16, kind: drop one in front of me (the command device's code: "shotgun")</summary>
        public const byte ItemDropRequest = 51;
        /// <summary>world seq u16, then as Shot from the muzzle on (no shooter id): I fired; the host runs the pellets (damage)</summary>
        public const byte Fire = 52;
        /// <summary>world seq u16, the client's own actor id u16, limp u8 (1 = go limp, 0 = getting up), velocity vec3: K on a client.
        /// The host makes (or takes apart) the ragdoll of its puppet of that astronaut (physics is the host's)</summary>
        public const byte Limp = 53;
        /// <summary>text (at most <see cref="ChatMax"/> characters): a chat line; the host sends it to everyone as ChatLine</summary>
        public const byte Chat = 34;
        /// <summary>Both directions, unreliable, about once a second: unreliable messages I sent you before this one u32, the share
        /// of yours that reached me u8 (percent lost, 255 = not known yet). Link diagnostics (<c>NetSessionLink.cs</c>); older
        /// builds ignore it (unknown ids are skipped), so no version bump.</summary>
        public const byte LinkReport = 35;
        public const int ChatMax = 200;
        /// <summary>world seq u16: the client has loaded that world and wants its state</summary>
        public const byte Ready = 2;
        /// <summary>world seq u16, the client's own actor id u16, then as ActorSpawn from layout on: an astronaut the client plays</summary>
        public const byte OwnSpawn = 8;
        /// <summary>world seq u16, the client's own actor id u16: it is gone</summary>
        public const byte OwnDespawn = 9;
        /// <summary>as Print, with the client's own actor id: a print its astronaut made</summary>
        public const byte OwnPrint = 15;
        /// <summary>world seq u16, kind u8 (0 press, 1 let go, 2 turn), scene path of the IPressable / ITurnable, pull u8
        /// (press) or sign f32 + seconds f32 (turn): the host presses / turns it with its own finger</summary>
        public const byte Poke = 30;
        /// <summary>world seq u16, scene path of the thing (the hammer): may I pick it up?</summary>
        public const byte PickupRequest = 31;
        /// <summary>world seq u16, scene path, position vec3, rotation, velocity vec3, spin vec3, thrown u8: put down / thrown</summary>
        public const byte HammerRelease = 32;

        // ---- unreliable, host -> client
        /// <summary>world seq u16, layout id u16, host time f64, count u16, per link: position (3 x f32), rotation (4 x i16)</summary>
        public const byte RoverSnap = 20;
        /// <summary>world seq u16, actor id u16, layout u8, host time f64, root pos + rot (world), skeleton local pos + rot,
        /// has suit camera u8 (+ its pos + rot in the actor's frame), item slot u8 (255 = nothing in hand; else item state i32 +
        /// the item model's pos + rot in the actor's frame), bone count u8, per bone: local position (3 x i16 mm), local rotation (4 x i16)</summary>
        public const byte ActorSnap = 21;

        // ---- unreliable, client -> host
        /// <summary>as ActorSnap, with the client's own actor id and the client's clock: the pose of an astronaut it plays</summary>
        public const byte OwnSnap = 22;
        /// <summary>forward i8, turn i8 (-100..100), fast u8: arrow keys on the rover (only if the host lets players drive)</summary>
        public const byte DriveInput = 33;

        /// <summary>world seq u16, host time f64, count u8, per item: id u16, position, rotation</summary>
        public const byte ItemSnap = 46;
        /// <summary>world seq u16, the client's own actor id u16, host time f64, then as ActorSnap from the root on (no suit camera,
        /// nothing in hand): the host's ragdoll of a limp client's astronaut, to that client only (it poses its own astronaut by it)</summary>
        public const byte LimpPose = 48;

        // ---- unreliable, host -> client (world, phase 3)
        /// <summary>world seq u16, host time f64, count u8, per body: id u32 (hash of its scene path), position, rotation</summary>
        public const byte BodySnap = 23;
        /// <summary>world seq u16, host time f64, count u8, per stone: patch key (2 x i32), index u16, position, rotation</summary>
        public const byte StoneSnap = 24;
        /// <summary>world seq u16, host time f64, count u8, per piece: debris id u16, position, rotation</summary>
        public const byte DebrisSnap = 25;
        /// <summary>world seq u16, sound id u16, host time f64, value count u16, values (half: per tone freq, amp; per band freq,
        /// q, rms, mod depth, mod rate, low-pass; per ring rate, grain amp, pulse Hz, pulse amp), ring count u8, per ring:
        /// hits u8, (amp, delay) halves</summary>
        public const byte SoundSnap = 26;
    }
}
