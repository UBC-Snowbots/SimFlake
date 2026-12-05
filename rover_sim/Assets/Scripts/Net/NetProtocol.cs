namespace SimFlake.Net
{
    /// <summary>
    /// Message ids and constants of the SimFlake multiplayer protocol (see <c>claude/multiplayer.md</c>). Every message starts
    /// with its id byte. Reliable messages: world, layouts, spawns, settings. Unreliable: pose snapshots, one per entity, each
    /// stamped with the host's clock so the client can interpolate. Bump <see cref="Version"/> on any change to a layout.
    /// </summary>
    public static class NetProtocol
    {
        public const int Version = 2;
        public const int DefaultPort = 9400;
        public const string HelloMagic = "SIMFLAKE";

        /// <summary>Pose snapshots per second (rover and each actor).</summary>
        public const float SnapshotHz = 30f;
        /// <summary>The client shows the world this far behind the newest snapshot (3 snapshots: rides out a lost packet).</summary>
        public const double InterpDelay = 0.1;

        // ---- reliable, host -> client
        /// <summary>world seq u16, scene name (empty: the host is on the title screen), rover kind i16, config u8,
        /// time of day u8, weather u8, host name, your peer id u16 (owner of your astronauts in ActorSpawn)</summary>
        public const byte Welcome = 1;
        /// <summary>world seq u16, layout id u16, kind i16, config u8, link count u16, link paths (relative to the rover root)</summary>
        public const byte RoverLayout = 3;
        /// <summary>time of day u8, weather u8</summary>
        public const byte Sky = 4;
        /// <summary>world seq u16, actor id u16, owner u16 (a client's peer id, 0xFFFF the host's own), layout u8, name,
        /// look JSON, bone count u8, bone names. Clients don't get spawns of their own astronauts.</summary>
        public const byte ActorSpawn = 5;
        /// <summary>world seq u16, actor id u16</summary>
        public const byte ActorDespawn = 6;
        /// <summary>count u8, then per player: name, role u8 (0 host, 1 client), round trip ms i16</summary>
        public const byte Players = 7;

        // ---- reliable, client -> host
        /// <summary>world seq u16: the client has loaded that world and wants its state</summary>
        public const byte Ready = 2;
        /// <summary>world seq u16, the client's own actor id u16, then as ActorSpawn from layout on: an astronaut the client plays</summary>
        public const byte OwnSpawn = 8;
        /// <summary>world seq u16, the client's own actor id u16: it is gone</summary>
        public const byte OwnDespawn = 9;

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
    }
}
