namespace SimFlake.Net
{
    /// <summary>
    /// Message ids and constants of the SimFlake multiplayer protocol (see <c>claude/multiplayer.md</c>). Every message starts
    /// with its id byte. Reliable messages: world, layouts, spawns, settings. Unreliable: pose snapshots, one per entity, each
    /// stamped with the host's clock so the client can interpolate. Bump <see cref="Version"/> on any change to a layout.
    /// </summary>
    public static class NetProtocol
    {
        public const int Version = 1;
        public const int DefaultPort = 9400;
        public const string HelloMagic = "SIMFLAKE";

        /// <summary>Pose snapshots per second (rover and each actor).</summary>
        public const float SnapshotHz = 30f;
        /// <summary>The client shows the world this far behind the newest snapshot (3 snapshots: rides out a lost packet).</summary>
        public const double InterpDelay = 0.1;

        // ---- reliable, host -> client
        /// <summary>world seq u16, scene name (empty: the host is on the title screen), rover kind i16, config u8,
        /// time of day u8, weather u8, host name</summary>
        public const byte Welcome = 1;
        /// <summary>world seq u16, layout id u16, kind i16, config u8, link count u16, link paths (relative to the rover root)</summary>
        public const byte RoverLayout = 3;
        /// <summary>time of day u8, weather u8</summary>
        public const byte Sky = 4;
        /// <summary>world seq u16, actor id u16, layout u8, name, look JSON, bone count u8, bone names</summary>
        public const byte ActorSpawn = 5;
        /// <summary>world seq u16, actor id u16</summary>
        public const byte ActorDespawn = 6;
        /// <summary>count u8, then per player: name, role u8 (0 host, 1 client), round trip ms i16</summary>
        public const byte Players = 7;

        // ---- reliable, client -> host
        /// <summary>world seq u16: the client has loaded that world and wants its state</summary>
        public const byte Ready = 2;

        // ---- unreliable, host -> client
        /// <summary>world seq u16, layout id u16, host time f64, count u16, per link: position (3 x f32), rotation (4 x i16)</summary>
        public const byte RoverSnap = 20;
        /// <summary>world seq u16, actor id u16, layout u8, host time f64, root pos + rot, skeleton local pos + rot,
        /// has suit camera u8 (+ its local pos + rot), bone count u8, per bone: local position (3 x i16 mm), local rotation (4 x i16)</summary>
        public const byte ActorSnap = 21;
    }
}
