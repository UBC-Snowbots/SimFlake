using System;
using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;

/// <summary>
/// Lets the arm's gripper into the ground instead of stopping dead on the terrain's collider. Over soil (<see cref="SoilTerrain"/>) the gripper
/// (fingers, hand, wrist) passes through the terrain, moves the soil it goes through (prints, furrows, heaps) and the soil pushes back on
/// it (<see cref="SoilTools"/>, <see cref="SoilPush"/>): how deep it goes follows from how hard it is pushed.
/// Under it lies a hidden hard layer: at the surface where the ground doesn't give (rock), else <see cref="Net"/> down, only as a safety net.
/// Where the soil doesn't push back (ruts off, <c>--no-soil-push</c>, a multiplayer client) the hard layer stands in for it, as deep under
/// the surface you see as a fingertip pushed with <see cref="Push"/> would sink (Bekker): 5 cm in wash sand, 3 mm in gravel, nothing on hardpack.
/// Added by <see cref="ArmController"/>. The arm's contacts with the terrain are dropped by PhysX contact modification (ignoring
/// pairs of colliders re-filters the whole arm each time; only shifting the contacts doesn't work: a thin fingertip loses its
/// contact with a terrain once its middle is under it). The hard layer is a box on its own physics layer, which only the arm hits, always
/// under the terrain's collider, so rays (lidar, wheels) meet the terrain first.
/// </summary>
[AddComponentMenu("")]
public class ArmInSoil : MonoBehaviour
{
    /// <summary>A fingertip on the ground: how hard it is pushed (N), its width and length (m). Estimates.</summary>
    public const float Push = 60f, TipWidth = 0.02f, TipLength = 0.05f, MaxDepth = 0.06f;
    /// <summary>How deep the hard layer lies under soil that pushes back, m.</summary>
    public const float Net = 0.30f;
    const int GroundLayer = 14;         // "ArmGround": collides with the arm's layer only
    const float Near = 0.45f, Size = 1.6f, Thick = 0.6f, Step = 0.2f, KeepLift = 0.01f, KeepGap = 2e-4f;

    /// <summary>How far under the surface the hard layer is at the gripper, m; NaN while the gripper is nowhere near soil.</summary>
    public float Depth { get; private set; } = float.NaN;

    static readonly List<ArmInSoil> all = new List<ArmInSoil>();
    static readonly HashSet<Collider> soils = new HashSet<Collider>();
    // read by the physics threads: replaced whole, never changed in place
    static volatile HashSet<int> armIds = new HashSet<int>(), soilIds = new HashSet<int>();
    static bool listening;
    static volatile bool dropping;      // soil quality Off: the arm stands on the terrain's collider like everything else

    ArmBreakage breakage;
    Collider tip;       // a finger's (its transform is no use: the URDF's finger frames are half a metre from the fingers)
    BoxCollider hard;
    Vector3 at;
    bool gives;         // the hard layer is the safety net under soil that pushes back
    bool low; float lowAt;      // it had to be put lower than it should be: the gripper was under it
    bool keep; float keepAt;    // the soil stopped pushing back with the gripper in it (Esc > SOIL): the layer stays right under it until it is lifted out
    int marked = -1;

    void OnEnable()
    {
        breakage = GetComponent<ArmBreakage>();
        all.Add(this);
        ArmBreakage.Broke += OnBroke; ChassisBreakage.Broke += OnBroke;
        Rebuild();
        Mark();     // now: FixedUpdate may first run a physics step later (busy frames with several steps), and by then the pairs exist
    }

    void OnDisable()
    {
        ArmBreakage.Broke -= OnBroke; ChassisBreakage.Broke -= OnBroke; all.Remove(this); DropParts(); Rebuild();
        if (hard != null) Destroy(hard.gameObject);
    }
    void OnBroke(ArmBreakage a, ArmBreakage.Link l) { if (a == breakage) Rebuild(); }       // a loose piece lies on the ground
    void OnBroke(ChassisBreakage c, ChassisBreakage.Joint j) { if (tools != null && transform.IsChildOf(c.transform)) foreach (var p in parts) p.Let(); }

    /// <summary>The parts that go into the soil, by the links they are made of (those on a flexible joint between them count as rigid).
    /// The rest of the arm stands on the terrain's collider like everything else.</summary>
    static readonly (string name, string[] links)[] Groups =
    {
        ("finger_left", new[] { "finger_left", "finger_left_pad" }), ("finger_right", new[] { "finger_right", "finger_right_pad" }),
        ("link_6", new[] { "link_6", "link_6_flex1", "link_6_flex2", "ee_base_link", "link_tt" }), ("link_5", new[] { "link_5" }),
    };
    readonly List<SoilTools.Part> parts = new List<SoilTools.Part>();
    /// <summary>The gripper's parts that move soil (what they are in: <see cref="SoilTools.Part.Tool"/>).</summary>
    public IReadOnlyList<SoilTools.Part> Parts => parts;
    /// <summary>The soil's push on the gripper in the last physics step, N (world).</summary>
    public Vector3 SoilForce { get { Vector3 f = Vector3.zero; foreach (var p in parts) f += p.Force; return f; } }
    SoilTools tools;

    void DropParts()
    {
        if (tools != null) foreach (var p in parts) tools.Remove(p);
        parts.Clear(); tools = null;
    }

    static void Rebuild()
    {
        var ids = new HashSet<int>();
        foreach (var a in all)
        {
            a.tip = null; Collider hand = null, wrist = null;
            var of = new Dictionary<string, (Transform t, List<Collider> cols)>();
            foreach (var c in a.GetComponentsInChildren<Collider>())
            {
                // (c.attachedArticulationBody can be null for a moment after a link broke off: 1 collider of 124 seen)
                var b = c.GetComponentInParent<ArticulationBody>();
                if (b == null || c.isTrigger) continue;
                foreach (var g in Groups)
                {
                    if (Array.IndexOf(g.links, b.name) < 0) continue;
                    if (!of.TryGetValue(g.name, out var l)) of[g.name] = l = (Array.Find(a.GetComponentsInChildren<ArticulationBody>(), x => x.name == g.name)?.transform ?? b.transform, new List<Collider>());
                    l.cols.Add(c); ids.Add(c.GetInstanceID());
                }
                if (b.name.StartsWith("finger")) a.tip = c; else if (b.name == "link_6") hand = c; else if (b.name == "link_5") wrist = c;
            }
            if (a.tip == null) a.tip = hand != null ? hand : wrist;        // both fingers off: what is left still stands on something
            // parts nothing happened to stay as they are: the soil goes on holding them (a new one's shape takes a few steps)
            var now = new List<SoilTools.Part>();
            foreach (var kv in of)
            {
                var old = a.parts.Find(p => p.name == kv.Key && p.frame == kv.Value.t && System.Linq.Enumerable.SequenceEqual(p.colliders, kv.Value.cols));
                if (old != null) { old.Let(); now.Add(old); }       // (its joint is made anew: its articulation was)
                else now.Add(new SoilTools.Part(kv.Key, kv.Value.t, kv.Value.cols.ToArray()));
            }
            if (a.tools != null)
            {
                foreach (var p in a.parts) if (!now.Contains(p)) a.tools.Remove(p);
                foreach (var p in now) a.tools.Add(p);
            }
            a.parts.Clear(); a.parts.AddRange(now);
        }
        armIds = ids;
        if (ids.Count > 0 && !listening)
        {
            Physics.ContactModifyEvent += Modify; listening = true;
            for (int i = 0; i < 32; i++) Physics.IgnoreLayerCollision(GroundLayer, i, i != ArmController.ArmLayer);
        }
        else if (ids.Count == 0 && listening) { Physics.ContactModifyEvent -= Modify; listening = false; }
    }

    /// <summary>How deep a fingertip pushed with <see cref="Push"/> sinks into this soil, m.</summary>
    public static float Sinkage(GroundSpec s)
    {
        if (s == null || !s.deformable) return 0;
        float p = Push / (TipWidth * TipLength) - s.crustStrength * 1000f;
        return p <= 0 ? 0 : Mathf.Min(MaxDepth, Mathf.Pow(p / s.Stiffness(TipWidth), 1 / s.n));
    }

    /// <summary>Is this contact of an arm link one that is dropped? What PhysX reports for those can be a leftover impulse (137 N seen
    /// on a finger that moved exactly as without it), so whoever adds up contact forces must skip them. (Not those of a link that broke
    /// off: it lies on the terrain.)</summary>
    public static bool Drops(Collision c) => dropping && c.collider is TerrainCollider && soils.Contains(c.collider)
        && c.contactCount > 0 && armIds.Contains(c.GetContact(0).thisCollider.GetInstanceID());

    // Soil terrains get their contacts with the arm dropped. Before the arm's first physics step near them: a pair of colliders that
    // PhysX made before its terrain was marked keeps its contacts for good.
    void Mark()
    {
        var w = SoilWorld.Instance;
        dropping = w != null && w.Active;
        if (w != null && w.Bases.Count != marked)
        {
            marked = w.Bases.Count;
            foreach (var b in w.Bases)
                if (b is SoilTerrain st && st.Collider != null && soils.Add(st.Collider))
                {
                    st.Collider.hasModifiableContacts = true;
                    soilIds = new HashSet<int>(soilIds) { st.Collider.GetInstanceID() };
                }
        }
    }

    void FixedUpdate()
    {
        Mark();
        var w = SoilWorld.Instance;
        Vector3 p = tip != null ? tip.bounds.center : transform.position;
        var t = w != null && w.Active ? w.FindBase(p.x, p.z) as SoilTerrain : null;
        bool near = t != null && t.Collider != null && p.y - t.BaseHeight(p.x, p.z) < Near;
        if (near && tools == null && (tools = SoilTools.Get()) != null) foreach (var part in parts) tools.Add(part);
        foreach (var part in parts) part.active = near;
        if (!near)
        {
            Depth = float.NaN; keep = false;
            if (hard != null && hard.enabled) hard.enabled = false;
            return;
        }
        // the box stays put while the gripper moves about on it (one that came along would carry it without friction)
        bool soft = Gives();
        // a plane through the hard layer's height at the gripper, sloped as the ground is 0.4 m either way
        const float d = 0.4f;
        float Sx() => (t.BaseHeight(p.x + d, p.z) - t.BaseHeight(p.x - d, p.z)) / (2 * d);
        float Sz() => (t.BaseHeight(p.x, p.z + d) - t.BaseHeight(p.x, p.z - d)) / (2 * d);
        bool kept = keep && (soft || Lowest(p, Sx(), Sz()) > keepAt + KeepLift);
        if (kept) keep = false;
        if (hard != null && hard.enabled && soft == gives && !low && !kept && Vector3.ProjectOnPlane(p - at, Vector3.up).magnitude < Step) return;
        float sx = Sx(), sz = Sz();
        // the soil let go of a gripper deep in it: it would drop onto the layer as deep as a fingertip sinks (the arm pushing it down, up to 6 cm). It stays where it is
        if (gives && !soft && hard != null && hard.enabled) { keep = true; keepAt = Lowest(p, sx, sz) - KeepGap; }
        if (hard == null)
        {
            hard = new GameObject("hard layer under the soil (arm only)") { layer = GroundLayer }.AddComponent<BoxCollider>();
            hard.size = new Vector3(Size, Thick, Size);
        }
        at = p; gives = soft; hard.enabled = true;
        float y = Hard(t, p.x, p.z, soft, out float depth); Depth = depth;
        // not over the gripper's lowest point (from deep in the soil onto rock): PhysX would throw it out. It comes up with the gripper, never down
        float under = Lowest(p, sx, sz);
        if (y > under + 0.005f) { y = low ? Mathf.Max(lowAt, under - 0.001f) : under - 0.001f; low = true; lowAt = y; }
        else low = false;
        // where it was when the soil let go, not under the tips as they are now: pressed into the layer by a fraction of a mm each step, that would let them down mm by mm.
        // Never over them either (5 mm over threw them up 6 mm in gravel)
        if (keep) { float was = y; y = Mathf.Min(keepAt, under - KeepGap); Depth = depth + was - y; }
        Vector3 up = new Vector3(-sx, 1, -sz).normalized;
        hard.transform.SetPositionAndRotation(new Vector3(p.x, y, p.z) - up * (Thick / 2), Quaternion.FromToRotation(Vector3.up, up));
    }

    // Does soil hold every part of the gripper? Not one that is over rock (an open gripper can stand on both), nor within a tile of the
    // soil's outer edge, where the grid ends.
    bool Gives()
    {
        if (!SoilTools.Resists) return false;
        var w = SoilWorld.Instance; float r = SoilField.TileSize * w.Field.cell;
        foreach (var part in parts)
        {
            // and holds it already (the soil just switched on with the gripper in it: until the soil's push is there, the layer stays)
            if (!part.Ready) return false;
            Vector3 p = part.colliders[0] != null ? part.colliders[0].bounds.center : part.frame.position;
            if (!(w.FindBase(p.x, p.z) is SoilTerrain t)) return false;
            var s = t.SpecAt(p.x, p.z);
            if (s == null || !s.deformable) return false;
        }
        Vector3 m = tip != null ? tip.bounds.center : transform.position;
        return w.FindBase(m.x - r, m.z) != null && w.FindBase(m.x + r, m.z) != null && w.FindBase(m.x, m.z - r) != null && w.FindBase(m.x, m.z + r) != null;
    }

    // The height at (at.x, at.z) of the lowest plane with these slopes that has the gripper on or over it.
    float Lowest(Vector3 at, float sx, float sz)
    {
        float y = float.MaxValue; Vector3 down = -new Vector3(-sx, 1, -sz).normalized * 10;
        foreach (var p in parts) foreach (var c in p.colliders)
        {
            if (c == null) continue;
            var q = c.ClosestPoint(c.bounds.center + down);
            y = Mathf.Min(y, q.y - sx * (q.x - at.x) - sz * (q.z - at.z));
        }
        return y;
    }

    static float Hard(SoilTerrain t, float x, float z, bool gives, out float depth)
    {
        // under the ground as it was, not as the gripper has dug it up: else it would stand deeper every time the box moves
        t.Roughness(x, z, out float fine, out float coarse);
        float b = t.BaseHeight(x, z), s = b + SoilNoise.Relief(x, z, fine, coarse);
        float y = Mathf.Min(s - (gives ? Net : Sinkage(t.SpecAt(x, z))), b - 0.002f);
        depth = s - y;
        return y;
    }

    static void Modify(PhysicsScene scene, NativeArray<ModifiableContactPair> pairs)
    {
        if (!dropping) return;
        var arms = armIds; var ground = soilIds;
        for (int k = 0; k < pairs.Length; k++)
        {
            var c = pairs[k];
            if (!(ground.Contains(c.otherColliderInstanceID) && arms.Contains(c.colliderInstanceID)) &&
                !(ground.Contains(c.colliderInstanceID) && arms.Contains(c.otherColliderInstanceID))) continue;
            for (int j = 0; j < c.contactCount; j++) c.IgnoreContact(j);
        }
    }
}
