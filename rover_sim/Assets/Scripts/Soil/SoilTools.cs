using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Runs <see cref="ToolSoil"/> in the sim: everything rigid that moves soil besides wheels and boots (the arm's gripper, <see cref="ArmInSoil"/>)
/// adds itself here and is stepped together, about every 10 ms (every 2nd physics step at 200 Hz; the results are the same as every step, ToolRig).
/// One per scene, on the <see cref="SoilWorld"/>'s object, made when first asked for. After the wheels' soil step, before ArmBreakage (50).
/// The soil pushes back on the parts that are links of the arm (<see cref="SoilPush"/>), every physics step.
/// Idle (nothing near the ground, soil at rest) it costs nothing. Not on a multiplayer client: the host's tiles come over the network.
/// <c>--no-soil-tools</c> switches it off, <c>--no-soil-push</c> only the pushing back (for comparisons).
/// </summary>
[AddComponentMenu(""), DefaultExecutionOrder(40)]
public class SoilTools : MonoBehaviour
{
    const float Interval = 0.01f;

    /// <summary>Something that moves soil: these colliders, rigid in this frame.</summary>
    public sealed class Part
    {
        public readonly string name; public readonly Transform frame; public readonly Collider[] colliders;
        /// <summary>Off: it is nowhere near the ground.</summary>
        public bool active;
        /// <summary>Its shape and what the soil did to it in the last soil step; null until it first came near the ground.</summary>
        public SoilTool Tool { get; internal set; }
        /// <summary>The soil's push on it in the last physics step, N (world; only for links of an arm), and where that acts.</summary>
        public Vector3 Force => push != null ? push.Force : Vector3.zero;
        public Vector3 Point => push != null ? push.Point : frame != null ? frame.position : Vector3.zero;
        internal float cell; internal bool was; internal SoilPush push; internal SoilTool.Result held;
        /// <summary>What the soil holds of it (<see cref="held"/>) is from the last soil step, and with it the soil's push: not just after it came near the ground or the soil was switched on.</summary>
        public bool Ready { get; internal set; }
        /// <summary>The joint to the soil made anew in the next step (the articulation its link is in was).</summary>
        public void Let() { push?.Destroy(); push = null; }
        internal void Drop() { Let(); held = default; Ready = false; }
        public Part(string name, Transform frame, Collider[] colliders) { this.name = name; this.frame = frame; this.colliders = colliders; }
        /// <summary>A free body (<see cref="SoilProp"/>): the soil doesn't push back on it here. With <paramref name="box"/> its shape is that box (in its frame).</summary>
        public Part(string name, Rigidbody body, Collider[] colliders, (Vector3 lo, Vector3 hi)? box = null) : this(name, body.transform, colliders) { this.body = body; this.box = box; }
        internal readonly Rigidbody body; readonly (Vector3 lo, Vector3 hi)? box;

        internal SoilTool Make(float spacing)
        {
            if (!(box is (Vector3 lo, Vector3 hi))) return SoilTool.FromColliders(name, colliders, frame, spacing);
            return SoilTool.Box(name, hi - lo, new Vector3((lo.x + hi.x) / 2, lo.y, (lo.z + hi.z) / 2), spacing);
        }

        // The points of a tool's shape are the middles of small cubes, half a cube inside its skin: a thing that lies on the ground would sink in by that much before
        // the soil feels it. (The fingers' numbers were worked out with it.)
        internal void SetPose()
        {
            if (body != null) Tool.SetPose(body.position + Vector3.down * (Tool.spacing / 2), body.rotation); else Tool.SetPose(frame.position, frame.rotation);
        }
    }

    public static bool On = Array.IndexOf(Environment.GetCommandLineArgs(), "--no-soil-tools") < 0;
    /// <summary>The soil pushes back on the arm's links. Off: it only moves, and <see cref="ArmInSoil"/> stops the gripper.</summary>
    public static bool PushBack = On && Array.IndexOf(Environment.GetCommandLineArgs(), "--no-soil-push") < 0;
    /// <summary>Esc &gt; SOIL "ARM AND PROPS MOVE SOIL": <see cref="On"/>, <see cref="PushBack"/> and <see cref="SoilProp.On"/> together, at run time
    /// (off = <c>--no-soil-tools --no-soil-push --no-soil-props</c>, for A/B). Safe with the gripper in the soil: the parts let go here, <see cref="ArmInSoil"/>
    /// keeps its hard layer under the gripper where it is until it is lifted out, and only lets it down again once the soil holds every part; the props go
    /// onto the terrain's collider and back (<see cref="SoilProp"/>, as for soil quality Off). On after <c>--no-soil-props</c>: the props have no SoilProp, they stay on the terrain.</summary>
    public static bool ArmAndProps { get => On || SoilProp.On; set => On = PushBack = SoilProp.On = value; }
    /// <summary>The soil moves and pushes back here and now (not with ruts or soil off, not on a multiplayer client).</summary>
    public static bool Resists => PushBack && Works(SoilWorld.Instance);
    /// <summary>The soil moves (and carries what lies in it).</summary>
    public static bool Moves => Works(SoilWorld.Instance);
    static bool Works(SoilWorld w) => On && w != null && w.Active && w.ruts && !SimFlake.Net.NetSession.IsClient;
    /// <summary>Time spent here (Stopwatch ticks) and soil steps done, for profiling. (Also in <see cref="SoilWorld.SoilTicks"/>.)</summary>
    public static long Ticks, Steps;
    /// <summary>Of that, making the parts' shapes (once each, when they first come near the ground or the grid's cells change).</summary>
    public static long MakeTicks;

    static SoilTools instance;
    /// <summary>The scene's, made if there is a <see cref="SoilWorld"/>; else null.</summary>
    public static SoilTools Get()
    {
        var w = SoilWorld.Instance;
        if (w == null) return null;
        if (instance == null || instance.gameObject != w.gameObject) instance = w.TryGetComponent(out SoilTools s) ? s : w.gameObject.AddComponent<SoilTools>();
        return instance;
    }

    public ToolSoil Soil { get; } = new ToolSoil();
    readonly List<Part> parts = new List<Part>();
    readonly List<SoilTool> now = new List<SoilTool>();
    int count;

    public void Add(Part p) { if (!parts.Contains(p)) parts.Add(p); }
    public void Remove(Part p) { parts.Remove(p); p.Drop(); }
    /// <summary>Links of arms in the list (not the things that lie about).</summary>
    public int Count { get { int n = 0; foreach (var p in parts) if (p.body == null) n++; return n; } }

    void OnDisable() { foreach (var p in parts) p.Drop(); }

    void FixedUpdate()
    {
        var w = SoilWorld.Instance; float dt = Time.fixedDeltaTime;
        if (!Works(w)) { foreach (var p in parts) { p.Drop(); p.was = false; } return; }      // (switched on again, each starts afresh)
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp(); bool busy = false;
        foreach (var p in parts) if (p.push != null) { p.push.Read(dt); if (p.push.Jumped) p.held = default; busy = true; }
        int every = Mathf.Max(1, Mathf.RoundToInt(Interval / dt));
        if (++count % every == 0) busy |= Move(w, dt * every);
        foreach (var p in parts)
        {
            if (!PushBack || !p.active || p.frame == null) { if (p.push != null) p.Drop(); continue; }
            if (p.push == null)
            {
                if (p.body != null || !p.held.inSoil || !p.frame.TryGetComponent(out ArticulationBody b)) continue;
                p.push = new SoilPush(p.name, b);
            }
            p.push.Set(p.held, dt);
        }
        if (!busy) return;
        long t = System.Diagnostics.Stopwatch.GetTimestamp() - t0;
        Ticks += t; SoilWorld.SoilTicks += t;
    }

    // One soil step. False: nothing to do.
    bool Move(SoilWorld w, float dt)
    {
        now.Clear(); bool made = false;
        foreach (var p in parts)
        {
            if (!p.active || p.frame == null) { p.was = false; p.held = default; p.Ready = false; continue; }
            if (p.Tool == null || p.cell != w.Field.cell)
            {
                if (made) { p.was = false; p.Ready = false; continue; }      // one per step, or the gripper coming near the ground costs a frame (20 ms for all four)
                made = true;
                p.cell = w.Field.cell;      // the points must be closer together than the grid's sub-cells
                long m0 = System.Diagnostics.Stopwatch.GetTimestamp();
                p.Tool = p.Make(ToolSoil.Spacing(p.cell));
                MakeTicks += System.Diagnostics.Stopwatch.GetTimestamp() - m0;
            }
            if (!p.was) p.Tool.Reset();
            p.was = true;
            p.SetPose();
            now.Add(p.Tool);
        }
        if (now.Count == 0 && !Soil.Busy) return false;
        Soil.Step(w.Field, now, dt);
        var grains = SoilGrains.On ? SoilGrains.Get() : null;
        foreach (var p in parts) if (p.was) { grains?.Saw(p, p.held, w.Field); p.held = p.Tool.Soil; p.Ready = true; }      // (a part whose shape is being made again keeps what it had)
        grains?.End();
        Steps++;
        return true;
    }
}
