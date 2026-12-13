using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Runs <see cref="ToolSoil"/> in the sim: everything rigid that moves soil besides wheels and boots (the arm's gripper, <see cref="ArmInSoil"/>)
/// adds itself here and is stepped together, about every 10 ms (every 2nd physics step at 200 Hz; the results are the same as every step, ToolRig).
/// One per scene, on the <see cref="SoilWorld"/>'s object, made when first asked for. After the wheels' soil step, before ArmBreakage (50).
/// Idle (nothing near the ground, soil at rest) it costs nothing. Not on a multiplayer client: the host's tiles come over the network.
/// <c>--no-soil-tools</c> switches it off (for comparisons).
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
        internal float cell; internal bool was;
        public Part(string name, Transform frame, Collider[] colliders) { this.name = name; this.frame = frame; this.colliders = colliders; }
    }

    public static bool On = Array.IndexOf(Environment.GetCommandLineArgs(), "--no-soil-tools") < 0;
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
    public void Remove(Part p) => parts.Remove(p);
    public int Count => parts.Count;

    void FixedUpdate()
    {
        var w = SoilWorld.Instance;
        if (!On || w == null || !w.Active || !w.ruts || SimFlake.Net.NetSession.IsClient) return;
        int every = Mathf.Max(1, Mathf.RoundToInt(Interval / Time.fixedDeltaTime));
        if (++count % every != 0) return;
        now.Clear(); bool made = false;
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        foreach (var p in parts)
        {
            if (!p.active || p.frame == null) { p.was = false; continue; }
            if (p.Tool == null || p.cell != w.Field.cell)
            {
                if (made) { p.was = false; continue; }      // one per step, or the gripper coming near the ground costs a frame (20 ms for all four)
                made = true;
                p.cell = w.Field.cell;      // the points must be closer together than the grid's sub-cells
                long m0 = System.Diagnostics.Stopwatch.GetTimestamp();
                p.Tool = SoilTool.FromColliders(p.name, p.colliders, p.frame, ToolSoil.Spacing(p.cell));
                MakeTicks += System.Diagnostics.Stopwatch.GetTimestamp() - m0;
            }
            if (!p.was) p.Tool.Reset();
            p.was = true;
            p.Tool.SetPose(p.frame.position, p.frame.rotation);
            now.Add(p.Tool);
        }
        if (now.Count == 0 && !Soil.Busy) return;
        Soil.Step(w.Field, now, Time.fixedDeltaTime * every);
        long dt = System.Diagnostics.Stopwatch.GetTimestamp() - t0;
        Ticks += dt; Steps++; SoilWorld.SoilTicks += dt;
    }
}
