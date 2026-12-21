using System;
using System.Collections.Generic;
using Unity.Collections;
using UnityEngine;

/// <summary>
/// The rover's frame (chassis, rockers, bogies, mast) meets the ground you see, not the terrain's collider. The wheels stand on the soil
/// model (ruts, sinkage); the terrain's collider stays at the undisturbed ground. Where the wheels had dug in a few cm (a point turn in
/// sand), a rocker or the belly came down on that invisible surface 4-6 cm above the soil, got wedged in the heightfield (PhysX pushed it up
/// and down at once, up to 285 kN) and the rover was stuck (2026-12-20, <c>PlayShots --play-shots-manoeuvres</c> on the URC site).
/// So the frame's contacts with soil terrains are moved down by contact modification to where the soil is: each contact's separation grows by
/// how far the soil lies under the collider there (<see cref="Offsets"/>), times how much the contact pushes up. Sideways contacts (a woody
/// shrub's collider, a steep bank) stay as they are; a contact that pushes the frame down from inside the heightfield (where it is deeper in the
/// collider than the soil) is dropped. Where the soil stands higher than the collider (relief, heaps) nothing changes.
/// Tried first: a hidden heightfield of the soil under the frame, as for objects (<see cref="SoilProp"/>). With an articulation it didn't work:
/// a static heightfield moved every few steps lifted the rover 5 mm and threw the arm off by 2 cm even with every contact with it dropped.
/// The wheels keep their tyre model, the arm <see cref="ArmInSoil"/> and the terrain, a part that comes off meets the terrain as anything does.
/// Off without soil, on a multiplayer client, and with <c>--no-rover-ground</c> (as before, for comparisons).
/// </summary>
[AddComponentMenu(""), DisallowMultipleComponent, DefaultExecutionOrder(38)]
public class RoverGround : MonoBehaviour
{
    /// <summary>Samples per side of the offset grid (each costs ~1.4 us: soil, relief noise, terrain height; 33 per side was 1.5 ms an update).</summary>
    const int N = 17;
    /// <summary>m: finest sample spacing; m round the frame's bodies the grid reaches past them.</summary>
    const float MinStep = 0.06f, Margin = 0.4f;
    /// <summary>Physics steps between updates while the rover stands still.</summary>
    const int Every = 20;
    /// <summary>A contact whose normal leans less than this towards the vertical is sideways (a shrub, a bank) and stays.</summary>
    const float Sideways = 0.3f;

    public static readonly bool Allowed = Array.IndexOf(Environment.GetCommandLineArgs(), "--no-rover-ground") < 0;
    /// <summary>Time spent here (Stopwatch ticks) and grid updates, for profiling; contacts moved down and dropped (from the physics threads, roughly).</summary>
    public static long Ticks, Updates, Moved, Dropped;

    /// <summary>How far the soil lies under the terrain's collider round one rover's frame (m, ≥ 0), for the physics threads (replaced whole).</summary>
    sealed class Grid { public float x0, z0, step; public float[] off = new float[N * N]; }

    // Read on PhysX's threads during the step, replaced whole on the main thread between steps.
    static volatile HashSet<int> frameIds = new HashSet<int>(), soilIds = new HashSet<int>();
    static volatile Grid[] grids = new Grid[0];
    static volatile bool on;
    static readonly List<RoverGround> all = new List<RoverGround>();
    static bool listening;
    static int markedBases = -1;

    ArticulationBody root;
    readonly List<ArticulationBody> bodies = new List<ArticulationBody>();
    readonly List<Collider> cols = new List<Collider>();
    readonly HashSet<int> mine = new HashSet<int>();
    int bodyCount = -1, sinceRebuild, sinceUpdate = Every;
    Grid grid;
    Vector3 lastCentre = new Vector3(float.MaxValue, 0, 0);

    public static RoverGround Add(GameObject rover) => Allowed && rover != null ? rover.GetComponent<RoverGround>() ?? rover.AddComponent<RoverGround>() : null;

    void OnEnable() { all.Add(this); }

    void OnDisable() { all.Remove(this); Forget(); }

    void OnDestroy()
    {
        if (Updates > 0 && all.Count == 0)
            Debug.Log($"[RoverGround] {Updates} updates, {Ticks * 1000.0 / System.Diagnostics.Stopwatch.Frequency:F1} ms in all; frame contacts moved down to the soil {Moved}, dropped {Dropped}");
    }

    void Forget()
    {
        if (grid != null) { var l = new List<Grid>(grids); l.Remove(grid); grids = l.ToArray(); grid = null; }
        if (mine.Count > 0) { var f = new HashSet<int>(frameIds); f.ExceptWith(mine); frameIds = f; mine.Clear(); }
        bodyCount = -1;
    }

    void FixedUpdate()
    {
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        var w = SoilWorld.Instance;
        bool active = Allowed && w != null && w.Active && !SimFlake.Net.NetSession.IsClient;
        Listen(w, active);
        if (!active) { Forget(); return; }
        if (root == null || !root.isActiveAndEnabled) root = FindRoot();
        if (root == null) return;
        Frame();
        Offsets(w.Field);
        Ticks += System.Diagnostics.Stopwatch.GetTimestamp() - t0;
    }

    ArticulationBody FindRoot()
    {
        foreach (var b in GetComponentsInChildren<ArticulationBody>()) if (b.isRoot) return b;
        return null;
    }

    /// <summary>Which colliders are the frame: on the rover's articulation, not a wheel's (tyre model), not the arm's (ArmInSoil and the
    /// terrain, as before). Made again when bodies come or go (a part came off, was put back, an arm was mounted).</summary>
    void Frame()
    {
        root.GetComponentsInChildren(bodies);
        if (bodies.Count == bodyCount && ++sinceRebuild < 200) return;
        bodyCount = bodies.Count; sinceRebuild = 0;
        var now = new HashSet<int>();
        root.GetComponentsInChildren(cols);
        foreach (var c in cols)
        {
            if (c == null || !c.enabled || c.isTrigger || c is TerrainCollider) continue;
            var b = c.attachedArticulationBody;
            if (b == null || ArticulationMemory.Root(b) != root) continue;              // came off: its own articulation now
            if (c.GetComponentInParent<DriveWheel>() != null || c.GetComponentInParent<ArmController>() != null) continue;
            now.Add(c.GetInstanceID());
        }
        if (now.SetEquals(mine)) return;
        var f = new HashSet<int>(frameIds); f.ExceptWith(mine); f.UnionWith(now); frameIds = f;
        mine.Clear(); mine.UnionWith(now);
    }

    /// <summary>Under the frame: how far the soil (ruts and all) lies under the terrain's collider. Again when the rover moved half a sample,
    /// or every few steps (wheels digging in on the spot).</summary>
    void Offsets(SoilField field)
    {
        float lx = float.MaxValue, hx = float.MinValue, lz = float.MaxValue, hz = float.MinValue;
        foreach (var b in bodies) { var p = b.transform.position; lx = Mathf.Min(lx, p.x); hx = Mathf.Max(hx, p.x); lz = Mathf.Min(lz, p.z); hz = Mathf.Max(hz, p.z); }
        var centre = new Vector3((lx + hx) / 2, 0, (lz + hz) / 2);
        float step = Mathf.Max(MinStep, field.cell, (Mathf.Max(hx - lx, hz - lz) + 2 * Margin) / (N - 1));
        bool moved = (centre - lastCentre).sqrMagnitude > step * step || grid == null || step > grid.step + 1e-4f;
        if (!moved && ++sinceUpdate < Every) return;
        sinceUpdate = 0; lastCentre = centre;
        var g = new Grid { step = step, x0 = centre.x - (N - 1) * step / 2, z0 = centre.z - (N - 1) * step / 2 };
        for (int j = 0; j < N; j++)
            for (int i = 0; i < N; i++)
            {
                float x = g.x0 + i * step, z = g.z0 + j * step, o = 0;
                if (field.BaseAt(x, z) is SoilTerrain st && st.Collider != null && st.TryGetComponent(out Terrain t))
                {
                    float soil = field.PeekHeight(x, z), col = t.SampleHeight(new Vector3(x, 0, z)) + t.transform.position.y;
                    if (!float.IsNaN(soil)) o = Mathf.Max(0, col - soil);
                }
                g.off[j * N + i] = o;
            }
        var l = new List<Grid>(grids); if (grid != null) l.Remove(grid); l.Add(g); grid = g; grids = l.ToArray();
        Updates++;
    }

    static float Offset(Grid[] gs, Vector3 p)
    {
        foreach (var g in gs)
        {
            float fx = (p.x - g.x0) / g.step, fz = (p.z - g.z0) / g.step;
            int i = (int)Math.Floor(fx), j = (int)Math.Floor(fz);
            if (i < 0 || j < 0 || i >= N - 1 || j >= N - 1) continue;
            fx -= i; fz -= j;
            float a = g.off[j * N + i], b = g.off[j * N + i + 1], c = g.off[(j + 1) * N + i], d = g.off[(j + 1) * N + i + 1];
            return (a + (b - a) * fx) * (1 - fz) + (c + (d - c) * fx) * fz;
        }
        return 0;
    }

    /// <summary>Soil terrains get modifiable contacts before the rover's first step near them (a pair PhysX made before keeps its contacts for good).</summary>
    static void Listen(SoilWorld w, bool active)
    {
        on = active && all.Count > 0;
        if (w != null && w.Bases.Count != markedBases)
        {
            markedBases = w.Bases.Count;
            var s = new HashSet<int>(soilIds);
            foreach (var b in w.Bases) if (b is SoilTerrain st && st.Collider != null) { st.Collider.hasModifiableContacts = true; s.Add(st.Collider.GetInstanceID()); }
            soilIds = s;
        }
        if (all.Count > 0 && !listening) { Physics.ContactModifyEvent += Modify; listening = true; }
        else if (all.Count == 0 && listening) { Physics.ContactModifyEvent -= Modify; listening = false; }
    }

    static void Modify(PhysicsScene scene, NativeArray<ModifiableContactPair> pairs)
    {
        if (!on) return;
        var frame = frameIds; var soil = soilIds; var gs = grids;
        for (int k = 0; k < pairs.Length; k++)
        {
            var c = pairs[k];
            int a = c.colliderInstanceID, b = c.otherColliderInstanceID;
            float s;                                                          // the normal points from the other collider to this one (checked: 8848 of 8848 up with the frame as this one)
            if (soil.Contains(a) && frame.Contains(b)) s = -1;
            else if (soil.Contains(b) && frame.Contains(a)) s = 1;
            else continue;
            for (int j = 0; j < c.contactCount; j++)
            {
                float ny = c.GetNormal(j).y;
                float off = Offset(gs, c.GetPoint(j));
                if (off < 1e-4f) continue;
                float up = s * ny;                                            // how much the terrain pushes the frame up
                if (up > Sideways) { c.SetSeparation(j, c.GetSeparation(j) + off * up); Moved++; }
                else if (up < -Sideways) { c.IgnoreContact(j); Dropped++; }    // pushes down: from inside the heightfield, under where the soil is
            }
        }
    }
}
