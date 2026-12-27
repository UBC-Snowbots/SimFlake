using UnityEngine;

/// <summary>
/// Boot prints in the deformable soil (<see cref="SoilWorld"/>; nothing happens on ground without soil or with ruts off).
/// Each time a foot comes down (<see cref="AstronautController.FootDown"/>) it presses a boot-shaped patch into the same height grid the wheels use, so the prints
/// are drawn by the soil shader and a wheel that crosses them feels them.
///
/// Depth from the soil's own Bekker numbers: pressure p = body weight x load factor / boot area, sinkage
/// z = (p / k)^(1/n) with k = kc / b + kphi, minus what that spot has already been pressed to (a second step in the
/// same print, or a wheel rut, sinks less). Ground whose crust carries p (hardpack, slickrock) takes no print.
/// Part of the pressed-out volume (1 - compaction) is pushed up into a rim; a few lugs across the sole leave a tread.
/// </summary>
[DefaultExecutionOrder(70)]   // after the astronaut's leg IK has put the feet on the ground
public class Footprints : MonoBehaviour
{
    public float bootLength = 0.31f;
    public float bootWidth = 0.12f;
    [Tooltip("Peak foot load in walking, x body weight (landing from a jump is more)")]
    public float walkLoadFactor = 1.2f;
    public float landLoadFactor = 2.2f;
    [Tooltip("Tread lugs: depth variation along the sole (0 = flat sole)")]
    [Range(0, 0.6f)] public float tread = 0.3f;
    public float treadPitch = 0.035f;
    public bool logPrints;

    [Tooltip("Peak foot load running, x body weight (gait literature: 2-2.5 at 3 m/s)")]
    public float runLoadFactor = 2.0f;

    AstronautController body;
    readonly SoilField.Patch patch = new SoilField.Patch();

    /// <summary>A foot came down: sole centre, load (N), print depth (m, 0 = no print), heel speed (m/s: 0.3 walking,
    /// 0.85 running, the landing speed after a jump). At the frame the drawn sole touches the ground. For the sound model.</summary>
    public static event System.Action<Footprints, Vector3, float, float, float> Planted;
    /// <summary>A print this machine's astronaut made: sole centre, toe direction, pressure (Pa), load (N), heel speed (m/s).
    /// Multiplayer sends it to the others (<see cref="RemotePlant"/> there).</summary>
    public static event System.Action<Footprints, Vector3, Vector3, float, float, float> Stamped;

    /// <summary>A print someone else's astronaut made (multiplayer): pressed into this machine's soil, and the step is heard.</summary>
    public void RemotePlant(Vector3 c, Vector3 fwd, float pressure, float load, float heelSpeed)
    {
        float depth = Stamp(c, fwd, pressure);
        Planted?.Invoke(this, c, load, Mathf.Max(depth, 0), heelSpeed);
    }

    public int PrintCount { get; private set; }
    public float LastDepth { get; private set; }

    void Start()
    {
        body = GetComponent<AstronautController>();
        if (body != null) body.FootDown += OnFootDown;
    }

    void OnDestroy() { if (body != null) body.FootDown -= OnFootDown; }

    // The gait put a foot down (AstronautGait.cs): at 'ankle' on the ground, pointing 'yaw', coming down at 'speed'.
    void OnFootDown(int i, Vector3 ankle, float yaw, float speed, bool landing)
    {
        if (!isActiveAndEnabled) return;
        Vector3 fwd = Quaternion.Euler(0, yaw, 0) * Vector3.forward;
        float load = landing ? landLoadFactor : body.MoveBlend < 0.3f ? 1f : Mathf.Lerp(walkLoadFactor, runLoadFactor, body.GaitRun);
        // the sole's centre is a bit ahead of the ankle bone
        Vector3 c = ankle + fwd * (bootLength * 0.5f - 0.07f);
        float pressure = body.mass * 9.81f * load / (bootLength * bootWidth * 0.85f);
        float depth = Stamp(c, fwd, pressure);
        Planted?.Invoke(this, c, body.mass * 9.81f * load, Mathf.Max(depth, 0), speed);
        Stamped?.Invoke(this, c, fwd, pressure, body.mass * 9.81f * load, speed);
        if (depth >= 0) { PrintCount++; LastDepth = depth; if (logPrints) Debug.Log($"[Footprints] {(i == 0 ? "L" : "R")} {depth * 1000:0.0} mm at {c:F2} ({pressure / 1000:0} kPa)"); }
    }

    /// <summary>Press a boot print centred at <paramref name="c"/>, toe towards <paramref name="fwd"/>. Returns the
    /// deepest new sinkage (m), or -1 where there is no soil.</summary>
    public float Stamp(Vector3 c, Vector3 fwd, float pressure)
    {
        var w = SoilWorld.Instance;
        if (w == null || !w.Active || !w.ruts) return -1;
        var spec = w.FindBase(c.x, c.z)?.SpecAt(c.x, c.z);
        if (spec == null) return -1;
        var f = w.Field;
        float cell = f.cell;
        float a = bootLength / 2, b = bootWidth / 2, R = a + 0.06f;
        int ix0 = f.CellIndex(c.x - R), iz0 = f.CellIndex(c.z - R);
        int nx = f.CellIndex(c.x + R) - ix0 + 1, nz = f.CellIndex(c.z + R) - iz0 + 1;
        if (!f.Fetch(patch, ix0, iz0, nx, nz)) return -1;

        float k = spec.Stiffness(bootWidth), n = Mathf.Max(spec.n, 0.3f);
        float Sink(float p) => Mathf.Pow(Mathf.Max(p, 0) / k, 1f / n);
        Vector3 right = new Vector3(fwd.z, 0, -fwd.x);
        float removed = 0, deepest = 0, rimWeight = 0;
        int cells = nx * nz;
        // pass 1: press the sole
        for (int j = 0; j < nz; j++)
        for (int i = 0; i < nx; i++)
        {
            int idx = j * nx + i;
            float x = (ix0 + i + 0.5f) * cell - c.x, z = (iz0 + j + 0.5f) * cell - c.z;
            float u = x * fwd.x + z * fwd.z, v = x * right.x + z * right.z;
            float q = Shape(u, v, a, b);
            if (q > 1f) { if (q < 1.7f) rimWeight += RimWeight(q); continue; }
            // full pressure inside, falling off over the last ~20 % to the edge (no vertical wall)
            float edge = Mathf.SmoothStep(0, 1, (1f - q) / 0.25f);
            float lug = 1f - tread * 0.5f * (1 + Mathf.Sin(u / treadPitch * Mathf.PI * 2));
            float p = pressure * edge * Mathf.Lerp(1f, lug, Mathf.Clamp01((a - Mathf.Abs(u)) / 0.03f));
            if (p <= patch.sy[idx]) continue;
            float drop = Sink(p) - Sink(patch.sy[idx]);
            patch.sy[idx] = p;
            patch.h[idx] -= drop;
            patch.mark[idx] = Mathf.Max(patch.mark[idx], 0.8f * edge + 0.2f);
            removed += drop * cell * cell;
            deepest = Mathf.Max(deepest, drop);
        }
        // pass 2: the rim (what wasn't compacted)
        float pile = removed * (1f - spec.compaction);
        if (pile > 0 && rimWeight > 0)
        {
            float perWeight = pile / (rimWeight * cell * cell);
            for (int j = 0; j < nz; j++)
            for (int i = 0; i < nx; i++)
            {
                float x = (ix0 + i + 0.5f) * cell - c.x, z = (iz0 + j + 0.5f) * cell - c.z;
                float q = Shape(x * fwd.x + z * fwd.z, x * right.x + z * right.z, a, b);
                if (q <= 1f || q >= 1.7f) continue;
                int idx = j * nx + i;
                if (SoilField.IsRock(patch.sy[idx])) continue;
                patch.h[idx] += perWeight * RimWeight(q);
                patch.mark[idx] = Mathf.Max(patch.mark[idx], 0.5f);
            }
        }
        f.Store(patch);
        return deepest;
    }

    // Boot outline: a rounded rectangle (superellipse), heel a bit narrower than the toe. q <= 1 inside.
    static float Shape(float u, float v, float a, float b)
    {
        float bw = u < 0 ? b * 0.85f : b;
        float du = Mathf.Abs(u) / a, dv = Mathf.Abs(v) / bw;
        return Mathf.Pow(Mathf.Pow(du, 4) + Mathf.Pow(dv, 3), 1f / 3.5f);
    }

    static float RimWeight(float q) => Mathf.Sin(Mathf.Clamp01((q - 1f) / 0.7f) * Mathf.PI);
}
