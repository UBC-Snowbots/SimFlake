using UnityEngine;

/// <summary>
/// Boot prints in the deformable soil (<see cref="SoilWorld"/>; nothing happens on ground without soil or with ruts off).
/// Each time a foot comes down it presses a boot-shaped patch into the same height grid the wheels use, so the prints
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

    AstronautController body;
    Transform footL, footR, toeL, toeR;
    readonly bool[] down = new bool[2];
    readonly Vector3[] lastPrint = new Vector3[2];
    readonly Vector3[] lastPos = new Vector3[2];
    float landBoostUntil;
    readonly SoilField.Patch patch = new SoilField.Patch();

    float landSpeed;

    /// <summary>A foot came down: sole centre, load (N), print depth (m, 0 = no print), heel speed (m/s: 0.4 walking, the
    /// landing speed after a jump). For the sound model.</summary>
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
        FindFeet();
        if (TryGetComponent(out CharacterLook look)) look.Changed += FindFeet;   // a new skeleton (body type)
        if (body != null) body.Landed += v => { if (v > 1f) { landBoostUntil = Time.time + 0.15f; landSpeed = v; } };
    }

    void FindFeet()
    {
        var root = TryGetComponent(out CharacterLook look) && look.skeleton != null ? look.skeleton : transform;
        foreach (var t in root.GetComponentsInChildren<Transform>(true))
        {
            if (t.name == "Foot.L") footL = t; else if (t.name == "Foot.R") footR = t;
            else if (t.name == "Foot.L_end") toeL = t; else if (t.name == "Foot.R_end") toeR = t;
        }
    }

    void OnDestroy()
    {
        if (TryGetComponent(out CharacterLook look)) look.Changed -= FindFeet;
    }

    void LateUpdate()
    {
        if (footL == null || footR == null || body == null) return;
        Check(0, footL, toeL);
        Check(1, footR, toeR);
    }

    void Check(int i, Transform foot, Transform toe)
    {
        Vector3 p = foot.position;
        float speed = Time.deltaTime > 0 ? Vector3.Distance(p, lastPos[i]) / Time.deltaTime : 0;
        lastPos[i] = p;
        float above = p.y - GroundY(p);
        bool planted = body.Grounded && above < 0.06f && speed < 1.2f;
        if (planted && !down[i] && (p - lastPrint[i]).sqrMagnitude > 0.05f * 0.05f)
        {
            Vector3 fwd = toe != null ? toe.position - p : body.transform.forward;
            fwd.y = 0;
            if (fwd.sqrMagnitude < 1e-6f) fwd = body.transform.forward;
            fwd.Normalize();
            float load = Time.time < landBoostUntil ? landLoadFactor : walkLoadFactor;
            // the sole's centre is a bit ahead of the ankle bone
            Vector3 c = p + fwd * (bootLength * 0.5f - 0.1f);
            float pressure = body.mass * 9.81f * load / (bootLength * bootWidth * 0.85f);
            float depth = Stamp(c, fwd, pressure);
            float heel = Time.time < landBoostUntil ? landSpeed : 0.4f;
            Planted?.Invoke(this, c, body.mass * 9.81f * load, Mathf.Max(depth, 0), heel);
            Stamped?.Invoke(this, c, fwd, pressure, body.mass * 9.81f * load, heel);
            if (depth >= 0) { PrintCount++; LastDepth = depth; if (logPrints) Debug.Log($"[Footprints] {(i == 0 ? "L" : "R")} {depth * 1000:0.0} mm at {c:F2} ({pressure / 1000:0} kPa)"); }
            lastPrint[i] = p;
        }
        down[i] = planted || (down[i] && above < 0.1f);
    }

    static float GroundY(Vector3 p)
    {
        var w = SoilWorld.Instance;
        if (w != null && w.Active)
        {
            float h = w.SurfaceHeight(p);
            if (!float.IsNaN(h)) return h;
        }
        return Physics.Raycast(p + Vector3.up * 0.5f, Vector3.down, out var hit, 1.5f, ~0, QueryTriggerInteraction.Ignore) ? hit.point.y : p.y - 1;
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
