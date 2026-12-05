using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Stones on and in the ground, everywhere, without tens of thousands of objects in the scene: they exist only around
/// the rovers (and the main camera) and are the same every run. Each patch of ground works out its stones from its
/// position and the seed, so driving away and back finds them where they were; loose stones that were pushed stay
/// where they ended up.
///
/// How many and how big: the rock size-frequency law used for Mars landing sites (Golombek and Rapp 1997; Golombek et
/// al. 2021): the fraction of ground covered by rocks of diameter D or more is F(D) = k exp(-q D), q = 1.79 + 0.152 / k,
/// where k is the rock abundance (2 % Phoenix, 3 % InSight, 5 % Spirit, 7 % Viking 1). k and the largest stone are set
/// per soil (<see cref="soils"/>); stones under <see cref="minDiameter"/> are left to the ground texture.
///
/// Two kinds: embedded stones (most of them: a fixed collider, part buried) and loose ones (a Rigidbody that wakes
/// when something touches it: wheels kick them, ride over them, or push them along).
///
/// On soil (a <see cref="SoilWorld"/> that is on), the wheels meet every stone through the tyre model (rubber squash,
/// tread, a contact patch) instead of the rigid PhysX contact: such stones go on layer SoilStone, which the wheels' layer
/// ignores; the chassis, lidar, cameras and everything else still see their colliders. Stones up to
/// <see cref="stampMaxHeight"/> tall and at least 3 soil cells across are stamped into the soil grid (the cells under a stone
/// take the height of its collider and become rock); taller ones, and the scene's <see cref="boulders"/>, are met by rays
/// from the axle (WheelSoilModel). A wheel pushing on a stone presses it into the soil as a footing
/// (<see cref="SoilField.SettleRocks"/>): in sand it goes in, on hardpack the crust carries it.
/// Loose stones at rest are in the tyre model too (kinematic); a wheel pushing one sideways harder than the soil holds it
/// frees it (<see cref="Freed"/>, leaving its dent): it becomes a Rigidbody that the tread shoves (still through the tyre
/// model, the wheels' colliders ignore loose stones on soil), and goes back into the soil once it is at rest.
///
/// A loose stone that has been touched is a Rigidbody. On soil it rests on the surface you see (terrain + relief), not on
/// the terrain collider: that is the plain terrain, up to ~10 cm off the visible relief, so a woken stone used to pop out
/// of the ground (under a wheel: a 30 m/s2 jolt on the rover) or sink into it. Its ground is a 10 x 10 m heightfield of
/// the visible surface around the rover (<see cref="UpdateGround"/>, layer StoneGround, which only loose stones (layer
/// LooseStone) collide with), computed on a worker thread and moved along as the rover drives. A woken stone inside it
/// ignores the terrain collider; outside it (rare: kicked far, or left behind) it falls back to the terrain collider.
/// </summary>
public class StoneField : MonoBehaviour, SoilField.IRockSource
{
    [Serializable]
    public class SoilStones
    {
        public GroundSpec soil;
        [Tooltip("Fraction of the ground covered by rocks (k). Mars sites: 0.02-0.07 plains, 0.2 rocky.")]
        public float rockAbundance = 0.03f;
        [Tooltip("Largest stone on this soil (m). Bigger rocks are the scene's boulders.")]
        public float maxDiameter = 0.15f;
        [Range(0, 1), Tooltip("Share of stones lying loose on the surface (the rest are embedded).")]
        public float looseFraction = 0.3f;
    }

    public SoilStones[] soils;
    [Tooltip("Stone meshes about 1 m across with a convex MeshCollider: small set for stones, big set from bigMeshFrom up.")]
    public GameObject[] stonePrefabs, rockPrefabs;
    public float minDiameter = 0.05f;
    [Tooltip("Stones up to this size appear within nearRadius; larger ones within farRadius (cameras and lidar see them from further).")]
    public float bigFrom = 0.15f;
    public float nearRadius = 9f, farRadius = 30f;
    public float bigMeshFrom = 0.3f;
    public int seed = 2027;
    [Tooltip("Upper limit of stones alive at once.")]
    public int maxStones = 3000;
    public float rockDensity = 2300f;
    [Tooltip("x, z, radius (m): no stones here (start lane, task points).")]
    public Vector3[] clearZones;
    [Tooltip("Also keep stones around the main camera (for looking around with the spectator camera).")]
    public bool aroundMainCamera = true;
    [Tooltip("On soil, wheels meet the stones through the tyre model: stamped into the soil grid, or by rays (player flag --stones-physx: all PhysX).")]
    public bool stampInSoil = true;
    [Tooltip("Only stones standing up to this high above the ground are stamped (m). The soil model sees the ground as a height map under " +
             "the lower part of the tyre: a step taller than ~0.8 x the wheel radius would not be felt (mini rover wheel 65 mm).")]
    public float stampMaxHeight = 0.05f;
    [Tooltip("On soil, wheels meet the stones that are not stamped (taller ones) and the scene's boulders through the tyre model too, by rays " +
             "(player flag --no-rock-rays: the PhysX contact instead).")]
    public bool rockRays = true;

    [Tooltip("Boulders placed in the scene (static colliders) that wheels meet through the tyre model on soil. Empty = a sibling named Boulders...")]
    public Transform boulders;

    public int Alive { get; private set; }
    /// <summary>Embedded stones the wheels meet by the tyre's rays (too tall, or too small, to stamp).</summary>
    public int RayRocks { get; private set; }
    /// <summary>Loose stones pushed out of the soil by a wheel, and put back into it once they came to rest (for logs).</summary>
    public int Freeings { get; private set; }
    public int Recaptures { get; private set; }
    /// <summary>Embedded stones stamped into the soil grid right now.</summary>
    public int Stamped { get; private set; }

    class Stone { public GameObject go; public Rigidbody rb; public Collider col; public int pool; public Vector3 home; public float d, ground, weight, carried; public bool stamped, inField, onGround; public Vector3[] hull; }
    class Cell { public List<Stone> stones = new List<Stone>(); public bool big; public int cx, cz; }
    struct Moved { public Vector3 p; public Quaternion r; public float carried; }

    readonly Dictionary<long, Cell> cells = new Dictionary<long, Cell>();
    readonly Dictionary<long, Dictionary<int, Moved>> moved = new Dictionary<long, Dictionary<int, Moved>>();
    readonly Dictionary<int, Stack<GameObject>> pools = new Dictionary<int, Stack<GameObject>>();
    // where stones are kept: each rover (full radii, physics) and the main camera (radii x CameraRadiusScale)
    struct Focus { public Vector3 p; public float scale; }
    readonly List<Focus> focus = new List<Focus>();
    /// <summary>Runtime performance knob: scales nearRadius / farRadius round the main camera (1 = as set, 0 = no stones
    /// round the camera, only round the rovers). Rovers always keep the full radii (their wheels and lidar need them).</summary>
    public static float CameraRadiusScale = 1f;
    readonly List<long> scratch = new List<long>();
    SoilTerrain[] terrains;
    MotorController[] rovers;
    float[] smallDensity, bigDensity;       // stones per m2, per soil
    float smallMax, bigMax;
    float[] stoneH, rockH;                  // mesh height for 1 m width
    float nextScan;
    const float SmallCell = 3f, BigCell = 10f;
    readonly List<Stone> pending = new List<Stone>();
    readonly Dictionary<Mesh, Vector3[]> hulls = new Dictionary<Mesh, Vector3[]>();
    readonly Dictionary<GameObject, Stone> byGo = new Dictionary<GameObject, Stone>();
    readonly Dictionary<Collider, Stone> byCol = new Dictionary<Collider, Stone>();
    readonly HashSet<Stone> woken = new HashSet<Stone>();
    SoilWorld soilWorld;

    void Start()
    {
        // --no-stones: switch the stones off in a player (to compare), --stone-abundance 2: twice as many
        var args = new List<string>(Environment.GetCommandLineArgs());
        if (args.Contains("--no-stones")) { enabled = false; return; }
        if (args.Contains("--stones-physx")) stampInSoil = false;
        if (args.Contains("--no-rock-rays")) rockRays = false;                // taller stones and boulders: PhysX contact as before
        if (args.Contains("--no-stone-sinking")) SoilField.RockSinking = false; // stones never pressed into the soil
        int ai = args.IndexOf("--stone-abundance");
        if (ai >= 0 && ai + 1 < args.Count && float.TryParse(args[ai + 1], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float mul))
            foreach (var so in soils) so.rockAbundance *= mul;
        // --stone-loose-scale 0: no loose stones (all embedded), 2: twice the loose share (capped at all of them)
        ai = args.IndexOf("--stone-loose-scale");
        if (ai >= 0 && ai + 1 < args.Count && float.TryParse(args[ai + 1], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float ls))
            foreach (var so in soils) so.looseFraction = Mathf.Clamp01(so.looseFraction * ls);
        terrains = FindObjectsOfType<SoilTerrain>();
        rovers = FindObjectsOfType<MotorController>();
        if (soils == null || soils.Length == 0 || stonePrefabs == null || stonePrefabs.Length == 0 || terrains.Length == 0) { enabled = false; return; }
        if (rockPrefabs == null || rockPrefabs.Length == 0) rockPrefabs = stonePrefabs;
        smallDensity = new float[soils.Length]; bigDensity = new float[soils.Length];
        for (int i = 0; i < soils.Length; i++)
        {
            smallDensity[i] = Count(soils[i].rockAbundance, minDiameter, Mathf.Min(bigFrom, soils[i].maxDiameter));
            bigDensity[i] = Count(soils[i].rockAbundance, bigFrom, soils[i].maxDiameter);
            smallMax = Mathf.Max(smallMax, smallDensity[i]); bigMax = Mathf.Max(bigMax, bigDensity[i]);
        }
        stoneH = Heights(stonePrefabs); rockH = Heights(rockPrefabs);
        soilWorld = SoilWorld.Instance;
        if (soilWorld != null) { soilWorld.Rebuilt += Restamp; if (stampInSoil) soilWorld.Rocks = this; }
        BoulderLayers(SoilOn);
        Scan(true);
    }

    void OnDestroy()
    {
        if (wheelsIgnoredLoose != null && DriveWheel.WheelLayer >= 0 && LooseLayer >= 0) Physics.IgnoreLayerCollision(DriveWheel.WheelLayer, LooseLayer, wheelsIgnoredLoose.Value);
        if (groundData != null) Destroy(groundData);
        if (soilWorld == null) return;
        soilWorld.Rebuilt -= Restamp;
        if (soilWorld.Rocks == (SoilField.IRockSource)this) soilWorld.Rocks = null;
    }

    bool SoilOn => stampInSoil && soilWorld != null && soilWorld.Active;

    /// <summary>On soil every embedded stone meets the wheels through the tyre model (layer SoilStone): stamped into the grid if it
    /// is not too tall and at least 3 soil cells across, else by the tyre's rays. Needs synced transforms (bounds).</summary>
    void Decide(Stone st, bool soil)
    {
        bool tyre = soil && (st.rb == null || st.rb.isKinematic) && st.col != null;     // embedded, or loose and at rest
        bool stamp = tyre && st.d >= 3f * soilWorld.Current.cell && st.col.bounds.max.y - st.ground <= stampMaxHeight;
        if (!rockRays) tyre = stamp;
        if (stamp != st.stamped) Stamped += stamp ? 1 : -1;
        RayRocks += (tyre && !stamp ? 1 : 0) - (st.inField && !st.stamped ? 1 : 0);
        var field = soilWorld != null ? soilWorld.Field : null;
        if (st.inField && field != null) st.carried = Mathf.Max(st.carried, field.RemoveRock(st.col));
        st.stamped = stamp; st.inField = tyre;
        int layer = tyre ? DriveWheel.StoneLayer : st.rb != null ? LooseLayer : 0;
        if (layer >= 0 && st.col != null && st.col.gameObject.layer != layer) st.col.gameObject.layer = layer;
        if (tyre) field.AddRock(st.col, st.carried, st.weight, stamp, loose: st.rb != null);
    }

    // a loose stone leaves the tyre model (it was pushed out, or something else touched it): back to a PhysX body
    void TakeOut(Stone st, bool unstamp)
    {
        if (!st.inField) return;
        if (unstamp && soilWorld != null && soilWorld.Field != null) st.carried = Mathf.Max(st.carried, soilWorld.Field.RemoveRock(st.col, unstamp: true));
        if (st.stamped) Stamped--; else RayRocks--;
        st.stamped = st.inField = false;
        if (LooseLayer >= 0) st.col.gameObject.layer = LooseLayer;
    }

    /// <summary>A wheel pushed a loose stone sideways harder than the soil holds it (<see cref="SoilField.SettleRocks"/>, which
    /// has already taken it out of the grid): it becomes a Rigidbody, moving off with that push.</summary>
    public void Freed(Collider c, Vector3 push)
    {
        if (c == null || !byCol.TryGetValue(c, out var st) || st.rb == null) return;
        TakeOut(st, false);
        Freeings++;
        st.rb.isKinematic = false; st.rb.WakeUp();     // from here the tread's rays shove it (WheelSoilModel.ShoveLooseRocks)
        woken.Add(st);
    }

    // On soil, loose stones moving freely meet the wheels through the tyre model too (rays, WheelSoilModel.ShoveLooseRocks):
    // the wheels' colliders ignore them. Else the PhysX contact (and LooseStone wakes them on touch).
    bool? wheelsIgnoredLoose;
    void WheelsMeetLooseStones(bool on)
    {
        int wl = DriveWheel.WheelLayer, ll = LooseLayer;
        if (wl < 0 || ll < 0) return;
        if (wheelsIgnoredLoose == null) wheelsIgnoredLoose = Physics.GetIgnoreLayerCollision(wl, ll);
        Physics.IgnoreLayerCollision(wl, ll, on);
    }

    // The scene's boulders (UrcSiteBuilder: "Boulders (from the aerial photo)") meet the wheels by the tyre's rays on soil too.
    Collider[] boulderCols;
    void BoulderLayers(bool soil)
    {
        if (boulderCols == null)
        {
            if (boulders == null && transform.parent != null)
                foreach (Transform t in transform.parent) if (t.name.StartsWith("Boulders")) { boulders = t; break; }
            boulderCols = boulders != null ? boulders.GetComponentsInChildren<Collider>(true) : new Collider[0];
        }
        WheelsMeetLooseStones(soil && rockRays);
        int layer = soil && rockRays ? DriveWheel.StoneLayer : 0;
        if (layer < 0) return;
        foreach (var c in boulderCols) if (c != null && c.gameObject.layer != layer) c.gameObject.layer = layer;
    }

    /// <summary>A wheel pressed a stamped stone further into the soil (<see cref="SoilField.SettleRocks"/>): move it down with its cells.</summary>
    public void Sunk(Collider c, float dz)
    {
        if (c == null || !byCol.TryGetValue(c, out var st)) return;
        st.go.transform.position += Vector3.down * dz;
        st.ground -= dz;
    }

    void StampPending()
    {
        if (pending.Count == 0) return;
        bool soil = SoilOn;
        if (soil) Physics.SyncTransforms();         // the stones were just moved: bounds and raycasts need PhysX to know
        foreach (var st in pending) Decide(st, soil);
        pending.Clear();
    }

    // soil quality changed (or soil switched off): the grid is new, cell sizes may differ
    void Restamp()
    {
        if (soilWorld == null || !soilWorld.Active)
            foreach (var st in woken) if (st.onGround) { IgnoreTerrains(st, false); st.onGround = false; }     // back on the terrain collider
        bool soil = SoilOn;
        if (soil) Physics.SyncTransforms();
        foreach (var c in cells.Values) foreach (var st in c.stones) if (st.rb == null || st.rb.isKinematic) Decide(st, soil);
        BoulderLayers(soil);
    }

    void FixedUpdate()
    {
        // woken loose stones: on the visible-surface ground where it reaches, else on the terrain collider
        if (woken.Count == 0) return;
        float reach = GroundHalf - 0.3f;
        bool soilOn = SoilOn;
        foreach (var st in woken)
        {
            // come to rest on soil: back into the tyre model (kinematic, pressed into the soil by wheels, pushed out again)
            // (not while a wheel is next to it: stamped back into the grid, the ground would jump up under the tyre)
            if (soilOn && st.rb != null && !st.rb.isKinematic && st.rb.IsSleeping() && st.go.activeInHierarchy)
            {
                if (DriveWheel.WheelLayer < 0 || Physics.OverlapSphereNonAlloc(st.col.bounds.center, st.col.bounds.extents.magnitude + 0.05f, wheelProbe, 1 << DriveWheel.WheelLayer, QueryTriggerInteraction.Ignore) == 0)
                    resting.Add(st);
                continue;
            }
            if (st.rb == null || st.rb.isKinematic || st.rb.IsSleeping() || !st.go.activeInHierarchy) continue;
            var p = st.rb.position;
            var t = TerrainAt(p.x, p.z);
            if (t == null) continue;
            bool inside = groundReady && Mathf.Abs(p.x - groundCentre.x) < reach && Mathf.Abs(p.z - groundCentre.y) < reach;
            float below = st.col.bounds.min.y;
            if (inside != st.onGround)
            {
                IgnoreTerrains(st, inside);
                st.onGround = inside;
                // the two grounds differ by the relief: a stone that would start under its new ground is lifted onto it
                float g = inside ? Surface(t, p.x, p.z) : t.BaseHeight(p.x, p.z);
                if (below < g) st.rb.position = p + Vector3.up * (g - below + 0.001f);
            }
            else if (below < Surface(t, p.x, p.z) - Mathf.Max(1f, st.d))
            {
                // fell through its ground somehow: put it back on top
                st.rb.position = p + Vector3.up * (Surface(t, p.x, p.z) - below + 0.01f);
                st.rb.velocity = Vector3.zero; st.rb.angularVelocity = Vector3.zero;
                Debug.LogWarning($"[StoneField] a loose stone fell through the ground at ({p.x:F1}, {p.z:F1}); put back");
            }
        }
        foreach (var st in resting)
        {
            woken.Remove(st);
            if (st.onGround) { IgnoreTerrains(st, false); st.onGround = false; }
            st.rb.isKinematic = true;
            var p = st.rb.position;
            var t = TerrainAt(p.x, p.z);
            if (t != null) st.ground = Surface(t, p.x, p.z);
            Decide(st, true);
            Recaptures++;
        }
        resting.Clear();
    }
    readonly List<Stone> resting = new List<Stone>();
    readonly Collider[] wheelProbe = new Collider[1];

    // ---- loose stones' ground: a heightfield of the visible surface (terrain + relief) around the rover ----
    /// <summary>Layer of loose stones, and of their ground: the ground collides with loose stones only (layer matrix).</summary>
    public static int LooseLayer => LayerMask.NameToLayer("LooseStone");
    public static int GroundLayer => LayerMask.NameToLayer("StoneGround");
    const int GroundRes = 257;
    const float GroundStep = 0.04f;
    static float GroundHalf => (GroundRes - 1) * GroundStep * 0.5f;
    GameObject groundGo;
    TerrainData groundData;
    Vector2 groundCentre, jobCentre;
    bool groundReady;
    System.Threading.Tasks.Task<float[]> groundJob;

    void UpdateGround()
    {
        bool on = soilWorld != null && soilWorld.Active && GroundLayer >= 0 && LooseLayer >= 0;
        if (!on)
        {
            if (groundGo != null && groundGo.activeSelf) groundGo.SetActive(false);
            groundReady = false;
            return;
        }
        // lazy: the ground (~7 ms to apply) is only built / moved while a loose stone is moving freely (or asleep but
        // not yet recaptured). Meanwhile the last one stays where it is: it is the static visible surface, so still right
        // there, and FixedUpdate keeps a stone outside it on the terrain colliders.
        bool needed = GroundNeeded();
        if (groundJob != null)
        {
            if (!groundJob.IsCompleted) return;
            if (needed && groundJob.Status == System.Threading.Tasks.TaskStatus.RanToCompletion) ApplyGround(groundJob.Result);
            groundJob = null;
        }
        if (!needed) return;
        Vector3 f;
        MotorController r = null;
        foreach (var m in rovers) if (m != null && m.isActiveAndEnabled) { r = m; break; }
        if (r != null) f = RoverPosition(r);
        else if (Camera.main != null) f = Camera.main.transform.position;
        else return;
        if (groundReady && Mathf.Abs(f.x - groundCentre.x) < 2.5f && Mathf.Abs(f.z - groundCentre.y) < 2.5f) return;
        // new centre on the sample grid, so the surface doesn't shift by a fraction of a sample when it moves
        jobCentre = new Vector2(Mathf.Round(f.x / GroundStep) * GroundStep, Mathf.Round(f.z / GroundStep) * GroundStep);
        var ts = terrains;
        float x0 = jobCentre.x - GroundHalf, z0 = jobCentre.y - GroundHalf;
        // a terrain reads its arrays on first use, through the Unity API: do that here, on the main thread
        foreach (var t in ts)
        {
            if (t == null || t.Terrain == null) continue;
            Vector3 tp = t.transform.position, sz = t.Terrain.terrainData.size;
            if (tp.x <= x0 + 2 * GroundHalf && tp.x + sz.x >= x0 && tp.z <= z0 + 2 * GroundHalf && tp.z + sz.z >= z0) t.Init();
        }
        // BaseHeight / Roughness / SoilNoise only read arrays built at start: safe on a worker thread
        groundJob = System.Threading.Tasks.Task.Run(() =>
        {
            var h = new float[GroundRes * GroundRes];
            SoilTerrain last = null;
            for (int j = 0; j < GroundRes; j++)
            for (int i = 0; i < GroundRes; i++)
            {
                float x = x0 + i * GroundStep, z = z0 + j * GroundStep;
                if (last == null || !last.Contains(x, z)) { last = null; foreach (var t in ts) if (t != null && t.Contains(x, z)) { last = t; break; } }
                if (last == null) { h[j * GroundRes + i] = float.NaN; continue; }
                last.Roughness(x, z, out float rf, out float rc);
                h[j * GroundRes + i] = last.BaseHeight(x, z) + SoilNoise.Relief(x, z, rf, rc);
            }
            return h;
        });
    }

    // a woken loose stone is a free Rigidbody (Woke / Freed): it needs the ground until it is recaptured (kinematic again)
    bool GroundNeeded()
    {
        foreach (var st in woken) if (st.rb != null && !st.rb.isKinematic && st.go != null && st.go.activeInHierarchy) return true;
        return false;
    }

    void ApplyGround(float[] h)
    {
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        float lo = float.MaxValue, hi = float.MinValue;
        foreach (float v in h) if (!float.IsNaN(v)) { lo = Mathf.Min(lo, v); hi = Mathf.Max(hi, v); }
        if (lo > hi) return;        // nowhere on soil
        if (groundGo == null)
        {
            groundGo = new GameObject("Stone ground (visible surface for loose stones)") { layer = GroundLayer };
            groundGo.transform.SetParent(transform, false);
            groundData = new TerrainData { heightmapResolution = GroundRes };
            var tc = groundGo.AddComponent<TerrainCollider>();
            tc.terrainData = groundData;
            var src = terrains.Length > 0 && terrains[0] != null && terrains[0].Collider != null ? terrains[0].Collider.sharedMaterial : null;
            tc.sharedMaterial = src;
        }
        float y0 = lo - 0.5f, range = hi - lo + 1f;
        groundData.size = new Vector3((GroundRes - 1) * GroundStep, range, (GroundRes - 1) * GroundStep);
        var a = new float[GroundRes, GroundRes];
        for (int j = 0; j < GroundRes; j++)
        for (int i = 0; i < GroundRes; i++)
        {
            float v = h[j * GroundRes + i];
            a[j, i] = float.IsNaN(v) ? 0f : (v - y0) / range;       // off the soil: far below, never touched
        }
        groundData.SetHeights(0, 0, a);
        groundGo.transform.SetPositionAndRotation(new Vector3(jobCentre.x - GroundHalf, y0, jobCentre.y - GroundHalf), Quaternion.identity);
        if (!groundGo.activeSelf) groundGo.SetActive(true);
        groundCentre = jobCentre;
        if (!groundReady && groundApplies == 0)
            Debug.Log($"[StoneField] loose stones' ground ready: {2 * GroundHalf:F1} m square at {GroundStep * 100:F0} cm, applied in {(System.Diagnostics.Stopwatch.GetTimestamp() - t0) * 1000.0 / System.Diagnostics.Stopwatch.Frequency:F1} ms");
        groundApplies++;
        groundReady = true;
    }
    int groundApplies;

    /// <summary>A loose stone was touched and is now a Rigidbody (<see cref="LooseStone"/>): on soil it leaves the terrain collider.</summary>
    public void Woke(LooseStone ls)
    {
        if (!byGo.TryGetValue(ls.gameObject, out var st)) return;
        TakeOut(st, true);              // touched by something other than a wheel (chassis, another stone): out of the soil grid
        woken.Add(st);                  // FixedUpdate puts it on its ground
    }

    void IgnoreTerrains(Stone st, bool ignore)
    {
        if (st.col == null) return;
        foreach (var t in terrains) if (t != null && t.Collider != null) Physics.IgnoreCollision(st.col, t.Collider, ignore);
    }

    // the stone's shape as points (collider mesh vertices, at most ~48), local to the collider; for LooseReport
    Vector3[] Hull(Collider col)
    {
        Mesh mesh = col is MeshCollider mc ? mc.sharedMesh : null;
        if (mesh != null && hulls.TryGetValue(mesh, out var cached)) return cached;
        var pts = new List<Vector3>();
        if (mesh != null && mesh.isReadable)
        {
            var seen = new HashSet<Vector3>();
            foreach (var v in mesh.vertices) if (seen.Add(v)) pts.Add(v);
            if (pts.Count > 48) { var thin = new List<Vector3>(); int step = Mathf.CeilToInt(pts.Count / 48f); for (int i = 0; i < pts.Count; i += step) thin.Add(pts[i]); pts = thin; }
        }
        if (pts.Count < 4)
        {
            Bounds b = mesh != null ? mesh.bounds : new Bounds(Vector3.zero, Vector3.one);
            pts.Clear();
            for (int i = 0; i < 8; i++) pts.Add(b.center + Vector3.Scale(b.extents, new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1)));
        }
        var arr = pts.ToArray();
        if (mesh != null) hulls[mesh] = arr;
        return arr;
    }

    /// <summary>For tests: loose stones that were moved, how far, and how their lowest point sits against the soil surface
    /// (negative = sunk into it). On soil it should be a few mm at most.</summary>
    public string LooseReport()
    {
        var field = soilWorld != null && soilWorld.Active ? soilWorld.Field : null;
        int moved = 0, awakeCount = 0; float maxMove = 0, sumMove = 0, minGap = float.MaxValue, maxGap = float.MinValue, sumGap = 0; int gaps = 0;
        foreach (var c in cells.Values)
            foreach (var st in c.stones)
            {
                if (st.rb == null) continue;
                if (!st.rb.isKinematic && !st.rb.IsSleeping()) awakeCount++;
                float dm = Vector3.Distance(st.go.transform.position, st.home);
                if (dm < 0.03f) continue;
                moved++; sumMove += dm; maxMove = Mathf.Max(maxMove, dm);
                if (field == null || st.inField) continue;      // in the tyre model: the grid there is the stone itself
                st.hull ??= Hull(st.col);
                float gap = float.MaxValue;
                foreach (var lv in st.hull)
                {
                    var wp = st.col.transform.TransformPoint(lv);
                    float h = field.PeekHeight(wp.x, wp.z);
                    if (!float.IsNaN(h)) gap = Mathf.Min(gap, wp.y - h);
                }
                if (gap == float.MaxValue) continue;
                minGap = Mathf.Min(minGap, gap); maxGap = Mathf.Max(maxGap, gap); sumGap += gap; gaps++;
            }
        if (moved == 0) return "no loose stone moved";
        return string.Format(System.Globalization.CultureInfo.InvariantCulture,
            "{0} loose stones moved (mean {1:F2} m, max {2:F2} m), {3} awake; lowest point vs soil surface: mean {4:F1} mm, from {5:F1} to {6:F1} mm",
            moved, sumMove / moved, maxMove, awakeCount, gaps > 0 ? sumGap / gaps * 1000 : 0, gaps > 0 ? minGap * 1000 : 0, gaps > 0 ? maxGap * 1000 : 0);
    }

    /// <summary>Stamped stones whose collider bounds overlap the rectangle (asked by the soil grid for each new tile).</summary>
    public void Overlapping(float x0, float z0, float x1, float z1, List<Collider> into)
    {
        for (int b = 0; b < 2; b++)
        {
            bool big = b == 1;
            float size = big ? BigCell : SmallCell, m = big ? 0.5f : 0.2f;     // a stone's bounds reach past its cell by up to half its size
            int ca = Mathf.FloorToInt((x0 - m) / size), cb = Mathf.FloorToInt((x1 + m) / size);
            int cc = Mathf.FloorToInt((z0 - m) / size), cd = Mathf.FloorToInt((z1 + m) / size);
            for (int cz = cc; cz <= cd; cz++)
            for (int cx = ca; cx <= cb; cx++)
            {
                if (!cells.TryGetValue(Key(big, cx, cz), out var cell)) continue;
                foreach (var st in cell.stones)
                {
                    if (!st.stamped) continue;
                    var bb = st.col.bounds;
                    if (bb.max.x >= x0 && bb.min.x <= x1 && bb.max.z >= z0 && bb.min.z <= z1) into.Add(st.col);
                }
            }
        }
    }

    static float[] Heights(GameObject[] prefabs)
    {
        var h = new float[prefabs.Length];
        for (int i = 0; i < h.Length; i++) { var mf = prefabs[i].GetComponentInChildren<MeshFilter>(); h[i] = mf != null ? mf.sharedMesh.bounds.size.y : 0.5f; }
        return h;
    }

    static float Q(float k) => 1.79f + 0.152f / Mathf.Max(k, 1e-4f);

    /// <summary>Stones per m2 with diameter between d0 and d1 for rock abundance k: -dF/dD divided by one stone's area.</summary>
    public static float Count(float k, float d0, float d1)
    {
        if (d1 <= d0 || k <= 0) return 0;
        float q = Q(k), sum = 0; const int n = 64;
        for (int i = 0; i < n; i++)
        {
            float d = d0 + (d1 - d0) * (i + 0.5f) / n;
            sum += k * q * Mathf.Exp(-q * d) / (Mathf.PI * d * d / 4f);
        }
        return sum * (d1 - d0) / n;
    }

    /// <summary>Look for rovers again (one was swapped for another at runtime).</summary>
    public void FindRovers() { rovers = FindObjectsOfType<MotorController>(); roverRoots.Clear(); }

    void Update()
    {
        UpdateGround();
        if (Time.time < nextScan) return;
        nextScan = Time.time + 0.2f;
        Scan(false);
    }

    void Scan(bool all)
    {
        focus.Clear();
        // a multiplayer client's rover is frozen (its scripts off) but shown where the host's is: its stones are needed there
        foreach (var r in rovers)
            if (r != null && (r.isActiveAndEnabled || (SimFlake.Net.NetSession.IsClient && r.gameObject.activeInHierarchy)))
                focus.Add(new Focus { p = RoverPosition(r), scale = 1f });
        float camScale = CameraRadiusScale;
        if (aroundMainCamera && camScale > 0 && Camera.main != null) focus.Add(new Focus { p = Camera.main.transform.position, scale = camScale });
        // drop patches nobody is near (a little further out than where they appear, so they don't flicker)
        scratch.Clear();
        foreach (var kv in cells) if (!Near(kv.Value, 1.25f)) scratch.Add(kv.Key);
        foreach (long key in scratch) Release(key);
        int budget = all ? int.MaxValue : 250;      // stones per scan, so a fast drive doesn't hitch
        foreach (var f in focus)
        {
            budget = Fill(f.p, f.scale, false, budget);
            budget = Fill(f.p, f.scale, true, budget);
        }
        StampPending();
    }

    // ---------------------------------------------------------------- multiplayer (claude/multiplayer.md)
    // A stone is known everywhere by its patch key and its index in the patch (patches are built the same way on every
    // machine with the same soil quality).

    /// <summary>Loose stones that are free Rigidbodies now (moving or about to settle): patch key, index, transform.</summary>
    public void NetMoving(List<(long cell, int index, Transform t)> into)
    {
        into.Clear();
        foreach (var kv in cells)
        {
            var c = kv.Value;
            for (int i = 0; i < c.stones.Count; i++)
            {
                var st = c.stones[i];
                if (st.rb != null && !st.rb.isKinematic && st.go.activeSelf) into.Add((kv.Key, i, st.go.transform));
            }
        }
    }

    /// <summary>The live stone with this identity, or null (its patch isn't built here).</summary>
    public Transform NetStone(long cell, int index) =>
        cells.TryGetValue(cell, out var c) && index >= 0 && index < c.stones.Count ? c.stones[index].go.transform : null;

    /// <summary>Put a stone where the host has it: now if its patch is built here, else when it is.</summary>
    public void NetPlace(long cell, int index, Vector3 p, Quaternion r)
    {
        var t = NetStone(cell, index);
        if (t != null) { t.SetPositionAndRotation(p, r); return; }
        if (!moved.TryGetValue(cell, out var m)) moved[cell] = m = new Dictionary<int, Moved>();
        m[index] = new Moved { p = p, r = r };
    }

    /// <summary>Every stone away from where it was made (built patches and remembered ones): for a player who joins.</summary>
    public void NetMovedStones(List<(long cell, int index, Vector3 p, Quaternion r)> into)
    {
        into.Clear();
        foreach (var kv in cells)
            for (int i = 0; i < kv.Value.stones.Count; i++)
            {
                var st = kv.Value.stones[i];
                var t = st.go.transform;
                if ((t.position - st.home).sqrMagnitude > 1e-6f) into.Add((kv.Key, i, t.position, t.rotation));
            }
        foreach (var kv in moved)
            if (!cells.ContainsKey(kv.Key))
                foreach (var m in kv.Value) into.Add((kv.Key, m.Key, m.Value.p, m.Value.r));
    }

    // each rover's moving root body, cached (looked up again if it was destroyed)
    readonly Dictionary<MotorController, Transform> roverRoots = new Dictionary<MotorController, Transform>();
    Vector3 RoverPosition(MotorController r)
    {
        if (!roverRoots.TryGetValue(r, out var root) || root == null)
        {
            root = r.transform;
            foreach (var b in r.GetComponentsInChildren<ArticulationBody>()) if (b.isRoot) { root = b.transform; break; }
            roverRoots[r] = root;
        }
        return root.position;
    }

    bool Near(Cell c, float factor)
    {
        float size = c.big ? BigCell : SmallCell, r0 = (c.big ? farRadius : nearRadius) * factor;
        var p = new Vector2((c.cx + 0.5f) * size, (c.cz + 0.5f) * size);
        foreach (var f in focus)
        {
            float radius = r0 * f.scale + size;
            if ((new Vector2(f.p.x, f.p.z) - p).sqrMagnitude < radius * radius) return true;
        }
        return false;
    }

    static long Key(bool big, int cx, int cz) => ((long)(big ? 1 : 0) << 62) | ((long)(cx & 0x3FFFFFFF) << 30) | (long)(cz & 0x3FFFFFFF);

    int Fill(Vector3 f, float scale, bool big, int budget)
    {
        float size = big ? BigCell : SmallCell, radius = (big ? farRadius : nearRadius) * scale;
        if ((big ? bigMax : smallMax) <= 0) return budget;
        int x0 = Mathf.FloorToInt((f.x - radius) / size), x1 = Mathf.FloorToInt((f.x + radius) / size);
        int z0 = Mathf.FloorToInt((f.z - radius) / size), z1 = Mathf.FloorToInt((f.z + radius) / size);
        for (int cz = z0; cz <= z1 && budget > 0; cz++)
        for (int cx = x0; cx <= x1 && budget > 0; cx++)
        {
            float dx = (cx + 0.5f) * size - f.x, dz = (cz + 0.5f) * size - f.z;
            if (dx * dx + dz * dz > radius * radius) continue;
            long key = Key(big, cx, cz);
            if (cells.ContainsKey(key)) continue;
            budget -= Build(key, big, cx, cz);
        }
        return budget;
    }

    SoilTerrain TerrainAt(float x, float z)
    {
        foreach (var t in terrains) if (t != null && t.Contains(x, z)) return t;
        return null;
    }

    int SoilIndex(GroundSpec s)
    {
        for (int i = 0; i < soils.Length; i++) if (soils[i].soil == s) return i;
        return -1;
    }

    /// <summary>Height of the ground as the wheels and the shader see it: terrain + the soil's small-scale relief.</summary>
    static float Surface(SoilTerrain t, float x, float z)
    {
        float h = t.BaseHeight(x, z);
        if (SoilWorld.Instance != null && SoilWorld.Instance.Active)
        {
            t.Roughness(x, z, out float fine, out float coarse);
            h += SoilNoise.Relief(x, z, fine, coarse);
        }
        return h;
    }

    int Build(long key, bool big, int cx, int cz)
    {
        var cell = new Cell { big = big, cx = cx, cz = cz };
        cells[key] = cell;
        float size = big ? BigCell : SmallCell, dMin = big ? bigFrom : minDiameter;
        float[] density = big ? bigDensity : smallDensity;
        float maxDensity = big ? bigMax : smallMax;
        var rnd = new System.Random(unchecked(seed * 73856093 ^ cx * 19349663 ^ cz * 83492791 ^ (big ? 0x5bd1e995 : 0)));
        float R() => (float)rnd.NextDouble();
        float expect = maxDensity * size * size;
        int candidates = (int)expect + (R() < expect - (int)expect ? 1 : 0);
        for (int i = 0; i < candidates; i++)
        {
            // every candidate uses the same number of random draws, so stone i is the same stone every run
            float x = (cx + R()) * size, z = (cz + R()) * size;
            float accept = R(), u = R(), keep = R(), loose = R(), yaw = R() * 360f, tiltA = R(), tiltB = R(), sinkR = R();
            int mesh = rnd.Next(1 << 20);
            var t = TerrainAt(x, z);
            if (t == null) continue;
            int si = SoilIndex(t.SpecAt(x, z));
            if (si < 0 || accept * maxDensity > density[si]) continue;
            var s = soils[si];
            float dMax = big ? s.maxDiameter : Mathf.Min(bigFrom, s.maxDiameter);
            // diameter: numbers fall as exp(-q D) / D^2. Draw from 1 / D^2, keep with exp(-q (D - dMin)).
            float d = 1f / (1f / dMin - u * (1f / dMin - 1f / dMax));
            if (keep > Mathf.Exp(-Q(s.rockAbundance) * (d - dMin))) continue;
            if (!Clear(x, z, d)) continue;
            if (Alive >= maxStones) break;

            float h0 = Surface(t, x, z);
            var n = new Vector3(Surface(t, x - 0.25f, z) - Surface(t, x + 0.25f, z), 0.5f, Surface(t, x, z - 0.25f) - Surface(t, x, z + 0.25f)).normalized;
            bool isLoose = loose < s.looseFraction && n.y > 0.87f;      // nothing lies loose on a slope over ~30 deg
            bool useBig = d >= bigMeshFrom;
            var set = useBig ? rockPrefabs : stonePrefabs;
            int mi = mesh % set.Length;
            float height = (useBig ? rockH : stoneH)[mi] * d;
            float sink = isLoose ? 0.05f + 0.1f * sinkR : 0.3f + 0.35f * sinkR;
            float tilt = isLoose ? 20f : 9f;
            var rot = Quaternion.FromToRotation(Vector3.up, n) * Quaternion.Euler((tiltA - 0.5f) * 2 * tilt, yaw, (tiltB - 0.5f) * 2 * tilt);
            var pos = new Vector3(x, h0, z) + n * (height * (0.5f - sink));

            var st = Take((useBig ? 2 : 0) + (isLoose ? 1 : 0), set[mi], mi);
            st.home = pos; st.d = d; st.ground = h0; st.carried = 0;
            st.weight = rockDensity * 0.5f * d * d * height * 9.81f;
            st.go.transform.localScale = Vector3.one * d;
            if (st.rb != null)
            {
                st.rb.isKinematic = true;       // asleep on the surface until something touches it (LooseStone)
                st.rb.mass = Mathf.Max(0.05f, rockDensity * 0.5f * d * d * height);
            }
            st.go.transform.SetPositionAndRotation(pos, rot);
            st.go.name = isLoose ? "stone (loose)" : "stone";
            st.go.SetActive(true);
            cell.stones.Add(st);
            pending.Add(st);
            Alive++;
        }
        // stones that were pushed (loose ones moved, embedded ones pressed into the soil) before this patch was dropped go
        // back to where they ended up
        if (moved.TryGetValue(key, out var was))
            foreach (var m in was)
                if (m.Key < cell.stones.Count)
                {
                    var st = cell.stones[m.Key];
                    st.go.transform.SetPositionAndRotation(m.Value.p, m.Value.r);
                    st.carried = m.Value.carried;
                    if (st.rb == null) st.ground -= st.home.y - m.Value.p.y;       // pressed into the soil
                    else { var tt = TerrainAt(m.Value.p.x, m.Value.p.z); if (tt != null) st.ground = Surface(tt, m.Value.p.x, m.Value.p.z); }
                }
        return cell.stones.Count + 1;
    }

    bool Clear(float x, float z, float d)
    {
        if (clearZones == null) return true;
        foreach (var c in clearZones) { float r = c.z + d; if ((x - c.x) * (x - c.x) + (z - c.y) * (z - c.y) < r * r) return false; }
        return true;
    }

    // pools: one per (mesh set, loose or not, mesh), so a stone keeps its collider and never needs AddComponent later
    Stone Take(int kind, GameObject prefab, int mi)
    {
        int pool = kind * 1024 + mi;
        if (!pools.TryGetValue(pool, out var stack)) pools[pool] = stack = new Stack<GameObject>();
        GameObject go;
        if (stack.Count > 0) go = stack.Pop();
        else
        {
            go = Instantiate(prefab, transform);
            if ((kind & 1) == 1)
            {
                var rb = go.AddComponent<Rigidbody>();
                rb.isKinematic = true; rb.angularDrag = 0.6f; rb.drag = 0.05f;
                go.AddComponent<LooseStone>();
            }
        }
        var st = new Stone { go = go, rb = go.GetComponent<Rigidbody>(), col = go.GetComponentInChildren<Collider>(), pool = pool };
        byGo[go] = st;
        if (st.col != null) byCol[st.col] = st;
        if (st.rb != null)
        {
            go.GetComponent<LooseStone>().field = this;
            if (LooseLayer >= 0) st.col.gameObject.layer = LooseLayer;
            st.rb.maxDepenetrationVelocity = 0.5f;   // a stone that starts a little sunk comes out gently, not flung
        }
        return st;
    }

    void Release(long key)
    {
        var cell = cells[key];
        cells.Remove(key);
        Dictionary<int, Moved> keep = null;
        for (int i = 0; i < cell.stones.Count; i++)
        {
            var st = cell.stones[i];
            if (st.inField)
            {
                // a stamped stone's rock stays in the soil grid: it comes back the same
                if (st.stamped) Stamped--; else RayRocks--;
                st.stamped = st.inField = false;
                if (soilWorld != null && soilWorld.Field != null) st.carried = Mathf.Max(st.carried, soilWorld.Field.RemoveRock(st.col));
            }
            if ((st.go.transform.position - st.home).sqrMagnitude > 1e-8f)
            {
                // remember where a pushed stone ended up, by its place in this patch's list (rebuilt in the same order)
                if (keep == null) keep = new Dictionary<int, Moved>();
                keep[i] = new Moved { p = st.go.transform.position, r = st.go.transform.rotation, carried = st.carried };
            }
            if (woken.Remove(st) && st.onGround) IgnoreTerrains(st, false);
            st.onGround = false;
            byGo.Remove(st.go); byCol.Remove(st.col);
            st.go.SetActive(false);
            pools[st.pool].Push(st.go);
            Alive--;
        }
        if (keep != null) moved[key] = keep; else moved.Remove(key);
    }
}
