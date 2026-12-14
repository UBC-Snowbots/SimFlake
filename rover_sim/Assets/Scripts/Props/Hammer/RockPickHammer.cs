using System;
using System.Collections.Generic;
using UnityEngine;
using static PropGeometry;

/// <summary>
/// The rock pick hammer the rover fetches in URC 2027 Autonomy (rules 1.e.viii Fetch: lift it off the ground; 1.e.x Give: put it
/// down or drop it). The rules link Amazon B08C5D2FHD: a **KEILEOHO 32 oz rock pick**, one-piece forged steel, 11.8 in (300 mm)
/// long, 6.7 in (170 mm) head, 0.98 in (25 mm) thick, ~0.91 kg, square flat face and a pointed pick, shock-reduction grip.
/// Those are listing numbers (search snippets; Amazon blocks bots). The section profiles are estimates that match them.
///
/// Built in code when it wakes (no mesh assets): lofted superellipse sections (<see cref="PropGeometry.Loft"/>) for the head,
/// the shank flaring into it and the TPR grip. The body's mass, centre of mass and inertia are integrated from those solids
/// and densities (<see cref="PropGeometry.MassProps"/>): 0.89 kg, centre of mass 230 mm up the handle. Contact is convex hulls with
/// steel and rubber friction.
/// Sound (<see cref="HammerSound"/>): impacts ring the hammer's own bending modes (beam FE, <c>tools/props/hammer_modes.py</c>)
/// as far as the contact is short enough to excite them (Hertz contact time: steel on concrete clangs, rubber or soil thuds),
/// sliding contacts scrape.
/// <see cref="Lifted"/>: held off the ground by the rover, i.e. touching only rover / arm parts for 0.25 s (Fetch's criterion).
///
/// Local frame: origin at the butt end of the grip on the handle's axis; +y along the handle to the head, +x toward the pick
/// (the flat face is at -x), +z out of the side. <see cref="Lying"/> puts it on its side on the ground.
/// </summary>
[DisallowMultipleComponent]
public class RockPickHammer : MonoBehaviour
{
    [Serializable]
    public struct Mode
    {
        [Tooltip("Hz")] public float hz;
        [Tooltip("Amplitude decay time (ms), lying on the ground")] public float decayMs;
        [Tooltip("How much this mode moves where the head / the steel shank / the grip gets hit (largest = 1)")]
        public float head, shank, grip;
        public Mode(float hz, float decayMs, float head, float shank, float grip) { this.hz = hz; this.decayMs = decayMs; this.head = head; this.shank = shank; this.grip = grip; }
    }

    public enum Part { Head, Shank, Grip }

    /// <summary>Free-free bending modes from <c>tools/props/hammer_modes.py</c> (beam FE of this shape; decays from loss-factor
    /// estimates: steel 2e-4, ground contact 4e-3, grip 0.06 x the mode's kinetic energy in the grip).</summary>
    public static Mode[] DefaultModes => new[]
    {
        new Mode(309f, 27.3f, 0.16f, 0.75f, 1.00f),
        new Mode(464f, 23.1f, 0.71f, 0.70f, 1.00f),
        new Mode(964f, 8.6f, 0.13f, 0.73f, 1.00f),
        new Mode(1250f, 6.8f, 0.66f, 0.41f, 1.00f),
        new Mode(1497f, 50.6f, 1.00f, 0.04f, 0.01f),
        new Mode(1982f, 4.0f, 0.07f, 0.67f, 1.00f),
        new Mode(2799f, 3.7f, 0.64f, 0.86f, 1.00f),
        new Mode(3520f, 2.4f, 0.07f, 0.77f, 1.00f),
        new Mode(4396f, 2.6f, 1.00f, 0.52f, 0.78f),
        new Mode(4568f, 16.4f, 1.00f, 0.06f, 0.02f),
    };

    [Header("Hammer")]
    public string model = "KEILEOHO 32 oz rock pick (Amazon B08C5D2FHD)";
    [Tooltip("Listed weight (kg), 32 oz. Only compared against: the body's mass comes from the shape and the densities.")]
    public float listedMass = 0.907f;
    [Tooltip("kg/m³, forged carbon steel")]
    public float steelDensity = 7850f;
    [Tooltip("kg/m³, TPR / rubber over-mould")]
    public float gripDensity = 1150f;

    [Header("Contact (PhysX combines by averaging with the other surface)")]
    [Tooltip("Dry steel on concrete / rock: ~0.5 static, 0.4 sliding (handbook ranges, estimate)")]
    public float steelStaticFriction = 0.5f;
    public float steelDynamicFriction = 0.4f;
    [Tooltip("A dropped hammer hardly bounces: most of the energy goes into rotation and the ground")]
    public float steelBounce = 0.2f;
    [Tooltip("TPR grip: grippy")]
    public float gripStaticFriction = 0.9f;
    public float gripDynamicFriction = 0.8f;
    public float gripBounce = 0.3f;

    [Header("Look (grip colours unconfirmed: generic 32 oz picks come black/yellow or blue/black)")]
    public Color steelColor = new Color(0.66f, 0.67f, 0.69f);
    [Tooltip("Brushed / polished forged steel")]
    public float steelSmoothness = 0.62f;
    public Color gripColor = new Color(0.045f, 0.045f, 0.048f);
    public Color accentColor = new Color(0.95f, 0.7f, 0.05f);
    [Tooltip("Optional Standard material templates (set by PropsSetup, so player builds keep the shader)")]
    public Material steelMaterial, gripMaterial;

    [Header("Sound (estimates, claude/props.md)")]
    [Tooltip("Share of an impact's energy radiated by the hammer's modes, for an instant contact and modes that radiate fully. " +
             "With the contact and radiation losses a steel head on concrete radiates ~1.3e-4 of the impact")]
    public float ringEfficiency = 0.01f;
    [Tooltip("Share of an impact's energy radiated as the thud of the ground or floor itself. The ISO tapping machine (steel " +
             "hammers on concrete) radiates ~1.5-5e-4 of its impact power in all, hammers and floor")]
    public float thudEfficiency = 1e-4f;
    [Tooltip("Share of the friction power radiated while sliding (steel scraping)")]
    public float scrapeEfficiency = 2e-3f;
    public Mode[] modes = DefaultModes;

    /// <summary>One impact, for the sound: which part hit, on what, the kinetic energy it took out (J) and the speed it hit at.</summary>
    public struct Impact { public Part part; public bool hard; public float joules, speed; public Vector3 point; public Collider other; }
    public static event Action<RockPickHammer, Impact> Impacts;
    /// <summary>Every physics step after the contacts were read (sliding power for the sound).</summary>
    public static event Action<RockPickHammer> Stepped;
    /// <summary>(hammer, lifted) when <see cref="Lifted"/> changes.</summary>
    public event Action<RockPickHammer, bool> LiftedChanged;

    public Rigidbody Body { get; private set; }
    /// <summary>Touched something that isn't the rover (ground, floor, a rock) in the last step.</summary>
    public bool OnGround { get; private set; }
    /// <summary>Touched a rover or arm part (any ArticulationBody) in the last step.</summary>
    public bool TouchingRover { get; private set; }
    /// <summary>Held off the ground by the rover: touching only rover parts for <see cref="LiftConfirm"/> s (Fetch, 1.e.viii).</summary>
    public bool Lifted { get; private set; }
    /// <summary>Sliding friction power (W) of the steel and of the grip in the last step, and the steel's sliding speed (m/s).</summary>
    public float SteelScrapeWatts { get; private set; }
    public float GripScrapeWatts { get; private set; }
    public float SteelSlideSpeed { get; private set; }
    /// <summary>Mass properties integrated from the shape (kg, local m).</summary>
    public float ComputedMass { get; private set; }
    public Vector3 ComputedCentreOfMass { get; private set; }

    public const float LiftConfirm = 0.25f;
    /// <summary>An impact's impulse is at least this many times the weight's impulse per physics step.</summary>
    public const float ImpactFactor = 3f;
    /// <summary>Height of the origin above flat ground when lying on its side (the grip's flare is the thickest part, 12.5 mm).</summary>
    public const float LyingHeight = 0.0125f;
    /// <summary>Lying on its side (+z down), handle pointing along <paramref name="yawDeg"/> (0 = the head toward +z / north).</summary>
    public static Quaternion Lying(float yawDeg) => Quaternion.Euler(0, yawDeg, 0) * Quaternion.Euler(90, 0, 0);

    bool built;
    Transform generated;
    const string GeneratedName = "Generated (RockPickHammer)";
    readonly Dictionary<Collider, Part> parts = new Dictionary<Collider, Part>();
    readonly Dictionary<(Collider, Collider), float> lastImpulse = new Dictionary<(Collider, Collider), float>();
    readonly List<(Collider, Collider)> dead = new List<(Collider, Collider)>();
    bool worldContact, roverContact, lastWorld, lastRover;
    float steelP, gripP, steelV, liftTimer, keBefore;

    // ---- shape (mm); tools/props/hammer_modes.py has a copy: keep them the same -------------------------------------------
    // head along x through the eye: x, half-height (y), half-thickness (z), centre y, exponent
    static readonly float[,] HeadT =
    {
        { -55.0f, 11.0f, 10.0f, 286.0f, 5.0f }, { -53.5f, 12.5f, 11.5f, 286.0f, 5.0f }, { -30.0f, 12.5f, 11.5f, 286.0f, 5.0f },
        { -12.0f, 13.5f, 11.5f, 286.0f, 5.0f }, { 12.0f, 13.5f, 11.5f, 286.0f, 5.0f }, { 25.0f, 12.5f, 10.5f, 285.5f, 4.5f },
        { 50.0f, 10.0f, 8.5f, 284.0f, 4.0f }, { 75.0f, 7.5f, 6.0f, 282.0f, 3.5f }, { 100.0f, 4.2f, 3.4f, 279.5f, 3.0f },
        { 112.0f, 1.6f, 1.3f, 278.0f, 2.5f }, { 115.0f, 0.25f, 0.25f, 277.5f, 2.0f },
    };
    // along y: y, half-width (x), half-depth (z), exponent
    static readonly float[,] TangT = { { 0f, 6.5f, 3.5f, 3f }, { 135f, 6.5f, 3.5f, 3f } };
    static readonly float[,] ShankT =
    {
        { 135f, 8.5f, 5.0f, 2.6f }, { 200f, 8.5f, 5.0f, 2.6f }, { 235f, 9.5f, 6.0f, 2.8f }, { 255f, 12.0f, 8.0f, 3.0f },
        { 266f, 15.5f, 10.0f, 3.5f }, { 272.5f, 18.0f, 11.5f, 4.0f },
    };
    static readonly float[,] GripT =
    {
        { 0f, 14.5f, 10.5f, 2.2f }, { 2.5f, 17.0f, 12.5f, 2.2f }, { 10f, 16.5f, 12.0f, 2.2f }, { 28f, 15.0f, 11.0f, 2.2f },
        { 70f, 16.0f, 11.5f, 2.2f }, { 108f, 14.5f, 10.5f, 2.2f }, { 126f, 12.5f, 9.0f, 2.2f }, { 135f, 10.5f, 7.5f, 2.2f },
    };
    const float GripTop = 135f;   // mm, where the steel shank comes out of the grip

    // meshes are the same for every hammer: built once
    static Mesh steelMesh, gripMesh, accentMesh;
    static Mesh[] hulls;
    static PropGeometry.MassProps unitSteel, unitGrip, unitTang;   // at density 1

    void Awake() => Build();

    // the astronaut can pick it up with E (HammerItem, an easter egg); on soil it lies in it
    void Start() { HammerItem.MakePickable(this); SoilProp.Add(Body); }

    /// <summary>Carried in a hand (<see cref="HammerItem"/>): kinematic, colliders off, posed by the item every frame.</summary>
    public bool Held { get; private set; }

    public void SetHeld(bool held)
    {
        if (Body == null) return;
        Held = held;
        foreach (var c in parts.Keys) if (c != null) c.enabled = !held;
        Body.isKinematic = held;
        Body.interpolation = held ? RigidbodyInterpolation.None : RigidbodyInterpolation.Interpolate;   // the item sets the transform
        lastImpulse.Clear();
        liftTimer = 0;
        if (!held) Body.WakeUp();
    }

    /// <summary>An impact found by someone else (the held hammer's swing sweeps for hits itself): same sound path.</summary>
    public void RaiseImpact(Impact e) => Impacts?.Invoke(this, e);

    /// <summary><see cref="EffectiveMass"/> from the transform's pose (right while held: the body's pose lags a step).</summary>
    public float EffectiveMassAt(Vector3 p, Vector3 n)
    {
        Vector3 r = p - transform.TransformPoint(ComputedCentreOfMass), rn = Vector3.Cross(r, n);
        Vector3 l = Quaternion.Inverse(transform.rotation * Body.inertiaTensorRotation) * rn, I = Body.inertiaTensor;
        return 1f / (1f / Body.mass + l.x * l.x / I.x + l.y * l.y / I.y + l.z * l.z / I.z);
    }

    public void Build()
    {
        if (built) return;
        built = true;
        EnsureMeshes();
        // everything built goes under one child: a copy of a built hammer (Instantiate) rebuilds it instead of doubling it
        var old = transform.Find(GeneratedName);
        if (old != null) DestroyImmediate(old.gameObject);
        parts.Clear();
        generated = new GameObject(GeneratedName).transform;
        generated.SetParent(transform, false);
        generated.gameObject.layer = gameObject.layer;

        Body = GetComponent<Rigidbody>();
        if (Body == null) Body = gameObject.AddComponent<Rigidbody>();
        Body.interpolation = RigidbodyInterpolation.Interpolate;
        // a dropped tool: no tunnelling, little sinking. Not ContinuousDynamic: its sweeps push a spinning hammer with up to 70 J more than it had (dropped from 1 m
        // it has 9), and it landed metres away
        Body.collisionDetectionMode = CollisionDetectionMode.ContinuousSpeculative;
        Body.maxAngularVelocity = 100f;   // the project default (7 rad/s) would cap a tumbling hammer
        Body.solverIterations = 10;

        var steelM = Mat(steelMaterial, steelColor, 0.9f, steelSmoothness);
        var gripM = Mat(gripMaterial, gripColor, 0f, 0.28f);
        var accentM = Mat(gripMaterial, accentColor, 0f, 0.35f);
        Visual("Steel (head and shank)", steelMesh, steelM);
        Visual("Grip", gripMesh, gripM);
        Visual("Grip band", accentMesh, accentM);

        var steelPm = new PhysicMaterial("Hammer steel") { staticFriction = steelStaticFriction, dynamicFriction = steelDynamicFriction, bounciness = steelBounce };
        var gripPm = new PhysicMaterial("Hammer grip") { staticFriction = gripStaticFriction, dynamicFriction = gripDynamicFriction, bounciness = gripBounce };
        for (int i = 0; i < hulls.Length; i++)
        {
            var part = HullParts[i];
            Hull("Collider " + hulls[i].name.Replace("hull ", ""), hulls[i], part == Part.Grip ? gripPm : steelPm, part);
        }

        // mass from the shape: steel head and shank, the grip at rubber density with the steel tang inside it
        var mp = new PropGeometry.MassProps();
        mp.Add(unitSteel, steelDensity);
        mp.Add(unitGrip, gripDensity);
        mp.Add(unitTang, steelDensity - gripDensity);
        mp.Apply(Body);
        ComputedMass = mp.Mass;
        ComputedCentreOfMass = mp.CentreOfMass;
    }

    void Visual(string name, Mesh mesh, Material m)
    {
        var go = Child(name);
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        go.AddComponent<MeshRenderer>().sharedMaterial = m;
    }

    void Hull(string name, Mesh mesh, PhysicMaterial pm, Part part)
    {
        var go = Child(name);
        var c = go.AddComponent<MeshCollider>();
        c.convex = true;
        c.sharedMesh = mesh;
        c.sharedMaterial = pm;
        parts[c] = part;
    }

    GameObject Child(string name)
    {
        var go = new GameObject(name);
        go.transform.SetParent(generated, false);
        go.layer = gameObject.layer;
        return go;
    }

    static Material Mat(Material template, Color c, float metallic, float smooth)
    {
        var m = template != null ? new Material(template) : new Material(Shader.Find("Standard"));
        m.color = c;
        m.SetFloat("_Metallic", metallic);
        m.SetFloat("_Glossiness", smooth);
        return m;
    }

    // ---- meshes ------------------------------------------------------------------------------------------------------------
    const float MM = 0.001f;

    static List<Section> Head(float x0, float x1)
    {
        var s = new List<Section>();
        for (int i = 0; i < HeadT.GetLength(0); i++)
        {
            float x = HeadT[i, 0];
            if (x < x0 - 1e-3f || x > x1 + 1e-3f) continue;
            s.Add(new Section(new Vector3(x, HeadT[i, 3], 0) * MM, Vector3.up, HeadT[i, 1] * MM, Vector3.forward, HeadT[i, 2] * MM, HeadT[i, 4]));
        }
        // a cut between rows (collider split at the eye): add the interpolated section
        foreach (float xc in new[] { x0, x1 })
            if (s.TrueForAll(q => Mathf.Abs(q.centre.x / MM - xc) > 1e-3f)) s.Add(HeadAt(xc));
        s.Sort((a, b) => a.centre.x.CompareTo(b.centre.x));
        return s;
    }

    static Section HeadAt(float x)
    {
        int n = HeadT.GetLength(0);
        for (int i = 0; i < n - 1; i++)
            if (x >= HeadT[i, 0] && x <= HeadT[i + 1, 0])
            {
                float f = (x - HeadT[i, 0]) / (HeadT[i + 1, 0] - HeadT[i, 0]);
                float L(int k) => Mathf.Lerp(HeadT[i, k], HeadT[i + 1, k], f);
                return new Section(new Vector3(x, L(3), 0) * MM, Vector3.up, L(1) * MM, Vector3.forward, L(2) * MM, L(4));
            }
        throw new ArgumentException("x outside the head: " + x);
    }

    static List<Section> Along(float[,] table, float grow = 0f, float y0 = float.MinValue, float y1 = float.MaxValue)
    {
        var s = new List<Section>();
        for (int i = 0; i < table.GetLength(0); i++)
        {
            float y = table[i, 0];
            if (y < y0 || y > y1) continue;
            s.Add(new Section(new Vector3(0, y, 0) * MM, Vector3.right, (table[i, 1] + grow) * MM, Vector3.forward, (table[i, 2] + grow) * MM, table[i, 3]));
        }
        return s;
    }

    static Section AlongAt(float[,] table, float y, float grow)
    {
        for (int i = 0; i < table.GetLength(0) - 1; i++)
            if (y >= table[i, 0] && y <= table[i + 1, 0])
            {
                float f = (y - table[i, 0]) / (table[i + 1, 0] - table[i, 0]);
                float L(int k) => Mathf.Lerp(table[i, k], table[i + 1, k], f);
                return new Section(new Vector3(0, y, 0) * MM, Vector3.right, (L(1) + grow) * MM, Vector3.forward, (L(2) + grow) * MM, L(3));
            }
        throw new ArgumentException("y outside the table: " + y);
    }

    static Mesh Combine(string name, params Mesh[] ms)
    {
        var ci = new CombineInstance[ms.Length];
        for (int i = 0; i < ms.Length; i++) ci[i] = new CombineInstance { mesh = ms[i], transform = Matrix4x4.identity };
        var m = new Mesh { name = name };
        m.CombineMeshes(ci, true, true);
        m.RecalculateBounds();
        return m;
    }

    /// <summary>
    /// Collision hulls: at most 32 vertices each (8 points round a section x at most 4 sections). PhysX finds the support point
    /// of a bigger hull by hill climbing, which stalls on near-coplanar points (repeated sections, the flat sides of these
    /// sections): contacts then met the head up to 12 mm short of its end and the grip's butt sank 6 mm into the floor (measured
    /// with ComputePenetration; raycasts saw the full hull). Sections are picked so the hull stays within ~1 mm of the shape.
    /// The shank stops below the neck's flare (one hull over both made it ~6 mm fatter a side where a gripper holds it).
    /// </summary>
    public static Mesh[] HullMeshes(int segments = 8)
    {
        // flats (not vertices) on the half-axes, at the true half-widths: the gripper pinches a stable flat like the real section
        // (PropGeometry.FlatsOnAxes), and the hammer lies on a flat, not a ridge
        Mesh H(List<Section> s, string name) => Loft(PropGeometry.FlatsOnAxes(s, segments), segments, name, 0.5f);
        return new[]
        {
            H(HeadRings(-55f, -53.5f, 0f), "hull head face"),
            H(HeadRings(0f, 25f, 75f, 112f), "hull head pick"),
            H(Rings(ShankT, 135f, 200f, 235f), "hull shank"),
            H(Rings(ShankT, 235f, 255f, 266f, 272.5f), "hull neck"),
            H(Rings(GripT, 0f, 2.5f, 10f, 28f), "hull grip butt"),
            H(Rings(GripT, 28f, 70f, 108f, 135f), "hull grip top"),
        };
    }
    static readonly Part[] HullParts = { Part.Head, Part.Head, Part.Shank, Part.Shank, Part.Grip, Part.Grip };

    static List<Section> HeadRings(params float[] xs) { var l = new List<Section>(); foreach (var x in xs) l.Add(HeadAt(x)); return l; }
    static List<Section> Rings(float[,] table, params float[] ys) { var l = new List<Section>(); foreach (var y in ys) l.Add(AlongAt(table, y, 0f)); return l; }

    static void EnsureMeshes()
    {
        if (steelMesh != null) return;
        const int R = 28;   // points round a section (render)
        var head = Loft(Head(-55f, 115f), R, "head");
        var shank = Loft(Along(ShankT), R, "shank");
        // render only: the neck runs on 3.5 mm into the head, hiding the seam the head's rounded bottom edges leave
        var shankRender = Along(ShankT); var top = shankRender[shankRender.Count - 1];
        shankRender.Add(new Section(top.centre + Vector3.up * 0.0035f, top.uDir, top.a, top.vDir, top.b, top.n));
        steelMesh = Combine("Rock pick steel", head, Loft(shankRender, R, "shank (render)"));
        gripMesh = Loft(Along(GripT), R, "Rock pick grip");
        // the yellow over-mould band near the top of the grip: raised 0.6 mm, square edges (look only)
        accentMesh = Loft(new List<Section> { AlongAt(GripT, 88f, -0.3f), AlongAt(GripT, 88.2f, 0.6f), AlongAt(GripT, 110.8f, 0.6f), AlongAt(GripT, 111f, -0.3f) }, R, "Rock pick grip band");
        hulls = HullMeshes();
        var tang = Loft(Along(TangT), R, "tang");
        unitSteel = new PropGeometry.MassProps(); unitSteel.Add(head, 1f); unitSteel.Add(shank, 1f);
        unitGrip = new PropGeometry.MassProps(); unitGrip.Add(gripMesh, 1f);
        unitTang = new PropGeometry.MassProps(); unitTang.Add(tang, 1f);
    }

    // ---- contacts ----------------------------------------------------------------------------------------------------------
    Part PartOf(Collider c) => c != null && parts.TryGetValue(c, out var p) ? p : Part.Head;

    /// <summary>Soil, sand, grass: soft (a thud). Everything else (concrete, asphalt, rock, metal, the rover): hard.</summary>
    public static bool IsHard(Collider c)
    {
        var m = c != null ? c.sharedMaterial : null;
        if (m == null) return true;
        string n = m.name.ToLowerInvariant();
        return !(n.Contains("dirt") || n.Contains("soil") || n.Contains("sand") || n.Contains("mud") || n.Contains("grass") || n.Contains("clay"));
    }

    static bool IsRover(Collider c) => c != null && c.attachedArticulationBody != null;

    static Vector3 OtherVelocity(Collider c, Vector3 p)
    {
        if (c == null) return Vector3.zero;
        if (c.attachedRigidbody != null) return c.attachedRigidbody.GetPointVelocity(p);
        if (c.attachedArticulationBody != null) return c.attachedArticulationBody.GetPointVelocity(p);
        return Vector3.zero;
    }

    /// <summary>Mass the hammer has against a push along <paramref name="n"/> at <paramref name="p"/>: 1 / (1/m + (r x n)·I⁻¹(r x n)).</summary>
    public float EffectiveMass(Vector3 p, Vector3 n)
    {
        Vector3 r = p - Body.worldCenterOfMass, rn = Vector3.Cross(r, n);
        Quaternion q = Body.rotation * Body.inertiaTensorRotation;
        Vector3 l = Quaternion.Inverse(q) * rn, I = Body.inertiaTensor;
        float rot = l.x * l.x / I.x + l.y * l.y / I.y + l.z * l.z / I.z;
        return 1f / (1f / Body.mass + rot);
    }

    void OnCollisionEnter(Collision c) { Touch(c); Hit(c); }

    void OnCollisionExit(Collision c)
    {
        dead.Clear();
        foreach (var k in lastImpulse.Keys) if (k.Item2 == c.collider) dead.Add(k);
        foreach (var k in dead) lastImpulse.Remove(k);
    }

    /// <summary>
    /// An impact = a contact pair's impulse jumping to more than <see cref="ImpactFactor"/> x the weight's impulse per step and
    /// to more than twice the step before. Not just OnCollisionEnter: speculative contacts enter a step before they touch (no
    /// impulse yet), and the head landing while the grip already lies on the ground is the same pair as before.
    /// Energy: what the impact takes out of the motion, from the normal impulse and the hammer's effective mass at the contact
    /// (or the pair's reduced mass against a loose body).
    /// </summary>
    void Hit(Collision c)
    {
        int k = c.contactCount;
        if (k == 0) return;
        var first = c.GetContact(0);
        var key = (first.thisCollider, c.collider);
        float J = c.impulse.magnitude;   // normal + friction; the test for an impact uses all of it
        lastImpulse.TryGetValue(key, out float prev);
        lastImpulse[key] = J;
        float support = Body.mass * Physics.gravity.magnitude * Time.fixedDeltaTime;
        if (J < ImpactFactor * support || J < 2f * prev) return;
        Vector3 p = Vector3.zero, n = Vector3.zero;
        for (int i = 0; i < k; i++) { var cp = c.GetContact(i); p += cp.point; n += cp.normal; }
        p /= k; n = n.sqrMagnitude > 1e-8f ? n.normalized : Vector3.up;
        float m = EffectiveMass(p, n);
        var ob = c.collider != null ? c.collider.attachedRigidbody : null;
        if (ob != null && !ob.isKinematic) m = 1f / (1f / m + 1f / Mathf.Max(ob.mass, 1e-3f));
        // the energy the impact takes out: normal impulse Jn = m v (1 + e), loss = ½ m v² (1 - e²). PhysX only bounces above
        // the bounce threshold, with the average of the two bouncinesses
        var part = PartOf(first.thisCollider);
        float Jn = Mathf.Abs(Vector3.Dot(c.impulse, n));
        float eMat = 0.5f * ((part == Part.Grip ? gripBounce : steelBounce) + (c.collider != null && c.collider.sharedMaterial != null ? c.collider.sharedMaterial.bounciness : 0f));
        float e = Jn / (m * (1 + eMat)) > Physics.bounceThreshold ? eMat : 0f;
        float v = Jn / (m * (1 + e));
        // never more than the hammer had: landing on the head while the grip already pivots on the ground, the head is heavier
        // than the free body's effective mass says
        float joules = Mathf.Min(0.5f * m * v * v * (1 - e * e), keBefore);
        Impacts?.Invoke(this, new Impact { part = part, hard = IsHard(c.collider), joules = joules, speed = v, point = p, other = c.collider });
    }

    void OnCollisionStay(Collision c)
    {
        Touch(c);
        Hit(c);
        int k = c.contactCount;
        if (k == 0) return;
        float N = c.impulse.magnitude / Time.fixedDeltaTime;
        if (N < 1e-3f) return;
        // sliding: friction power = mu N v at the contacts (combined like PhysX's average)
        float vSum = 0; Part part = Part.Head;
        for (int i = 0; i < k; i++)
        {
            var cp = c.GetContact(i);
            Vector3 v = Body.GetPointVelocity(cp.point) - OtherVelocity(c.collider, cp.point);
            vSum += (v - Vector3.Dot(v, cp.normal) * cp.normal).magnitude;
            part = PartOf(cp.thisCollider);
        }
        float vt = vSum / k;
        if (vt < 0.01f) return;   // sticking
        float muOther = c.collider != null && c.collider.sharedMaterial != null ? c.collider.sharedMaterial.dynamicFriction : 0.6f;
        if (part == Part.Grip) gripP += 0.5f * (gripDynamicFriction + muOther) * N * vt;
        else { steelP += 0.5f * (steelDynamicFriction + muOther) * N * vt; steelV = Mathf.Max(steelV, vt); }
    }

    /// <summary>Contact within this of touching counts as touching (resting and pinching contacts sit at -0.1..+0.6 mm).</summary>
    public const float TouchSeparation = 0.001f;

    void Touch(Collision c)
    {
        // PhysX also reports speculative contacts, up to the contact offset + CCD margin away (~20 mm): a hammer hanging in
        // the gripper 2 cm over the table read OnGround (not Lifted). A real touch carries an impulse or is within 1 mm.
        bool touching = c.impulse.sqrMagnitude > 0f;
        for (int i = 0; i < c.contactCount && !touching; i++) touching = c.GetContact(i).separation <= TouchSeparation;
        if (!touching) return;
        if (IsRover(c.collider)) roverContact = true; else worldContact = true;
    }

    void FixedUpdate()
    {
        if (Body == null) return;
        // the contacts of the last physics step (callbacks run after FixedUpdate); a sleeping body reports none: keep the old ones
        if (Body.IsSleeping()) { worldContact = lastWorld; roverContact = lastRover; }
        OnGround = worldContact; TouchingRover = roverContact;
        SteelScrapeWatts = steelP; GripScrapeWatts = gripP; SteelSlideSpeed = steelV;
        if (worldContact) liftTimer = 0;
        else if (roverContact) liftTimer += Time.fixedDeltaTime;
        bool lifted = liftTimer >= LiftConfirm;
        if (lifted != Lifted) { Lifted = lifted; LiftedChanged?.Invoke(this, lifted); }
        Stepped?.Invoke(this);
        // kinetic energy going into this step (relative to the ground; a carried hammer's is small anyway)
        Vector3 w = Quaternion.Inverse(Body.rotation * Body.inertiaTensorRotation) * Body.angularVelocity, I = Body.inertiaTensor;
        keBefore = 0.5f * Body.mass * Body.velocity.sqrMagnitude + 0.5f * (I.x * w.x * w.x + I.y * w.y * w.y + I.z * w.z * w.z);
        lastWorld = worldContact; lastRover = roverContact;
        worldContact = roverContact = false;
        steelP = gripP = steelV = 0;
    }
}
