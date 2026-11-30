using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// The title scene (<c>Scenes/TitleScreen</c>, build index 0, made by <c>Editor/TitleScreenBuilder</c>): the rover waits
/// in the bed of a pickup at the staging area, tailgate down, for the task setup to start. The menu itself is
/// <see cref="SimMenu"/>'s title page (<c>SimMenuTitle.cs</c>): pick a world and a rover, START.
///
/// The truck and props are built here from code (<see cref="PickupTruck"/>); the rover in the bed is a still copy of
/// the chosen catalog rover (its meshes only: no physics, no scripts, no ROS). Materials come from the scene (the
/// builder makes them as assets so player builds include their shader), made here if missing.
///
/// Not shown in automated runs: -batchmode, or any of the test flags, or <c>--world &lt;scene&gt;</c> load a world
/// straight away (<c>--rover chassis2026</c> picks the rover for it).
/// </summary>
public class TitleScreen : MonoBehaviour
{
    public static TitleScreen Instance { get; private set; }

    /// <summary>Rover kind chosen on the title screen (catalog index), carried into the world that is started.</summary>
    public static int ChosenRover = -1;
    /// <summary>Set when a world is started from here: SimMenu swaps the world's rover to this kind once it loads.</summary>
    public static int PendingRover = -1;
    /// <summary>What the rover carries (title screen CONFIGURATION), and the one to mount once the world has loaded (-1 = leave it).</summary>
    public static RoverPayload.Configuration ChosenConfig = RoverPayload.Configuration.None;
    public static int PendingConfig = -1;

    [Tooltip("Materials by name (see Specs); the builder makes them as assets.")]
    public List<Material> materials = new List<Material>();
    public Camera viewCamera;
    [Tooltip("Truck placement (its rear edge, facing its z axis).")]
    public Transform truckSpot;
    [Tooltip("The truck's hitch accessory from the start. Off: it is an easter egg (hover the hitch, \"Certify Truck?\", click).")]
    public bool hitchAccessory = false;
    [Tooltip("Seconds over the hitch before the tooltip starts to show, and how long it takes to fade in.")]
    public float certifyDelay = 0.8f, certifyFade = 1.4f;

    /// <summary>The truck was certified this session (the accessory stays when coming back to the title).</summary>
    public static bool TruckCertified;
    /// <summary>The "Certify Truck?" tooltip: 0 hidden .. 1 shown; after the click it reads "Truck certified." while it fades.</summary>
    public float CertifyAlpha { get; private set; }
    public bool CertifyDone { get; private set; }
    /// <summary>Tests: pretend the mouse is here (screen pixels) instead of the real one.</summary>
    [NonSerialized] public Vector2? testMouse;
    float hoverTime, doneTime, swing;
    [Tooltip("Degrees the camera sways left and right, and the period (s).")]
    public float swayDegrees = 3f, swayPeriod = 26f;

    PickupTruck.Bed bed;
    Transform truck, display;
    Vector3 camPos0; Quaternion camRot0; Vector3 pivot;

    /// <summary>Name, colour, smoothness, metallic, emission of every material the scene uses.</summary>
    public static readonly (string name, Color color, float smooth, float metal, Color emission)[] Specs =
    {
        ("TruckPaint",   new Color(0.06f, 0.17f, 0.38f), 0.82f, 0.55f, Color.black),  // deep blue metallic, like the team's Colorado
        ("TruckTrim",    new Color(0.07f, 0.075f, 0.08f), 0.25f, 0f, Color.black),
        ("TruckGlass",   new Color(0.05f, 0.08f, 0.10f), 0.92f, 0.2f, Color.black),
        ("Tyre",         new Color(0.06f, 0.06f, 0.06f), 0.12f, 0f, Color.black),
        ("Rim",          new Color(0.55f, 0.56f, 0.58f), 0.6f, 0.8f, Color.black),
        ("Chrome",       new Color(0.62f, 0.63f, 0.65f), 0.85f, 0.9f, Color.black),
        ("Plate",        new Color(0.93f, 0.93f, 0.90f), 0.4f, 0f, Color.black),
        ("HitchToy",     new Color(0.86f, 0.85f, 0.82f), 0.35f, 0f, Color.black),
        ("Headlight",    new Color(0.85f, 0.88f, 0.90f), 0.9f, 0.3f, new Color(0.25f, 0.25f, 0.22f)),
        ("Taillight",    new Color(0.55f, 0.03f, 0.03f), 0.8f, 0f, new Color(0.25f, 0.0f, 0.0f)),
        ("BedLiner",     new Color(0.10f, 0.10f, 0.11f), 0.08f, 0f, Color.black),
        ("Canopy",       new Color(0.10f, 0.25f, 0.55f), 0.2f, 0f, Color.black),
        ("CanopyFrame",  new Color(0.60f, 0.62f, 0.64f), 0.5f, 0.7f, Color.black),
        ("TableTop",     new Color(0.86f, 0.86f, 0.84f), 0.3f, 0f, Color.black),
        ("Cone",         new Color(0.95f, 0.38f, 0.05f), 0.35f, 0f, Color.black),
        ("ConeBand",     new Color(0.92f, 0.92f, 0.90f), 0.5f, 0f, Color.black),
        ("Laptop",       new Color(0.12f, 0.12f, 0.13f), 0.4f, 0.3f, Color.black),
        ("LaptopScreen", new Color(0.05f, 0.10f, 0.12f), 0.9f, 0f, new Color(0.18f, 0.55f, 0.65f)),
        ("Case",         new Color(0.85f, 0.55f, 0.10f), 0.3f, 0f, Color.black),
        ("Cooler",       new Color(0.70f, 0.10f, 0.08f), 0.4f, 0f, Color.black),
        ("CoolerLid",    new Color(0.88f, 0.88f, 0.86f), 0.4f, 0f, Color.black),
    };

    public static Material MakeMaterial(string name)
    {
        foreach (var s in Specs)
            if (s.name == name)
            {
                var m = new Material(Shader.Find("Standard")) { name = name, color = s.color };
                m.SetFloat("_Glossiness", s.smooth); m.SetFloat("_Metallic", s.metal);
                if (s.emission.maxColorComponent > 0) { m.EnableKeyword("_EMISSION"); m.SetColor("_EmissionColor", s.emission); m.globalIlluminationFlags = MaterialGlobalIlluminationFlags.None; }
                return m;
            }
        return new Material(Shader.Find("Standard")) { name = name };
    }

    Material M(string name)
    {
        foreach (var m in materials) if (m != null && m.name == name) return m;
        var made = MakeMaterial(name);
        materials.Add(made);
        return made;
    }

    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static bool Flag(string n) => Array.IndexOf(Environment.GetCommandLineArgs(), n) >= 0;

    static readonly string[] AutomationFlags = { "--play-shots", "--soil-demo", "--sim-menu-shots", "--actor-shots", "--character-shots", "--shotgun-shots", "--parkour-shots", "--item-shots",
        "--audio-record", "--audio-capture", "--audio-listen", "--drive-test", "--arm-test", "--perf-bench", "--chassis-test" };

    /// <summary>For tools that start themselves when the first scene loads (PlayShots, AudioRecorder, ArmTestRunner): if that
    /// is the title screen, run <paramref name="create"/> once the world it goes on to has loaded instead.</summary>
    public static void DeferIfTitle(Action create)
    {
        if (FindObjectOfType<TitleScreen>() == null) { create(); return; }
        UnityEngine.Events.UnityAction<Scene, LoadSceneMode> once = null;
        once = (s, m) =>
        {
            if (FindObjectOfType<TitleScreen>() != null) return;
            SceneManager.sceneLoaded -= once;
            create();
        };
        SceneManager.sceneLoaded += once;
    }

    /// <summary>Catalog index of the default rover: the 2026 chassis.</summary>
    public static int DefaultRover()
    {
        var cat = RoverCatalog.Load();
        if (cat == null) return -1;
        for (int i = 0; i < cat.rovers.Count; i++) if (cat.rovers[i].label.Contains("2026")) return i;
        return 0;
    }

    /// <summary>A catalog rover by a loose name ("chassis2026", "mini"), or -1.</summary>
    public static int RoverByName(string n)
    {
        var cat = RoverCatalog.Load();
        if (cat == null || string.IsNullOrEmpty(n)) return -1;
        string key = n.Replace(" ", "").Replace("_", "").ToLowerInvariant();
        for (int i = 0; i < cat.rovers.Count; i++)
            if (cat.rovers[i].label.Replace(" ", "").ToLowerInvariant().Contains(key)) return i;
        return -1;
    }

    void Awake()
    {
        Instance = this;
        if (ChosenRover < 0) ChosenRover = DefaultRover();
    }

    void OnDestroy() { if (Instance == this) Instance = null; }

    void Start()
    {
        // Automated runs and --world skip the title: load a world now (by name, else the first one after the title).
        string world = Arg("--world") ?? Arg("--audio-scene");
        bool auto = Application.isBatchMode || Array.Exists(AutomationFlags, Flag);
        if (world != null || (auto && Arg("--title-shots") == null))
        {
            int r = RoverByName(Arg("--rover"));
            if (r >= 0) PendingRover = r;
            if (world != null && Application.CanStreamedLevelBeLoaded(world)) SceneManager.LoadScene(world);
            else if (SceneManager.sceneCountInBuildSettings > 1) SceneManager.LoadScene(1);
            else Debug.LogWarning("[TitleScreen] no world in this build to load");
            return;
        }
        var spot = truckSpot != null ? truckSpot : transform;
        bed = PickupTruck.Build(spot, new PickupTruck.Materials
        {
            paint = M("TruckPaint"), trim = M("TruckTrim"), glass = M("TruckGlass"), tire = M("Tyre"), rim = M("Rim"), chrome = M("Chrome"),
            headlight = M("Headlight"), taillight = M("Taillight"), bedLiner = M("BedLiner"), plate = M("Plate"), hitchToy = hitchAccessory || TruckCertified ? M("HitchToy") : null,
        });
        truck = spot;
        BuildProps(spot);
        ShowRover(ChosenRover);
        if (viewCamera == null) viewCamera = Camera.main;
        if (viewCamera != null)
        {
            camPos0 = viewCamera.transform.position; camRot0 = viewCamera.transform.rotation;
            pivot = truck.TransformPoint(new Vector3(0, bed.floorY, bed.centreZ));
        }
    }

    void Update()
    {
        if (viewCamera == null || truck == null) return;
        float t = Time.unscaledTime;
        UpdateCertify();
        // the thing on the hitch swings a little in the breeze (and a lot just after it is hung on)
        swing *= Mathf.Exp(-Time.unscaledDeltaTime * 0.9f);
        if (PickupTruck.HitchToy != null)
            PickupTruck.HitchToy.localRotation = Quaternion.Euler(3f * Mathf.Sin(t * 1.7f) + swing * Mathf.Sin(t * 6.3f), 0,
                                                                  2f * Mathf.Sin(t * 1.1f + 1f) + swing * 0.3f * Mathf.Sin(t * 5.1f + 0.5f));
        // slow sway round the bed, and a little breathing up and down
        var q = Quaternion.AngleAxis(swayDegrees * Mathf.Sin(t * 2 * Mathf.PI / swayPeriod), Vector3.up);
        viewCamera.transform.position = pivot + q * (camPos0 - pivot) + Vector3.up * 0.04f * Mathf.Sin(t * 2 * Mathf.PI / (swayPeriod * 0.61f));
        viewCamera.transform.rotation = q * camRot0;
    }

    // Easter egg: hold the mouse on the hitch receiver, a tooltip slowly asks "Certify Truck?", a click hangs the accessory on.
    void UpdateCertify()
    {
        if (CertifyDone)
        {
            CertifyAlpha = Mathf.Clamp01(1 - (Time.unscaledTime - doneTime - 1.2f) / 1.5f);
            return;
        }
        if (TruckCertified || PickupTruck.Hitch == null) { CertifyAlpha = 0; return; }
        Vector2 mouse = testMouse ?? (Vector2)Input.mousePosition;
        Vector3 p = PickupTruck.Hitch.position;
        Vector3 sp = viewCamera.WorldToScreenPoint(p);
        // ~12 cm round the receiver's end, at least 18 px
        float r = Mathf.Max(18f, Vector2.Distance(sp, viewCamera.WorldToScreenPoint(p + viewCamera.transform.right * 0.12f)));
        bool over = sp.z > 0 && Vector2.Distance(mouse, sp) < r && !SimMenu.MouseOverTitlePanel(mouse);
        hoverTime = over ? hoverTime + Time.unscaledDeltaTime : Mathf.Max(0, hoverTime - 3f * Time.unscaledDeltaTime);
        CertifyAlpha = Mathf.SmoothStep(0, 1, Mathf.Clamp01((hoverTime - certifyDelay) / certifyFade));
        if (over && CertifyAlpha > 0.5f && Input.GetMouseButtonDown(0)) Certify();
    }

    /// <summary>Certify the truck: the accessory goes on the hitch (and swings).</summary>
    public void Certify()
    {
        if (TruckCertified && PickupTruck.HitchToy != null) return;
        TruckCertified = true;
        PickupTruck.AddHitchToy(M("HitchToy"), M("Chrome"));
        swing = 28f;
        CertifyDone = true; doneTime = Time.unscaledTime;
        Debug.Log("[TitleScreen] truck certified");
    }

    /// <summary>Put a still copy of catalog rover <paramref name="kind"/> in the truck bed (facing out over the tailgate).</summary>
    public void ShowRover(int kind)
    {
        var cat = RoverCatalog.Load();
        if (display != null) Destroy(display.gameObject);
        display = null;
        if (cat == null || kind < 0 || kind >= cat.rovers.Count || cat.rovers[kind].prefab == null || truck == null) return;
        ChosenRover = kind;

        // An inactive copy: nothing in it wakes up (no physics, motors, sensors or ROS). Copy its meshes, then drop it.
        var staging = new GameObject("rover staging");
        staging.SetActive(false);
        var src = Instantiate(cat.rovers[kind].prefab, staging.transform);
        src.transform.SetPositionAndRotation(Vector3.zero, Quaternion.identity);
        var root = new GameObject($"{cat.rovers[kind].label} (display)").transform;
        root.SetParent(transform, false);
        CopyMeshes(src.transform, root);
        // the payload: the arm on its mount (where RoverPayload would put it); placed after the rover so it doesn't shift it
        var payload = src.GetComponent<RoverPayload>();
        GameObject arm = null;
        if (ChosenConfig == RoverPayload.Configuration.Arm && payload != null && payload.Supports(RoverPayload.Configuration.Arm))
        {
            arm = Instantiate(payload.armPrefab, staging.transform);
            arm.transform.SetPositionAndRotation(payload.armMount.position, payload.armMount.rotation);
        }

        // Facing out of the truck (its forward = the truck's back), wheels on the bed floor, its front up at the dropped
        // tailgate: ready to roll out.
        root.rotation = truck.rotation * Quaternion.Euler(0, 180, 0);
        var b = Bounds(root);
        var local = truck.InverseTransformVector(b.size);
        float len = Mathf.Min(Mathf.Abs(local.z), bed.length);
        var floor = truck.TransformPoint(new Vector3(0, bed.floorY, bed.centreZ - bed.length / 2 + len / 2 + 0.06f));
        root.position += new Vector3(floor.x - b.center.x, floor.y + 0.003f - b.min.y, floor.z - b.center.z);
        if (arm != null) CopyMeshes(arm.transform, root);
        Destroy(staging);
        display = root;
    }

    /// <summary>Which configurations catalog rover <paramref name="kind"/> can carry (NONE always; the rover lab isn't modelled).</summary>
    public static bool Supports(int kind, RoverPayload.Configuration c)
    {
        if (c == RoverPayload.Configuration.None) return true;
        var cat = RoverCatalog.Load();
        if (cat == null || kind < 0 || kind >= cat.rovers.Count || cat.rovers[kind].prefab == null) return false;
        var p = cat.rovers[kind].prefab.GetComponent<RoverPayload>();
        return p != null && RoverPayload.Implemented(c) && p.Supports(c);
    }

    // Copy the visible meshes under src (an inactive copy at the origin, so world = rover space) into root.
    static void CopyMeshes(Transform src, Transform root)
    {
        foreach (var r in src.GetComponentsInChildren<MeshRenderer>(true))
        {
            if (!r.enabled || r.GetComponent<TMPro.TMP_Text>() != null || r.GetComponent<TextMesh>() != null || r.GetComponent<Camera>() != null || !ActiveUnder(r.transform, src)) continue;
            var mf = r.GetComponent<MeshFilter>();
            if (mf == null || mf.sharedMesh == null) continue;
            var go = new GameObject(r.name);
            go.transform.SetParent(root, false);
            go.transform.localPosition = r.transform.position;
            go.transform.localRotation = r.transform.rotation;
            go.transform.localScale = r.transform.lossyScale;
            go.AddComponent<MeshFilter>().sharedMesh = mf.sharedMesh;
            go.AddComponent<MeshRenderer>().sharedMaterials = r.sharedMaterials;
        }
    }

    // active in the prefab (the staging parent is inactive, so activeInHierarchy can't tell)
    static bool ActiveUnder(Transform t, Transform root)
    {
        for (; t != null && t != root.parent; t = t.parent) if (!t.gameObject.activeSelf) return false;
        return true;
    }

    static Bounds Bounds(Transform root)
    {
        var rs = root.GetComponentsInChildren<Renderer>();
        if (rs.Length == 0) return new Bounds(root.position, Vector3.zero);
        var b = rs[0].bounds;
        foreach (var r in rs) b.Encapsulate(r.bounds);
        return b;
    }

    // ---- the staging area: a pop-up canopy with a table (laptop, tool case), cones, a cooler

    void BuildProps(Transform spot)
    {
        var props = new GameObject("Staging area").transform;
        props.SetParent(spot, false);
        // canopy beside the truck (right side, a little ahead of the tailgate)
        var canopy = new GameObject("Pop-up canopy").transform;
        canopy.SetParent(props, false);
        canopy.localPosition = new Vector3(3.6f, 0, 3.2f);
        canopy.localRotation = Quaternion.Euler(0, 8, 0);
        const float S = 3f, H = 2.25f;
        foreach (var (x, z) in new[] { (-1, -1), (1, -1), (1, 1), (-1, 1) })
            PickupTruck.Box(canopy, "Leg", new Vector3(x * S / 2, H / 2, z * S / 2), new Vector3(0.04f, H, 0.04f), M("CanopyFrame"));
        PickupTruck.Box(canopy, "Frame", new Vector3(0, H, 0), new Vector3(S, 0.05f, S), M("CanopyFrame"));
        var roof = PickupTruck.Part(canopy, "Roof", Pyramid(S + 0.06f, 0.55f), M("Canopy"));
        roof.transform.localPosition = new Vector3(0, H + 0.02f, 0);
        foreach (var (x, z, w, d) in new[] { (0f, -S / 2, S, 0.01f), (0f, S / 2, S, 0.01f), (-S / 2, 0f, 0.01f, S), (S / 2, 0f, 0.01f, S) })
            PickupTruck.Box(canopy, "Valance", new Vector3(x, H - 0.1f, z), new Vector3(w + 0.06f, 0.22f, d + 0.06f), M("Canopy"));

        // folding table with a laptop and a tool case
        var table = new GameObject("Table").transform;
        table.SetParent(canopy, false);
        table.localPosition = new Vector3(0, 0, 0.3f);
        PickupTruck.Box(table, "Top", new Vector3(0, 0.74f, 0), new Vector3(1.8f, 0.04f, 0.75f), M("TableTop"));
        foreach (var (x, z) in new[] { (-0.85f, -0.32f), (0.85f, -0.32f), (0.85f, 0.32f), (-0.85f, 0.32f) })
            PickupTruck.Box(table, "Leg", new Vector3(x, 0.36f, z), new Vector3(0.03f, 0.72f, 0.03f), M("CanopyFrame"));
        var laptop = new GameObject("Laptop").transform;
        laptop.SetParent(table, false);
        laptop.localPosition = new Vector3(-0.35f, 0.76f, -0.05f);
        laptop.localRotation = Quaternion.Euler(0, 200, 0);
        PickupTruck.Box(laptop, "Base", new Vector3(0, 0.01f, 0), new Vector3(0.36f, 0.02f, 0.25f), M("Laptop"));
        var lid = new GameObject("Lid").transform;
        lid.SetParent(laptop, false);
        lid.localPosition = new Vector3(0, 0.02f, 0.12f);
        lid.localRotation = Quaternion.Euler(-105, 0, 0);
        PickupTruck.Box(lid, "Back", new Vector3(0, 0.12f, 0), new Vector3(0.36f, 0.24f, 0.012f), M("Laptop"));
        PickupTruck.Box(lid, "Screen", new Vector3(0, 0.12f, -0.007f), new Vector3(0.33f, 0.21f, 0.002f), M("LaptopScreen"));
        PickupTruck.Box(table, "Tool case", new Vector3(0.45f, 0.84f, 0.05f), new Vector3(0.5f, 0.16f, 0.3f), M("Case"));
        PickupTruck.Box(table, "Case handle", new Vector3(0.45f, 0.93f, 0.05f), new Vector3(0.16f, 0.025f, 0.03f), M("TruckTrim"));

        // cones marking the start lane behind the truck
        foreach (var (x, z) in new[] { (-1.6f, -3.2f), (1.6f, -3.2f), (-1.6f, -6.0f), (1.6f, -6.0f) })
        {
            var cone = new GameObject("Cone").transform;
            cone.SetParent(props, false);
            cone.localPosition = new Vector3(x, 0, z);
            PickupTruck.Box(cone, "Base", new Vector3(0, 0.015f, 0), new Vector3(0.36f, 0.03f, 0.36f), M("Cone"));
            PickupTruck.Part(cone, "Body", PickupTruck.Frustum(0.15f, 0.03f, 0.68f, 20), M("Cone")).transform.localPosition = new Vector3(0, 0.03f, 0);
            PickupTruck.Part(cone, "Band", PickupTruck.Frustum(0.105f, 0.075f, 0.13f, 20), M("ConeBand")).transform.localPosition = new Vector3(0, 0.30f, 0);
        }

        // cooler by the canopy
        var cooler = new GameObject("Cooler").transform;
        cooler.SetParent(props, false);
        cooler.localPosition = new Vector3(2.6f, 0, 2.2f);
        cooler.localRotation = Quaternion.Euler(0, 20, 0);
        PickupTruck.Box(cooler, "Box", new Vector3(0, 0.19f, 0), new Vector3(0.62f, 0.38f, 0.40f), M("Cooler"));
        PickupTruck.Box(cooler, "Lid", new Vector3(0, 0.40f, 0), new Vector3(0.64f, 0.05f, 0.42f), M("CoolerLid"));
    }

    // Four-sided canopy roof: a square base of side s at y = 0, peak h above.
    static Mesh Pyramid(float s, float h)
    {
        float a = s / 2;
        var c = new[] { new Vector3(-a, 0, -a), new Vector3(a, 0, -a), new Vector3(a, 0, a), new Vector3(-a, 0, a) };
        var top = new Vector3(0, h, 0);
        var v = new List<Vector3>(); var t = new List<int>();
        for (int i = 0; i < 4; i++)
        {
            int b = v.Count;
            v.Add(c[i]); v.Add(top); v.Add(c[(i + 1) % 4]);
            t.AddRange(new[] { b, b + 1, b + 2 });
            // underside, so the canopy is not see-through from below
            v.Add(c[i]); v.Add(top); v.Add(c[(i + 1) % 4]);
            t.AddRange(new[] { b + 3, b + 5, b + 4 });
        }
        var mesh = new Mesh { name = "Canopy roof" };
        mesh.SetVertices(v); mesh.SetTriangles(t, 0); mesh.RecalculateNormals(); mesh.RecalculateBounds();
        return mesh;
    }
}
