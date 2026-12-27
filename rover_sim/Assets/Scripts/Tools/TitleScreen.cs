using System;
using System.Collections.Generic;
using System.Linq;
using SimFlake;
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
    float hoverTime, doneTime;
    int certifyFrame = -1;
    [Tooltip("Degrees the camera sways left and right, and the period (s).")]
    public float swayDegrees = 3f, swayPeriod = 26f;
    [Tooltip("Scenery scattered at run time (BuildScenery): the desert shrub material (SimFlake/DesertShrub + the URC site's card atlas) " +
             "and rock materials (one per stone colour). The builder sets them; without them there is no scenery.")]
    public Material shrubMaterial;
    public List<Material> rockMaterials = new List<Material>();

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
        ("DishWhite",    new Color(0.90f, 0.90f, 0.88f), 0.45f, 0f, Color.black),   // the comms station ("death ray")
        ("Aluminium",    new Color(0.72f, 0.73f, 0.75f), 0.55f, 0.85f, Color.black),
        ("Enclosure",    new Color(0.58f, 0.59f, 0.58f), 0.35f, 0.1f, Color.black),
        ("EnclosureRed", new Color(0.72f, 0.05f, 0.04f), 0.45f, 0f, Color.black),
        ("StandBlack",   new Color(0.04f, 0.04f, 0.045f), 0.35f, 0.2f, Color.black),
        ("CableBlack",   new Color(0.02f, 0.02f, 0.02f), 0.3f, 0f, Color.black),
        ("ExtCord",      new Color(0.95f, 0.36f, 0.06f), 0.4f, 0f, Color.black),
        ("Cardboard",    new Color(0.63f, 0.48f, 0.30f), 0.1f, 0f, Color.black),
        ("WaterJug",     new Color(0.20f, 0.42f, 0.75f), 0.7f, 0f, Color.black),
        ("LedStrip",     new Color(0.80f, 0.82f, 0.85f), 0.6f, 0f, new Color(0.02f, 0.02f, 0.02f)),  // lamps: lit at night (SetTimeOfDay)
        ("WorkLight",    new Color(0.95f, 0.70f, 0.05f), 0.4f, 0f, Color.black),
    };

    /// <summary>Emission of the lamp materials at night (by day they keep their Specs emission).</summary>
    static readonly (string name, Color emission)[] NightEmission =
    {
        ("Headlight", new Color(2.4f, 2.3f, 2.1f)),
        ("Taillight", new Color(1.6f, 0.03f, 0.02f)),
        ("LedStrip",  new Color(1.9f, 1.95f, 2.0f)),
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

    static readonly string[] AutomationFlags = { "--play-shots", "--gun-motion", "--hands-anim", "--astro-audio", "--astro-live", "--soil-demo", "--sim-menu-shots", "--actor-shots", "--character-shots", "--shotgun-shots", "--parkour-shots", "--item-shots", "--gun-anim-shots", "--pistol-shots", "--pistol-anim", "--ragdoll-shots", "--gun-run-shots", "--loco-shots",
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

    /// <summary>Time of day on the title screen (TIME OF DAY on the menu), carried into the world started from it. Random at
    /// start-up (or --time-of-day), then kept for the session.</summary>
    public static int ChosenTime = -1;
    SkyEnvironment sky;

    void Awake()
    {
        Instance = this;
        if (ChosenRover < 0) ChosenRover = DefaultRover();
        // runtime copies, so lamps switched on at night never change the material assets (in the editor)
        for (int i = 0; i < materials.Count; i++)
            if (materials[i] != null) materials[i] = new Material(materials[i]) { name = materials[i].name };
    }

    void OnDestroy() { if (Instance == this) Instance = null; }

    void Start()
    {
        // Automated runs and --world skip the title: load a world now (by name, else the first one after the title).
        string world = Arg("--world") ?? Arg("--audio-scene");
        bool auto = Application.isBatchMode || Array.Exists(AutomationFlags, Flag);
        if ((Arg("--motion-only") ?? "").Contains("title")) { world = null; auto = false; }     // the motion test looks at the title itself
        // a network client loads whatever world the host is in (SimFlake.Net.NetSession); in batchmode it needs no title either
        if (SimFlake.Net.NetSession.IsClient && Application.isBatchMode) return;
        if (!SimFlake.Net.NetSession.IsClient && (world != null || (auto && Arg("--title-shots") == null)))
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
        BuildGround(spot);
        BuildComms(spot);
        BuildScenery(spot);
        BuildNightLights(spot);
        PutOnSprings(spot);
        ShowRover(ChosenRover, drop: false);
        if (viewCamera == null) viewCamera = Camera.main;
        if (viewCamera != null)
        {
            camPos0 = viewCamera.transform.position; camRot0 = viewCamera.transform.rotation;
            pivot = truck.TransformPoint(new Vector3(0, bed.floorY, bed.centreZ));
            intro.Set(1);
        }
        sky = FindObjectOfType<SkyEnvironment>();
        if (ChosenTime < 0)
            ChosenTime = Arg("--time-of-day") != null && sky != null ? (int)sky.timeOfDay
                       : UnityEngine.Random.Range(0, Enum.GetValues(typeof(SkyEnvironment.TimeOfDay)).Length);
        SetTimeOfDay((SkyEnvironment.TimeOfDay)ChosenTime);
    }

    /// <summary>Sets the title's time of day (sky, sun, and at night the truck's lamps and the camp lights). <paramref name="smooth"/>: the
    /// evening falls in a second and a half, and the lamps come on one after the other as it gets dark.</summary>
    public void SetTimeOfDay(SkyEnvironment.TimeOfDay t, bool smooth = false)
    {
        ChosenTime = (int)t;
        if (sky != null) { if (smooth) sky.Blend(t, sky.weather, SkyTime); else sky.Set(t, sky.weather); }
        bool night = t == SkyEnvironment.TimeOfDay.Night;
        lampClock = smooth ? 0 : 99;
        lampsOn = night;
        UpdateLamps(0);
    }

    // ---- the lamps, each with its own moment: someone walks round the camp switching them on
    const float SkyTime = 1.5f;
    sealed class Lamp { public Light light; public float full, on; public string glow; public float level; }
    readonly List<Lamp> lamps = new List<Lamp>();
    float lampClock = 99; bool lampsOn, lampsMoving = true;

    void UpdateLamps(float dt)
    {
        lampClock += dt;
        if (!lampsMoving && lampClock > 10 && dt > 0) return;
        lampsMoving = false;
        foreach (var l in lamps)
        {
            float want = lampsOn && lampClock >= l.on ? 1 : !lampsOn && lampClock >= 0.25f + 0.3f * (l.on - 0.6f) ? 0 : l.level;
            // a filament takes ~0.15 s to get bright and a little longer to go dark
            l.level = dt <= 0 || lampClock > 10 ? want : Mathf.MoveTowards(l.level, want, dt / (want > l.level ? 0.16f : 0.22f));
            float b = l.level * l.level;
            if (l.light != null) { l.light.enabled = l.level > 0; l.light.intensity = l.full * b; }
            if (l.glow != null) Glow(l.glow, b);
            if (l.level != (lampsOn ? 1 : 0)) lampsMoving = true;
        }
    }

    void Glow(string name, float k)
    {
        Color day = Color.black, night = Color.black;
        foreach (var sp in Specs) if (sp.name == name) day = sp.emission;
        foreach (var (n, glow) in NightEmission) if (n == name) night = glow;
        var m = M(name);
        m.EnableKeyword("_EMISSION");
        m.SetColor("_EmissionColor", Color.Lerp(day, night, k));
    }

    // ---- night: headlights, the cab's cargo lamp and LED strips under the bed rails (so the rover in the bed shows), a
    // battery work light on a stand behind the tailgate aimed at the bed, a lantern under the canopy. Off by day.

    void BuildNightLights(Transform spot)
    {
        lamps.Add(new Lamp { glow = "Headlight", on = 0.62f }); lamps.Add(new Lamp { glow = "Taillight", on = 0.62f }); lamps.Add(new Lamp { glow = "LedStrip", on = 0.8f });
        Light AddLamp(Transform parent, string name, Vector3 pos, Vector3 aim, LightType type, Color color, float intensity, float range,
                   float angle = 0, bool shadows = false)
        {
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.transform.localPosition = pos;
            if (aim != Vector3.zero) go.transform.localRotation = Quaternion.LookRotation(aim);
            var l = go.AddComponent<Light>();
            l.type = type; l.color = color; l.intensity = intensity; l.range = range;
            if (type == LightType.Spot) { l.spotAngle = angle; l.innerSpotAngle = angle * 0.6f; }
            l.shadows = shadows ? LightShadows.Soft : LightShadows.None;
            l.renderMode = LightRenderMode.ForcePixel;
            l.enabled = false;
            // headlights first, then the bed, the work light, the lantern last
            float on = name == "Headlight" ? 0.62f : name.StartsWith("Cargo") || name == "Bed light" ? 0.8f : name.StartsWith("Work") ? 0.98f : 1.12f;
            lamps.Add(new Lamp { light = l, full = intensity, on = on });
            return l;
        }
        var lights = new GameObject("Night lights").transform;
        lights.SetParent(spot, false);
        Color warm = new Color(1f, 0.93f, 0.82f), cool = new Color(0.92f, 0.96f, 1f);

        // headlights down the track ahead (they light the comms station)
        foreach (float x in new[] { -0.69f, 0.69f })
            AddLamp(lights, "Headlight", new Vector3(x, 0.93f, 5.05f), new Vector3(x * 0.15f, -0.12f, 1), LightType.Spot, warm, 2.6f, 35f, 70f, x < 0);
        // cargo lamp under the third brake light, shining back into the bed
        PickupTruck.Box(lights, "Cargo lamp", new Vector3(0, 1.755f, 1.775f), new Vector3(0.18f, 0.025f, 0.035f), M("LedStrip"));
        AddLamp(lights, "Cargo lamp light", new Vector3(0, 1.72f, 1.70f), new Vector3(0, -1f, -0.7f), LightType.Spot, warm, 2.4f, 5f, 115f, true);
        // LED strips under both bed rails, and the light they spread in the bed
        float rail = bed.width / 2 - 0.012f, top = PickupTruck.BedTopY - 0.045f;
        foreach (float sx in new[] { -1f, 1f })
            PickupTruck.Box(lights, "Bed LED strip", new Vector3(sx * rail, top, bed.centreZ), new Vector3(0.012f, 0.012f, bed.length - 0.1f), M("LedStrip"));
        AddLamp(lights, "Bed light", new Vector3(0, PickupTruck.BedTopY - 0.08f, bed.centreZ), Vector3.zero, LightType.Point, cool, 1.3f, 2.6f);

        // work light on a stand behind the tailgate (right, by the cooler), aimed into the bed: lights the rover's face
        var stand = new GameObject("Work light").transform;
        stand.SetParent(spot, false);
        stand.localPosition = new Vector3(1.75f, 0, -1.9f);
        Tripod(stand, collar: 0.45f, foot: 0.35f, brace: 0.18f, legR: 0.009f, M("StandBlack"), M("CableBlack"));
        PickupTruck.Rod(stand, "Pole", new Vector3(0, 0.15f, 0), new Vector3(0, 1.45f, 0), 0.012f, M("StandBlack"));
        var target = new Vector3(0, bed.floorY + 0.35f, bed.centreZ - 0.3f);
        var head = new GameObject("Head").transform;
        head.SetParent(stand, false);
        head.localPosition = new Vector3(0, 1.55f, 0);
        head.rotation = Quaternion.LookRotation(spot.TransformPoint(target) - head.position);
        PickupTruck.Box(head, "Housing", new Vector3(0, 0, -0.02f), new Vector3(0.24f, 0.18f, 0.07f), M("WorkLight"));
        PickupTruck.Box(head, "Lens", new Vector3(0, 0, 0.017f), new Vector3(0.2f, 0.14f, 0.005f), M("LedStrip"));
        PickupTruck.Box(head, "Bracket", new Vector3(0, -0.1f, -0.02f), new Vector3(0.03f, 0.06f, 0.03f), M("StandBlack"));
        AddLamp(head, "Work light beam", new Vector3(0, 0, 0.03f), Vector3.forward, LightType.Spot, cool, 2.2f, 9f, 60f, true);

        // lantern hanging under the canopy roof
        var canopy = spot.Find("Staging area/Pop-up canopy");
        if (canopy != null)
        {
            PickupTruck.Rod(canopy, "Lantern hook", new Vector3(0, 2.25f, 0), new Vector3(0, 2.1f, 0), 0.004f, M("CableBlack"));
            PickupTruck.Box(canopy, "Lantern", new Vector3(0, 2.03f, 0), new Vector3(0.1f, 0.14f, 0.1f), M("LedStrip"));
            AddLamp(canopy, "Lantern light", new Vector3(0, 1.9f, 0), Vector3.zero, LightType.Point, warm, 1.4f, 6f, 0, true);
        }
    }

    void Update()
    {
        if (viewCamera == null || truck == null) return;
        UpdateCertify();
        // once certified, a click on the accessory pokes it
        if (TruckCertified && PickupTruck.HitchToy != null && Time.frameCount != certifyFrame && Input.GetMouseButtonDown(0) && MouseOverToy)
            Poke();
        Jiggle(Mathf.Min(Time.unscaledDeltaTime, 0.05f));
        UpdateRoverPick();
        float dt = Ease.Dt;
        UpdateLamps(dt);
        StepRover(dt);
        PlaceCamera(dt);
    }
    float clock;

    // ------------------------------------------------------------------ the camera

    [Tooltip("The view leans this far after the mouse (deg sideways, up), like someone shifting their weight to look.")]
    public Vector2 lean = new Vector2(0.9f, 0.45f);
    Ease.Glide focus, intro;
    Vector2 leanAt, leanVel;
    Vector3 seen, seenVel; float seenDist, seenDistVel;       // the rover the close-up is of: eased when another one is put in the truck

    /// <summary>Everything that moves here where it ends up, now (pictures for tests).</summary>
    public void Settle()
    {
        focus.Set(FocusRover && display != null ? 1 : 0); intro.Set(0);
        leanAt = leanVel = Vector2.zero; seenDist = 0;
        lampClock = 99; lampsMoving = true; UpdateLamps(0);
        if (sky != null) sky.FinishBlend();
        drop = 0; dropVel = tilt = tiltVel = 0; landed = true; sag = sagVel = 0; PoseRover();
        if (viewCamera != null && truck != null) PlaceCamera(0);
    }

    void PlaceCamera(float dt)
    {
        float t = clock += dt;
        // the wide view: a slow sway round the bed, a little breathing up and down, leaning after the mouse
        Vector2 m = testMouse ?? (Vector2)Input.mousePosition;
        Vector2 want = Application.isFocused || testMouse.HasValue ? new Vector2(Mathf.Clamp(m.x / Mathf.Max(1, Screen.width) * 2 - 1, -1, 1), Mathf.Clamp(m.y / Mathf.Max(1, Screen.height) * 2 - 1, -1, 1)) : Vector2.zero;
        Ease.Spring(ref leanAt.x, ref leanVel.x, want.x, 3f, dt); Ease.Spring(ref leanAt.y, ref leanVel.y, want.y, 3f, dt);
        float sway = swayDegrees * Mathf.Sin(t * 2 * Mathf.PI / swayPeriod) - lean.x * leanAt.x;
        var q = Quaternion.AngleAxis(sway, Vector3.up);
        Vector3 pos = pivot + q * (camPos0 - pivot) + Vector3.up * (0.04f * Mathf.Sin(t * 2 * Mathf.PI / (swayPeriod * 0.61f)) + 0.05f * lean.y * leanAt.y);
        Quaternion rot = q * camRot0;
        // start-up: the camera settles in from further back and higher up
        intro.Step(0, 3.2f, dt);
        if (intro.x > 0)
        {
            pos += (pos - pivot) * (0.28f * intro.x) + Vector3.up * (0.7f * intro.x);
            rot = Quaternion.AngleAxis(-7f * intro.x, Vector3.up) * rot * Quaternion.Euler(5f * intro.x, 0, 0);
        }

        // the rover page: in close, the rover framed right of the menu panel. The camera goes round and down to it on an arc (bearing,
        // height angle and distance from the rover each eased), and turns to it a little before it gets there.
        focus.Step(FocusRover && display != null ? 1f : 0f, 9.5f, dt);
        if (display != null)
        {
            float d1 = Mathf.Max(2.2f, displayBounds.size.magnitude * 1.6f);
            if (seenDist <= 0 || focus.x <= 0) { seen = displayBounds.center; seenVel = Vector3.zero; seenDist = d1; seenDistVel = 0; }
            Ease.Spring(ref seen, ref seenVel, displayBounds.center, 5f, dt);
            Ease.Spring(ref seenDist, ref seenDistVel, d1, 5f, dt);
        }
        if (focus.x > 0 && display != null)
        {
            float dist = seenDist;
            Vector3 away = Vector3.ProjectOnPlane(camPos0 - seen, Vector3.up).normalized;
            Vector3 fp = seen + Quaternion.AngleAxis(sway * 2, Vector3.up) * away * dist + Vector3.up * dist * 0.45f;
            Vector3 right = Vector3.Cross(Vector3.up, (seen - fp).normalized);
            Vector3 aim1 = seen - right * dist * 0.28f;                                  // the rover a little right of the middle
            Vector3 aim0 = pos + rot * Vector3.forward * Vector3.Dot(seen - pos, rot * Vector3.forward);
            float k = focus.x;
            Vector3 a = pos - seen, b = fp - seen;
            float ra = a.magnitude, rb = b.magnitude;
            float az = Mathf.LerpAngle(Mathf.Atan2(a.x, a.z) * Mathf.Rad2Deg, Mathf.Atan2(b.x, b.z) * Mathf.Rad2Deg, k);
            float el = Mathf.Lerp(Mathf.Asin(a.y / ra), Mathf.Asin(b.y / rb), k), r = ra * Mathf.Pow(rb / ra, k);
            pos = seen + Quaternion.Euler(0, az, 0) * new Vector3(0, Mathf.Sin(el), Mathf.Cos(el)) * r;
            float turn = Mathf.Lerp(k, focus.Lead, 0.6f);
            rot = Quaternion.LookRotation(Vector3.Lerp(aim0, aim1, turn) - pos);
        }
        viewCamera.transform.SetPositionAndRotation(pos, rot);
    }

    // ------------------------------------------------------------------ the rover lands in the bed, the truck gives on its springs

    // Half a car on its rear springs: ~900 kg on the rear axle (a mid-size pickup, bed nearly empty), 1.4 Hz, damping ratio 0.28 (ESTIMATES: typical ride
    // numbers). The rover is dropped in from hand height and lands on one end first. Both only ever move by millimetres after that; at rest everything is
    // where the builder put it (the springs' zero is with the rover aboard).
    const float RearMass = 900f, RideHz = 1.4f, RideDamping = 0.28f, DropHeight = 0.14f, DropTilt = 3.5f, Wheelbase = 3.26f;
    Transform sprung;                       // the truck without its wheels
    Bounds displayBounds;                   // of the rover at rest
    Vector3 restPos; Quaternion restRot;    // of the rover in the sprung frame
    float displayMass, drop, dropVel, tilt, tiltVel, sag, sagVel; bool landed = true;

    void PutOnSprings(Transform spot)
    {
        var t = spot.Find("Pickup truck");
        if (t == null) return;
        sprung = new GameObject("On its springs").transform;
        sprung.SetParent(spot, false);
        var kids = new List<Transform>();
        foreach (Transform c in t) if (c.name != "Wheel") kids.Add(c);
        var lights = spot.Find("Night lights");
        if (lights != null) kids.Add(lights);
        foreach (var c in kids) c.SetParent(sprung, false);
    }

    void StepRover(float dt)
    {
        if (sprung == null) return;
        dt = Mathf.Min(dt, 0.05f);
        if (landed && drop == 0 && tilt == 0 && Mathf.Abs(sag) < 2e-6f && Mathf.Abs(sagVel) < 2e-5f) { if (sag != 0) { sag = sagVel = 0; PoseRover(); } return; }
        const int N = 4; float h = dt / N, w = 2 * Mathf.PI * RideHz;
        for (int i = 0; i < N; i++)
        {
            float rest = landed ? 0 : displayMass * 9.81f / (RearMass * w * w);          // up a little while the bed is empty
            sagVel += (-w * w * (sag - rest) - 2 * RideDamping * w * sagVel) * h;
            sag += sagVel * h;
            if (drop > 0 || dropVel != 0)
            {
                dropVel -= 9.81f * h; drop += dropVel * h;
                if (drop <= 0)
                {
                    landed = true;
                    sagVel -= displayMass * -dropVel * 0.55f / RearMass;                  // the end that touches first carries about half
                    tiltVel -= 25f;
                    drop = 0; dropVel = dropVel < -0.6f ? -dropVel * 0.16f : 0;           // rubber on a bed liner: hardly a bounce
                }
            }
            if (landed && (tilt > 0 || tiltVel != 0))
            {
                tiltVel -= 900f * h; tilt += tiltVel * h;                                // rocks down onto its other wheels (g / half its length)
                if (tilt <= 0)
                {
                    sagVel -= displayMass * Mathf.Min(1.2f, -tiltVel * Mathf.Deg2Rad * 0.5f) * 0.5f / RearMass;
                    tilt = 0; tiltVel = tiltVel < -30f ? -tiltVel * 0.22f : 0;
                }
            }
        }
        PoseRover();
    }

    void PoseRover()
    {
        if (sprung == null) return;
        // the body turns about the front axle
        float zf = bed.centreZ + Wheelbase * 0.86f, a = Mathf.Atan2(sag, Wheelbase) * Mathf.Rad2Deg;
        var turn = Quaternion.Euler(a, 0, 0);
        sprung.localPosition = sag == 0 ? Vector3.zero : new Vector3(0, 0, zf) - turn * new Vector3(0, 0, zf);
        sprung.localRotation = sag == 0 ? Quaternion.identity : turn;
        if (display == null) return;
        // tilted about the wheels at the tailgate, which touch first
        var hinge = new Vector3(0, bed.floorY, hingeZ);
        var r = Quaternion.Euler(-tilt, 0, 0);
        display.localRotation = tilt == 0 ? restRot : r * restRot;
        display.localPosition = (tilt == 0 ? restPos : hinge + r * (restPos - hinge)) + Vector3.up * drop;
    }
    float hingeZ;

    // ------------------------------------------------------------------ clicking the rover (its page in the menu)

    /// <summary>The menu's rover page is open: the camera goes in close to the rover.</summary>
    [NonSerialized] public bool FocusRover;
    /// <summary>0..1: the "CONFIGURE ROVER" tip by the mouse while it is on the rover (the menu draws it).</summary>
    public float RoverHover { get; private set; }
    /// <summary>The rover in the truck was clicked (the menu opens its rover page).</summary>
    public static event Action RoverClicked;

    /// <summary>The mouse (or testMouse) is on the rover in the bed: a ray from the camera through it meets the rover's box
    /// (not while it is on the menu panel or a window of it).</summary>
    public bool MouseOverRover
    {
        get
        {
            if (display == null || viewCamera == null) return false;
            Vector2 mouse = testMouse ?? (Vector2)Input.mousePosition;
            if (SimMenu.MouseOverTitlePanel(mouse)) return false;
            // the rover's whole box (mast and arm included): easy to hit
            return displayBounds.IntersectRay(viewCamera.ScreenPointToRay(mouse));
        }
    }

    void UpdateRoverPick()
    {
        bool over = !FocusRover && MouseOverRover;
        RoverHover = Mathf.MoveTowards(RoverHover, over ? 1f : 0f, Ease.Dt / 0.15f);
        if (over && Input.GetMouseButtonDown(0)) ClickRover();
    }

    /// <summary>The middle of the rover shown in the bed (tests aim the mouse there).</summary>
    public Vector3 RoverCentre { get { if (display == null) return Vector3.zero; var b = displayBounds; return b.center - Vector3.up * b.size.y * 0.2f; } }

    /// <summary>As a click on the rover does (tests).</summary>
    public void ClickRover() { RoverHover = 0; RoverClicked?.Invoke(); }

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
        jiggleFor = null;                                   // new body: rest pose from scratch
        Jiggle(0);
        Poke(1.4f);                                          // hung on with a swing
        certifyFrame = Time.frameCount;
        CertifyDone = true; doneTime = Time.unscaledTime;
        Debug.Log("[TitleScreen] truck certified");
    }

    // ---- jiggle physics for the hitch accessory. The whole thing is a damped pendulum about the hitch pin (two axes: fore-aft
    // and sideways), nudged by a light breeze. Each lobe is a soft body on its own stiff, lightly damped spring, shaken by
    // the acceleration of the point it hangs from and by gravity turning with the swing; it squashes and stretches with
    // its spring (volume kept). Clicking it (once certified) pokes it. Unscaled time, 2 ms substeps.

    [Tooltip("Pendulum: natural frequency (rad/s, ~a 8 cm hang) and damping ratio. Lobes: spring frequency (rad/s) and damping ratio.")]
    public float swingOmega = 10.5f, swingDamping = 0.05f, lobeOmega = 55f, lobeDamping = 0.07f;
    [Tooltip("How hard a click pokes it (rad/s of swing).")]
    public float pokeStrength = 7f;

    Vector2 swingAngle, swingRate;                  // rad: about the truck's x axis (fore-aft) and z axis (sideways)
    Transform jiggleFor;
    Transform[] lobes = new Transform[0];
    Vector3[] lobeRest, lobeScale, lobeOff, lobeVel, anchorPrev, anchorPrev2;
    float jiggleTime;

    /// <summary>Largest swing (deg) and lobe wobble (mm) right now, for tests.</summary>
    public float SwingDeg => swingAngle.magnitude * Mathf.Rad2Deg;
    public float LobeWobbleMm { get { float m = 0; if (lobeOff != null) foreach (var o in lobeOff) m = Mathf.Max(m, o.magnitude); return m * 1000; } }

    /// <summary>The mouse (or testMouse) is on the hitch accessory.</summary>
    public bool MouseOverToy => PickupTruck.HitchToy != null && viewCamera != null && OverToy();

    bool OverToy()
    {
        var toy = PickupTruck.HitchToy;
        Vector2 mouse = testMouse ?? (Vector2)Input.mousePosition;
        Vector3 p = toy.TransformPoint(new Vector3(0, -0.06f, 0));
        Vector3 sp = viewCamera.WorldToScreenPoint(p);
        float r = Mathf.Max(18f, Vector2.Distance(sp, viewCamera.WorldToScreenPoint(p + viewCamera.transform.right * 0.07f)));
        return sp.z > 0 && Vector2.Distance(mouse, sp) < r && !SimMenu.MouseOverTitlePanel(mouse);
    }

    /// <summary>Poke the accessory: a swing in a random direction (mostly away from the camera) and the lobes knocked about.</summary>
    public void Poke(float strength = 1f)
    {
        if (PickupTruck.HitchToy == null) return;
        float a = UnityEngine.Random.Range(-0.9f, 0.9f);
        swingRate += new Vector2(Mathf.Cos(a), Mathf.Sin(a)) * pokeStrength * strength * UnityEngine.Random.Range(0.8f, 1.2f);
        if (lobeVel != null)
            for (int i = 0; i < lobeVel.Length; i++)
                lobeVel[i] += UnityEngine.Random.insideUnitSphere * 0.08f * strength + (i % 2 == 0 ? Vector3.right : Vector3.left) * 0.06f * strength;
        Debug.Log($"[TitleScreen] hitch accessory poked ({strength:F1})");
    }

    void Jiggle(float dt)
    {
        var toy = PickupTruck.HitchToy;
        if (toy == null) return;
        if (jiggleFor != toy)
        {
            jiggleFor = toy;
            var list = new List<Transform>();
            foreach (Transform c in toy) if (c.name == "Lobe") list.Add(c);
            lobes = list.ToArray();
            int n = lobes.Length;
            lobeRest = new Vector3[n]; lobeScale = new Vector3[n]; lobeOff = new Vector3[n]; lobeVel = new Vector3[n];
            anchorPrev = new Vector3[n]; anchorPrev2 = new Vector3[n];
            for (int i = 0; i < n; i++)
            {
                lobeRest[i] = lobes[i].localPosition; lobeScale[i] = lobes[i].localScale;
                anchorPrev[i] = anchorPrev2[i] = Anchor(toy, i);
            }
        }
        int steps = Mathf.CeilToInt(dt / 0.002f);
        float h = steps > 0 ? dt / steps : 0;
        var g = new Vector3(0, -9.81f, 0);
        for (int k = 0; k < steps; k++)
        {
            jiggleTime += h;
            // pendulum (pendulum-exact restoring term, so a big poke swings like a big swing), driven towards a breeze angle
            var breeze = new Vector2(0.05f * Mathf.Sin(jiggleTime * 1.7f), 0.035f * Mathf.Sin(jiggleTime * 1.1f + 1f));
            var acc = new Vector2(-swingOmega * swingOmega * (Mathf.Sin(swingAngle.x) - breeze.x), -swingOmega * swingOmega * (Mathf.Sin(swingAngle.y) - breeze.y))
                      - 2 * swingDamping * swingOmega * swingRate;
            swingRate += acc * h;
            swingAngle += swingRate * h;
            if (swingAngle.magnitude > 1.3f) { swingAngle = swingAngle.normalized * 1.3f; swingRate *= 0.5f; }   // hits the bumper
            toy.localRotation = Quaternion.Euler(swingAngle.x * Mathf.Rad2Deg, 0, swingAngle.y * Mathf.Rad2Deg);

            // lobes: spring towards rest, pushed by the anchor's acceleration and by gravity as seen in the swinging frame
            for (int i = 0; i < lobes.Length; i++)
            {
                var p = Anchor(toy, i);
                var a = h > 0 ? (p - 2 * anchorPrev[i] + anchorPrev2[i]) / (h * h) : Vector3.zero;
                anchorPrev2[i] = anchorPrev[i]; anchorPrev[i] = p;
                // in the toy's frame; at rest this is zero (the rest pose already hangs under gravity)
                var f = Quaternion.Inverse(toy.localRotation) * (g - a) - g;
                var la = -lobeOmega * lobeOmega * lobeOff[i] - 2 * lobeDamping * lobeOmega * lobeVel[i] + f;
                lobeVel[i] += la * h;
                lobeOff[i] += lobeVel[i] * h;
                if (lobeOff[i].magnitude > 0.011f) { lobeOff[i] = lobeOff[i].normalized * 0.011f; lobeVel[i] *= 0.6f; }     // the neck holds it
            }
        }
        for (int i = 0; i < lobes.Length; i++)
        {
            lobes[i].localPosition = lobeRest[i] + lobeOff[i];
            // squash and stretch: longer along y when pulled down/up from rest, thinner across (volume kept); a little sideways too
            float sy = Mathf.Clamp(1 + Mathf.Abs(lobeOff[i].y) * 18f - Mathf.Abs(lobeOff[i].x + lobeOff[i].z) * 6f, 0.75f, 1.35f);
            float sxz = 1 / Mathf.Sqrt(sy);
            lobes[i].localScale = Vector3.Scale(lobeScale[i], new Vector3(sxz, sy, sxz));
        }
    }

    // where lobe i hangs from (the pivot's parent space, i.e. truck space; the truck doesn't move)
    Vector3 Anchor(Transform toy, int i) => toy.localPosition + toy.localRotation * lobeRest[i];

    /// <summary>Put a still copy of catalog rover <paramref name="kind"/> in the truck bed (facing out over the tailgate).</summary>
    /// <param name="drop">Dropped in from hand height, the truck gives on its springs; else it simply stands there.</param>
    public void ShowRover(int kind, bool drop = true)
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
        float mass = 0;
        foreach (var b0 in staging.GetComponentsInChildren<ArticulationBody>(true)) mass += b0.mass;
        Destroy(staging);
        display = root;
        displayBounds = Bounds(root);
        if (sprung == null) return;
        // the springs' zero is with this rover aboard
        const float w0 = 2 * Mathf.PI * RideHz;
        float was = landed ? displayMass : 0;
        sag += (mass - was) * 9.81f / (RearMass * w0 * w0);
        displayMass = mass;
        // rest pose in the frame of the truck's body, as it is without any sag
        root.SetParent(sprung.parent, true);
        restPos = root.localPosition; restRot = root.localRotation;
        root.SetParent(sprung, false);
        hingeZ = truck.InverseTransformPoint(displayBounds.center).z - Mathf.Abs(truck.InverseTransformVector(displayBounds.size).z) / 2;
        landed = !drop;
        this.drop = drop ? DropHeight : 0; dropVel = 0; tilt = drop ? DropTilt : 0; tiltVel = 0;
        if (!drop) sag = sagVel = 0;
        PoseRover();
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

    // ---- the ground: flat where the camp is, gently rolling round it, a badlands mound behind the truck and ridges
    // further out (one height function, truck space, metres; the scenery and the cord sit on it). Made at run time into
    // the scene's ground object (the scene file keeps a flat plane: without the reference it stays flat).

    [Tooltip("The ground (a flat plane in the scene file): its mesh is replaced at run time by GroundHeight.")]
    public MeshFilter ground;

    static float Sq(float x) => x * x;

    /// <summary>Ground height (m) at truck-space (x, z). 0 everywhere in the camp (truck, canopy, station, start lane, camera).</summary>
    public static float GroundHeight(float x, float z)
    {
        float e = Mathf.Sqrt(Sq((x - 0.5f) / 11f) + Sq((z - 3f) / 15f));
        float open = Mathf.SmoothStep(0, 1, Mathf.InverseLerp(1f, 2.4f, e));
        if (open <= 0) return 0;
        // rolling ground: two scales of smooth noise
        float h = 1.6f * (Mathf.PerlinNoise(x * 0.02f + 31.4f, z * 0.02f + 12.9f) - 0.45f)
                + 0.5f * (Mathf.PerlinNoise(x * 0.07f + 3.3f, z * 0.07f + 51.2f) - 0.5f);
        // a capped badlands mound right behind the truck (like the one behind the camp in the team's photo), and further ridges
        h += Mound(x, z, 14f, 92f, 30f, 19f, 12f, 2.4f, 0.35f);
        h += Mound(x, z, -55f, 150f, 42f, 24f, 17f, 3.2f, -0.3f);
        h += Mound(x, z, 75f, 185f, 55f, 22f, 21f, 3.6f, 0.15f);
        h += Mound(x, z, -20f, 260f, 70f, 30f, 26f, 4f, 0.05f);
        return h * open;
    }

    // One mound: elliptical footprint (rx, rz turned by yaw rad) with a ragged outline, steep stepped sides (hard layers
    // standing out as benches), a rounded cap, and rills cut down the flanks.
    static float Mound(float x, float z, float cx, float cz, float rx, float rz, float height, float step, float yaw)
    {
        float dx = x - cx, dz = z - cz, c = Mathf.Cos(yaw), s = Mathf.Sin(yaw);
        float u = (dx * c - dz * s) / rx, v = (dx * s + dz * c) / rz;
        float r = Mathf.Sqrt(u * u + v * v);
        if (r > 2f) return 0;
        float a = Mathf.Atan2(v, u);
        r *= 1 + 0.10f * Mathf.Sin(3 * a + cx) + 0.06f * Mathf.Sin(7 * a + cz) + 0.08f * (Mathf.PerlinNoise(a * 2f + cx, cz) - 0.5f);
        float p = 1 - Mathf.SmoothStep(0, 1, Mathf.InverseLerp(0.3f, 1.15f, r));       // 1 on top .. 0 at the foot
        float h = height * Mathf.Sqrt(p);                                              // steep sides, broad top
        float k = h / step, fl = Mathf.Floor(k);
        h = Mathf.Lerp(h, (fl + Mathf.SmoothStep(0, 1, Mathf.InverseLerp(0.5f, 1f, k - fl))) * step, 0.55f);
        float flank = 4 * p * (1 - p);                                                 // 0 on top and at the foot
        h -= 0.08f * height * flank * Mathf.Pow(0.5f + 0.5f * Mathf.Sin(a * 26f + 3f * Mathf.PerlinNoise(r * 4f, a + cx)), 3f);
        return Mathf.Max(h, 0);
    }

    // Steepness (rise over run) of the ground at (x, z).
    static float Slope(float x, float z)
    {
        const float d = 0.25f;
        float gx = GroundHeight(x + d, z) - GroundHeight(x - d, z), gz = GroundHeight(x, z + d) - GroundHeight(x, z - d);
        return Mathf.Sqrt(gx * gx + gz * gz) / (2 * d);
    }

    void BuildGround(Transform spot)
    {
        if (ground == null) return;
        // a 800 m square grid, fine in the middle (0.4 m) and coarse at the edge (~7 m), where the fog hides it
        const int N = 385; const float Half = 400f;
        var xs = new float[N];
        for (int i = 0; i < N; i++) { float u = i / (float)(N - 1) * 2 - 1; xs[i] = Half * (0.2f * u + 0.8f * u * u * u); }
        var v = new Vector3[N * N]; var uv = new Vector2[N * N];
        for (int j = 0; j < N; j++)
            for (int i = 0; i < N; i++)
            {
                float x = xs[i], z = xs[j] + 3f;
                v[j * N + i] = new Vector3(x, GroundHeight(x, z), z);
                uv[j * N + i] = new Vector2(x, z) / (2 * Half);     // the material repeats 400 times over 0..1 = 2 m per tile, as on the plane
            }
        var t = new int[(N - 1) * (N - 1) * 6];
        for (int j = 0, k = 0; j < N - 1; j++)
            for (int i = 0; i < N - 1; i++)
            {
                int a = j * N + i, b = a + N, c = a + 1, d = b + 1;
                t[k++] = a; t[k++] = b; t[k++] = c; t[k++] = c; t[k++] = b; t[k++] = d;
            }
        var mesh = new Mesh { name = "Title ground", indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
        mesh.vertices = v; mesh.uv = uv; mesh.triangles = t;
        mesh.RecalculateNormals(); mesh.RecalculateTangents(); mesh.RecalculateBounds();
        foreach (var col in ground.GetComponents<Collider>()) Destroy(col);     // nothing here needs it; it was the flat plane
        ground.transform.SetPositionAndRotation(spot.position, spot.rotation);
        ground.transform.localScale = Vector3.one;
        ground.sharedMesh = mesh;
    }

    // ---- the comms station ("death ray", from a photo of the team's field camp): a white 620 mm dish on a speaker-stand
    // tripod with the grey radio enclosure clamped to its pole, a tall black antenna stand beside it, cables, a case, a box.

    /// <summary>Where the comms station and the antenna stand stand (truck space): beyond the truck's nose, seen past the cab.</summary>
    public static readonly Vector3 CommsSpot = new Vector3(-2.1f, 0, 8.2f), MastSpot = new Vector3(-0.8f, 0, 11.3f);
    /// <summary>Where the dish points (truck space yaw, deg): out over the desert, three-quarters towards the camera.</summary>
    public const float CommsYaw = 205f;

    void BuildComms(Transform spot)
    {
        var station = new GameObject("Comms station (death ray)").transform;
        station.SetParent(spot, false);
        station.localPosition = CommsSpot;
        station.localRotation = Quaternion.Euler(0, CommsYaw, 0);
        Material al = M("Aluminium"), white = M("DishWhite"), black = M("CableBlack"), grey = M("Enclosure"), red = M("EnclosureRed");

        // tripod: three legs from a collar on the centre pole, braces from lower down the pole, rubber feet; telescoping pole
        Tripod(station, collar: 0.78f, foot: 0.58f, brace: 0.34f, legR: 0.011f, al, black);
        PickupTruck.Rod(station, "Pole (lower)", new Vector3(0, 0.29f, 0), new Vector3(0, 1.36f, 0), 0.018f, al);
        PickupTruck.Rod(station, "Pole clamp", new Vector3(0, 1.33f, 0), new Vector3(0, 1.40f, 0), 0.023f, black);
        PickupTruck.Rod(station, "Pole (upper)", new Vector3(0, 1.36f, 0), new Vector3(0, 2.08f, 0), 0.014f, al);

        // radio enclosure on the pole's front: grey box, red grab handle on top, two black glands and an antenna port below
        var box = new GameObject("Radio enclosure").transform;
        box.SetParent(station, false);
        box.localPosition = new Vector3(0, 1.17f, 0.095f);
        box.localRotation = Quaternion.Euler(0, -20, 0);
        PickupTruck.Box(box, "Box", Vector3.zero, new Vector3(0.22f, 0.27f, 0.12f), grey);
        PickupTruck.Box(box, "Lid", new Vector3(0, 0, 0.062f), new Vector3(0.20f, 0.25f, 0.006f), grey);
        foreach (float y in new[] { -0.12f, 0.12f })
            PickupTruck.Box(box, "Hinge", new Vector3(-0.112f, y * 0.7f, 0.05f), new Vector3(0.008f, 0.03f, 0.012f), black);
        PickupTruck.Box(box, "Label", new Vector3(0.04f, 0.07f, 0.0635f), new Vector3(0.07f, 0.04f, 0.002f), M("Plate"));
        PickupTruck.Box(box, "Handle", new Vector3(-0.03f, 0.16f, 0), new Vector3(0.13f, 0.05f, 0.08f), red);
        PickupTruck.Box(box, "Handle slot", new Vector3(-0.03f, 0.155f, 0), new Vector3(0.09f, 0.025f, 0.082f), M("TruckTrim"));
        foreach (float x in new[] { -0.06f, 0.0f })
            PickupTruck.Rod(box, "Gland", new Vector3(x, -0.135f, 0), new Vector3(x, -0.165f, 0), 0.011f, black);
        PickupTruck.Rod(box, "Antenna port", new Vector3(0.065f, -0.135f, 0), new Vector3(0.065f, -0.16f, 0), 0.007f, M("Chrome"));
        foreach (float y in new[] { -0.08f, 0.08f })
            PickupTruck.Box(box, "Pole bracket", new Vector3(0, y, -0.075f), new Vector3(0.06f, 0.025f, 0.05f), black);

        // the dish: points along its own +z, vertex 13 cm in front of the pole, tipped up a little
        var dish = new GameObject("Dish").transform;
        dish.SetParent(station, false);
        dish.localPosition = new Vector3(0, 2.0f, 0.14f);
        dish.localRotation = Quaternion.Euler(-4, 0, 0);
        PickupTruck.Part(dish, "Reflector", DishMesh(0.31f, 0.25f, 0.012f), white).transform.localRotation = Quaternion.Euler(90, 0, 0);
        PickupTruck.Rod(dish, "Feed", new Vector3(0, 0, -0.005f), new Vector3(0, 0, 0.17f), 0.016f, white);
        PickupTruck.Rod(dish, "Feed cap", new Vector3(0, 0, 0.16f), new Vector3(0, 0, 0.19f), 0.036f, white);
        PickupTruck.Box(dish, "Radio", new Vector3(0, 0, -0.055f), new Vector3(0.16f, 0.16f, 0.09f), white);
        PickupTruck.Box(dish, "Mount", new Vector3(0, -0.02f, -0.115f), new Vector3(0.06f, 0.09f, 0.05f), al);
        PickupTruck.Rod(dish, "Mount clamp", new Vector3(0, -0.07f, -0.14f), new Vector3(0, 0.03f, -0.14f), 0.022f, black);
        PickupTruck.Rod(dish, "Pole cap", new Vector3(0, 0.03f, -0.14f), new Vector3(0, 0.08f, -0.14f), 0.016f, black);

        // cables: radio down the pole to the battery case on the ground, enclosure to the dish
        var caseAt = new Vector3(0.45f, 0, -0.55f);
        PickupTruck.Box(station, "Battery case", caseAt + new Vector3(0, 0.11f, 0), new Vector3(0.48f, 0.22f, 0.36f), M("StandBlack"));
        PickupTruck.Box(station, "Case latch", caseAt + new Vector3(0, 0.15f, 0.183f), new Vector3(0.3f, 0.04f, 0.01f), M("TruckTrim"));
        PickupTruck.Box(station, "Case handle", caseAt + new Vector3(0, 0.235f, 0), new Vector3(0.14f, 0.025f, 0.03f), M("TruckTrim"));
        Cable(station, black, 0.005f, new Vector3(0.02f, 1.02f, 0.07f), new Vector3(0.025f, 0.6f, 0.03f), new Vector3(0.03f, 0.3f, 0.03f),
              new Vector3(0.12f, 0.01f, -0.1f), new Vector3(0.3f, 0.01f, -0.3f), caseAt + new Vector3(-0.1f, 0.06f, 0.18f));
        Cable(station, black, 0.004f, new Vector3(-0.06f, 1.0f, 0.1f), new Vector3(-0.04f, 1.25f, 0.04f), new Vector3(-0.02f, 1.6f, 0.02f),
              new Vector3(-0.018f, 1.9f, 0.02f), new Vector3(0, 1.95f, 0.06f));

        // tall black antenna stand (light stand with an omni on top)
        var mast = new GameObject("Antenna stand").transform;
        mast.SetParent(spot, false);
        mast.localPosition = MastSpot;
        mast.localRotation = Quaternion.Euler(0, 40, 0);
        var stand = M("StandBlack");
        Tripod(mast, collar: 0.62f, foot: 0.52f, brace: 0.26f, legR: 0.012f, stand, black);
        PickupTruck.Rod(mast, "Pole (lower)", new Vector3(0, 0.22f, 0), new Vector3(0, 1.9f, 0), 0.016f, stand);
        PickupTruck.Rod(mast, "Lock knob", new Vector3(0, 1.88f, 0), new Vector3(0.04f, 1.88f, 0), 0.012f, black);
        PickupTruck.Rod(mast, "Pole (middle)", new Vector3(0, 1.9f, 0), new Vector3(0, 2.85f, 0), 0.012f, stand);
        PickupTruck.Rod(mast, "Pole (top)", new Vector3(0, 2.85f, 0), new Vector3(0, 3.35f, 0), 0.008f, stand);
        PickupTruck.Rod(mast, "Omni", new Vector3(0, 3.35f, 0), new Vector3(0, 3.72f, 0), 0.011f, M("Enclosure"));
        Cable(mast, black, 0.004f, new Vector3(0.015f, 3.3f, 0), new Vector3(0.02f, 2.4f, 0), new Vector3(0.025f, 1.3f, 0.01f),
              new Vector3(0.03f, 0.4f, 0.02f), new Vector3(0.2f, 0.01f, 0.1f));

        // on the ground: an orange extension cord from off to the left to both stands, a cardboard box, a water jug
        var cord = M("ExtCord");
        Vector3 S(Vector3 p) => new Vector3(p.x, GroundHeight(p.x, p.z) + 0.007f, p.z);
        Cable(spot, cord, 0.0065f, Wiggle(new Vector3(-10f, 0, 18f), CommsSpot + new Vector3(0.25f, 0, -0.35f), 0.35f, 11).Select(S).ToArray());
        Cable(spot, cord, 0.0065f, Wiggle(CommsSpot + new Vector3(0.25f, 0, -0.35f), MastSpot + new Vector3(0.25f, 0, -0.1f), 0.25f, 23).Select(S).ToArray());
        var cardboard = PickupTruck.Box(spot, "Cardboard box", new Vector3(-3.0f, 0.14f, 9.0f), new Vector3(0.48f, 0.28f, 0.36f), M("Cardboard"));
        cardboard.transform.localRotation = Quaternion.Euler(0, 14, 0);
        PickupTruck.Box(cardboard.transform, "Flap", new Vector3(0, 0.5f, 0.3f), new Vector3(1.0f, 0.04f, 0.35f), M("Cardboard"))
            .transform.localRotation = Quaternion.Euler(-35, 0, 0);
        var jug = new GameObject("Water jug").transform;
        jug.SetParent(spot, false);
        jug.localPosition = MastSpot + new Vector3(0.75f, 0, -0.4f);
        PickupTruck.Rod(jug, "Body", Vector3.zero, new Vector3(0, 0.32f, 0), 0.1f, M("WaterJug"));
        PickupTruck.Rod(jug, "Neck", new Vector3(0, 0.32f, 0), new Vector3(0, 0.37f, 0), 0.03f, M("WaterJug"));
        PickupTruck.Rod(jug, "Cap", new Vector3(0, 0.37f, 0), new Vector3(0, 0.39f, 0), 0.032f, M("CoolerLid"));
    }

    // Speaker / light stand legs round a centre pole (local y up): a collar, three legs to the feet, braces, rubber feet.
    static void Tripod(Transform parent, float collar, float foot, float brace, float legR, Material leg, Material rubber)
    {
        PickupTruck.Rod(parent, "Collar", new Vector3(0, collar - 0.04f, 0), new Vector3(0, collar + 0.05f, 0), 0.027f, rubber);
        PickupTruck.Rod(parent, "Brace hub", new Vector3(0, brace - 0.025f, 0), new Vector3(0, brace + 0.025f, 0), 0.024f, rubber);
        for (int i = 0; i < 3; i++)
        {
            float a = (i * 120 + 30) * Mathf.Deg2Rad;
            var dir = new Vector3(Mathf.Sin(a), 0, Mathf.Cos(a));
            var top = new Vector3(0, collar, 0) + dir * 0.025f;
            var f = dir * foot + Vector3.up * 0.02f;
            PickupTruck.Rod(parent, "Leg", top, f, legR, leg);
            PickupTruck.Rod(parent, "Brace", new Vector3(0, brace, 0) + dir * 0.02f, Vector3.Lerp(top, f, 0.55f), legR * 0.55f, leg);
            PickupTruck.Box(parent, "Foot", dir * foot + new Vector3(0, 0.012f, 0), new Vector3(0.04f, 0.024f, 0.04f), rubber);
        }
    }

    // A cable through the points (rods between them, a small ball at each bend so the joins don't gap).
    static void Cable(Transform parent, Material mat, float r, params Vector3[] pts)
    {
        var cable = new GameObject("Cable").transform;
        cable.SetParent(parent, false);
        for (int i = 0; i + 1 < pts.Length; i++)
        {
            PickupTruck.Rod(cable, "Run", pts[i], pts[i + 1], r, mat);
            if (i > 0) PickupTruck.Box(cable, "Bend", pts[i], Vector3.one * (1.6f * r), mat);
        }
    }

    // Points on the ground from a to b, wandering sideways like a cord thrown down (seeded).
    static IEnumerable<Vector3> Wiggle(Vector3 a, Vector3 b, float amp, int seed)
    {
        var rnd = new System.Random(seed);
        var side = Vector3.Cross(Vector3.up, b - a).normalized;
        int n = Mathf.Max(2, Mathf.CeilToInt((b - a).magnitude / 0.35f));
        float p1 = (float)rnd.NextDouble() * 6, p2 = (float)rnd.NextDouble() * 6;
        for (int i = 0; i <= n; i++)
        {
            float t = i / (float)n, env = Mathf.Sin(Mathf.PI * t);
            yield return Vector3.Lerp(a, b, t) + side * amp * env * (Mathf.Sin(t * 9f + p1) * 0.7f + Mathf.Sin(t * 23f + p2) * 0.3f);
        }
    }

    // A parabolic dish opening along +y, vertex at the origin: rim radius r, focal length f, shell thickness t.
    static Mesh DishMesh(float r, float f, float t, int rings = 10, int seg = 48)
    {
        var v = new List<Vector3>(); var n = new List<Vector3>(); var tri = new List<int>();
        Vector3 Dir(float a) => new Vector3(Mathf.Cos(a), 0, Mathf.Sin(a));
        // Unity's face normal for (a, b, c) is cross(b - a, c - a): order each triangle so it faces 'want'
        void Tri(int a, int b, int c, Vector3 want)
        {
            if (Vector3.Dot(Vector3.Cross(v[b] - v[a], v[c] - v[a]), want) >= 0) tri.AddRange(new[] { a, b, c });
            else tri.AddRange(new[] { a, c, b });
        }
        // the inside (concave, facing out of the dish) and the back, each a grid of rings x segments
        foreach (float side in new[] { 1f, -1f })
        {
            int b0 = v.Count;
            for (int i = 0; i <= rings; i++)
                for (int j = 0; j <= seg; j++)
                {
                    float rr = r * i / rings, a = 2 * Mathf.PI * j / seg;
                    v.Add(Dir(a) * rr + Vector3.up * (rr * rr / (4 * f) - (side < 0 ? t : 0)));
                    n.Add((Vector3.up - Dir(a) * (rr / (2 * f))).normalized * side);
                }
            for (int i = 0; i < rings; i++)
                for (int j = 0; j < seg; j++)
                {
                    int p = b0 + i * (seg + 1) + j, q = p + seg + 1;
                    var want = n[q + 1];
                    Tri(p, q, q + 1, want);
                    if (i > 0) Tri(p, q + 1, p + 1, want);
                }
        }
        // rim band joining the two
        int rb = v.Count;
        float h = r * r / (4 * f);
        for (int j = 0; j <= seg; j++)
        {
            float a = 2 * Mathf.PI * j / seg;
            v.Add(Dir(a) * r + Vector3.up * h); n.Add(Dir(a));
            v.Add(Dir(a) * r + Vector3.up * (h - t)); n.Add(Dir(a));
        }
        for (int j = 0; j < seg; j++)
        {
            int p = rb + 2 * j;
            Tri(p, p + 1, p + 3, n[p]);
            Tri(p, p + 3, p + 2, n[p]);
        }
        var mesh = new Mesh { name = "Dish" };
        mesh.SetVertices(v); mesh.SetNormals(n); mesh.SetTriangles(tri, 0); mesh.RecalculateBounds();
        return mesh;
    }

    // ---- scenery: desert shrubs and stones round the staging area (UrcSiteProps meshes, the URC site's look), scattered
    // with a fixed seed and merged into one mesh per material, so it costs a handful of draw calls.

    [Tooltip("Shrubs out to 150 m, stones (pebbles near the camera, cobbles, a few boulders further out).")]
    public int shrubCount = 700, pebbleCount = 14000, cobbleCount = 160, boulderCount = 16;
    /// <summary>Share of each rock material among the stones (tan sandstone, red-brown ironstone, grey), in rockMaterials order.</summary>
    static readonly float[] RockShare = { 0.25f, 0.45f, 0.3f };

    void BuildScenery(Transform spot)
    {
        if (shrubMaterial == null && rockMaterials.Count == 0) return;
        int shrubs = 0, stones = 0;
        var root = new GameObject("Scenery").transform;
        root.SetParent(spot, false);
        var cam = viewCamera != null ? viewCamera : Camera.main;
        Vector3 eye = cam != null ? spot.InverseTransformPoint(cam.transform.position) : new Vector3(-2.3f, 1.5f, -3.5f);
        var rnd = new System.Random(20261130);
        float R(float a, float b) => a + (b - a) * (float)rnd.NextDouble();

        // nothing grows or lies where the staging area is in use; shrubs also stay out of the start lane and the camera's face
        bool Blocked(float x, float z, bool big)
        {
            if (x > -1.15f && x < 1.15f && z > -0.9f && z < 5.3f) return true;                              // the truck
            if (Sq(x - CommsSpot.x) + Sq(z - CommsSpot.z) < Sq(big ? 1.8f : 0.7f)) return true;
            if (Sq(x - MastSpot.x) + Sq(z - MastSpot.z) < Sq(big ? 1.3f : 0.6f)) return true;
            if (!big) return false;
            if (Sq(x - 3.6f) + Sq(z - 3.2f) < Sq(2.7f)) return true;                                        // canopy, cooler
            if (x > -2.6f && x < 2.6f && z > -10f && z < 0) return true;                                    // start lane
            return Sq(x - eye.x) + Sq(z - eye.z) < Sq(3.5f);
        }

        if (shrubMaterial != null)
        {
            var kinds = UrcSiteProps.Shrubs;
            var meshes = kinds.Select((k, i) => new[] { UrcSiteProps.ShrubMesh(k, 300 + 2 * i), UrcSiteProps.ShrubMesh(k, 301 + 2 * i) }).ToArray();
            float wsum = kinds.Sum(k => k.weight);
            var parts = new List<CombineInstance>();
            for (int tries = 0; parts.Count < shrubCount && tries < shrubCount * 20; tries++)
            {
                float d = 4.5f + 145f * Mathf.Pow(R(0, 1), 1.6f), a = R(0, 2 * Mathf.PI);      // more of them near the staging area
                float x = d * Mathf.Cos(a), z = 2.5f + d * Mathf.Sin(a);
                if (Blocked(x, z, true)) continue;
                if (Mathf.PerlinNoise(x * 0.07f + 13.1f, z * 0.07f + 7.7f) < R(0.3f, 0.75f)) continue;     // clumps and bare patches
                float pick = R(0, wsum);
                int kind = 0;
                for (; kind < kinds.Length - 1; kind++) { pick -= kinds[kind].weight; if (pick <= 0) break; }
                float w = 0.3f + 0.85f * Mathf.Pow(R(0, 1), 1.6f);                                           // mostly small
                float tall = Mathf.Min(w * R(0.85f, 1.15f), 1.05f / kinds[kind].height);
                parts.Add(new CombineInstance
                {
                    mesh = meshes[kind][rnd.Next(2)],
                    transform = Matrix4x4.TRS(new Vector3(x, GroundHeight(x, z) - 0.03f, z), Quaternion.Euler(0, R(0, 360), 0), new Vector3(w, tall, w)),
                });
            }
            Merge(root, "Shrubs", parts, shrubMaterial);
            shrubs = parts.Count;
        }

        if (rockMaterials.Count > 0)
        {
            // stones are 1 m blocks: scaled to size, tipped a little, sunk part way into the ground
            var tiny = Enumerable.Range(0, 8).Select(k => UrcSiteProps.BoulderMesh(850 + k, 0, 0.45f + 0.05f * k)).ToArray();
            var small = Enumerable.Range(0, 10).Select(k => UrcSiteProps.BoulderMesh(900 + k, 1, k % 3 == 2 ? 0.85f : 0.42f + 0.04f * k)).ToArray();
            var large = Enumerable.Range(0, 6).Select(k => UrcSiteProps.BoulderMesh(950 + k, 2, k % 3 == 2 ? 0.8f : 0.45f + 0.05f * k)).ToArray();
            var lists = rockMaterials.Select(_ => new List<CombineInstance>()).ToArray();
            void Stone(Mesh[] set, float x, float z, float size, float sink, float tilt)
            {
                var mesh = set[rnd.Next(set.Length)];
                var b = mesh.bounds;
                // on a slope the downhill side would float: sink by the rise over half the stone's width
                float y = GroundHeight(x, z) + size * (-b.min.y - b.size.y * sink - 0.5f * Mathf.Min(Slope(x, z), 1f));
                var rot = Quaternion.Euler(R(-tilt, tilt), R(0, 360), R(-tilt, tilt));
                float pick = R(0, 1);
                int m = 0;
                for (; m < lists.Length - 1; m++) { pick -= m < RockShare.Length ? RockShare[m] : 1f / lists.Length; if (pick <= 0) break; }
                lists[m].Add(new CombineInstance { mesh = mesh, transform = Matrix4x4.TRS(new Vector3(x, y, z), rot, Vector3.one * size) });
            }
            // pebbles (2-15 cm, most 2-4; the camp ground in the photo is strewn with them): evenly over the ground the camera
            // sees (a wedge out to 30 m, sway included), but only those at least ~4 px across, so far away only the bigger ones
            var fwd = cam != null ? spot.InverseTransformDirection(cam.transform.forward) : Vector3.forward;
            float yaw0 = Mathf.Atan2(fwd.z, fwd.x), half = Mathf.Deg2Rad * (cam != null ? Camera.VerticalToHorizontalFieldOfView(cam.fieldOfView, 16f / 9f) / 2 + swayDegrees + 4 : 40);
            for (int i = 0; i < pebbleCount; i++)
            {
                float d = Mathf.Sqrt(R(Sq(2.5f), Sq(30f))), a = yaw0 + R(-half, half);
                float x = eye.x + d * Mathf.Cos(a), z = eye.z + d * Mathf.Sin(a);
                float size = Mathf.Min(0.02f - 0.022f * Mathf.Log(1 - R(0, 0.999f)), 0.15f);
                if (Blocked(x, z, false) || size / Mathf.Sqrt(d * d + Sq(eye.y)) < 0.003f) continue;
                Stone(size < 0.04f ? tiny : small, x, z, size, R(0.2f, 0.4f), 15);
            }
            // cobbles (15-35 cm) out to 60 m
            for (int i = 0; i < cobbleCount; i++)
            {
                float d = Mathf.Sqrt(R(Sq(2f), Sq(60f))), a = R(0, 2 * Mathf.PI);
                float x = eye.x + d * Mathf.Cos(a), z = eye.z + d * Mathf.Sin(a);
                if (Blocked(x, z, true)) continue;
                Stone(small, x, z, R(0.15f, 0.35f), R(0.25f, 0.45f), 10);
            }
            // a few boulders (0.5-1.5 m) further out
            for (int i = 0; i < boulderCount; i++)
            {
                float d = R(14f, 140f), a = R(0, 2 * Mathf.PI);
                float x = d * Mathf.Cos(a), z = 2.5f + d * Mathf.Sin(a);
                if (Blocked(x, z, true)) continue;
                Stone(large, x, z, R(0.5f, 1.5f), R(0.2f, 0.35f), 6);
            }
            for (int m = 0; m < lists.Length; m++) Merge(root, $"Stones {m}", lists[m], rockMaterials[m]);
            stones = lists.Sum(l => l.Count);
        }
        int verts = root.GetComponentsInChildren<MeshFilter>().Sum(f => f.sharedMesh.vertexCount);
        Debug.Log($"[TitleScreen] scenery: {shrubs} shrubs, {stones} stones, {verts} vertices");
    }

    static void Merge(Transform parent, string name, List<CombineInstance> parts, Material mat)
    {
        if (parts.Count == 0 || mat == null) return;
        var mesh = new Mesh { name = name, indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
        mesh.CombineMeshes(parts.ToArray(), true, true);
        mesh.RecalculateBounds();
        PickupTruck.Part(parent, name, mesh, mat);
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
