using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;

/// <summary>
/// A double-barrelled 12-gauge (sawn-off coach gun) for testing how the rover copes with damage. LMB fires one barrel,
/// R breaks it open and reloads (the only way to reload: an empty gun just clicks; the fired cases pop out), RMB (hold) raises it to
/// the eye and looks along the rib over the iron sights (rear notch + front bead, added to the model here). Each shell is 9 pellets of 00 buckshot
/// (8.4 mm, 3.5 g, ~400 m/s) in a cone of <see cref="spreadDeg"/>; every pellet is a ray:
///   - hits on a robot part (<see cref="Damageable"/>, set up on every rover and arm by <see cref="RobotDamage.EnsureAll"/>)
///     take <see cref="pelletDamage"/> off its health (less beyond <see cref="fullDamageRange"/>): cameras go offline,
///     motors die, arm links weaken and come off, the electronics bay takes the whole rover down;
///   - the pellet's momentum pushes what it hits (articulation bodies, rigidbodies);
///   - sparks and a pellet mark on metal, dust on the ground.
/// Model: Resources/Actors/Shotgun.prefab (CC0 double-barrel by Jean PFP, OpenGameArt; set up by
/// <c>Editor/ShotgunSetup.cs</c>), held at the hip in both hands, aimed where the astronaut looks.
/// With <see cref="pump"/> it is a Mossberg 500 instead (<see cref="MossbergModel"/>, label <see cref="PumpLabel"/>): 5 shells in
/// the tube + 1 in the chamber, 18.5" cylinder bore (tighter pattern). LMB fires what is chambered; with a fired case (or nothing)
/// in the chamber LMB pumps instead (the forend back: the case flies out of the port; forward: the next shell from the tube).
/// R loads shells into the tube one at a time through the loading port until it is full (LMB stops it).
/// Both come from the command device's item menu (the Konami code, <c>Tools/SimMenuItemMenu.cs</c>).
/// </summary>
public class ShotgunItem : ActorItem
{
    // Not carried from the start: the command device's item menu (Konami code) hands one over.
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void RegisterKinds()
    {
        // kinds of item that lie in the world: dropped where their holder dies, shown on other players, copied to clients
        ItemPickup.RegisterKind(Label, Give, Model, 2.7f);
        ItemPickup.RegisterKind(PumpLabel, GivePump, PumpModel, MossbergModel.Mass);
    }

    public const string Label = "SHOTGUN", PumpLabel = "MOSSBERG 500";

    static GameObject PumpModel() => MossbergModel.Build(null);

    static GameObject Model()
    {
        var prefab = Resources.Load<GameObject>("Actors/Shotgun");
        if (prefab == null) { Debug.LogError("[Shotgun] Resources/Actors/Shotgun missing"); return null; }
        var model = Instantiate(prefab);
        model.name = "Shotgun";
        return model;
    }

    /// <summary>Drop a gun (<see cref="Label"/> or <see cref="PumpLabel"/>) 1.1 m in front of the actor, lying on its side,
    /// unless it already carries one. On a network client the host drops it (everyone sees the same one).</summary>
    public static ItemPickup DropFor(AstronautController a, string label = Label)
    {
        if (a == null || a.Hotbar == null || a.Hotbar.items.Any(it => it != null && it.itemName == label)) return null;
        if (SimFlake.Net.NetSession.IsClient) { SimFlake.Net.NetSession.Instance.RequestItemDrop(label); return null; }
        return DropAt(a.transform, a.displayName, label);
    }

    /// <summary>Drop one in front of <paramref name="t"/> for <paramref name="forWhom"/> (the one of that kind dropped for them
    /// before goes).</summary>
    public static ItemPickup DropAt(Transform t, string forWhom, string label = Label)
    {
        if (!ItemPickup.Kinds.TryGetValue(label, out var kind)) return null;
        foreach (var old in ItemPickup.All.ToArray()) if (old != null && old.label == label && old.DroppedFor == forWhom) Destroy(old.gameObject);
        var model = kind.Model();
        if (model == null) return null;
        Vector3 p = t.position + t.forward * 1.1f + Vector3.up * 0.9f;
        var rot = Quaternion.LookRotation(t.right, Vector3.up) * Quaternion.Euler(0, 0, 90);   // across the path, on its side
        var k = ItemPickup.Drop(model, label, kind.Make, p, rot, kind.Mass);
        k.DroppedFor = forWhom;
        k.GetComponent<Rigidbody>().angularVelocity = t.up * 1.5f;
        Debug.Log($"[Shotgun] {label} dropped for {forWhom} at {p:F2}");
        return k;
    }

    /// <summary>Add a shotgun to an actor's Items.</summary>
    public static ShotgunItem Give(Transform items)
    {
        var gun = new GameObject("Shotgun").AddComponent<ShotgunItem>();
        gun.transform.SetParent(items, false);
        gun.itemName = "SHOTGUN";
        gun.secret = true;
        return gun;
    }

    /// <summary>Add a Mossberg 500 to an actor's Items (full: 5 in the tube, one chambered).</summary>
    public static ShotgunItem GivePump(Transform items)
    {
        var gun = new GameObject("Mossberg 500").AddComponent<ShotgunItem>();
        gun.transform.SetParent(items, false);
        gun.itemName = PumpLabel;
        gun.secret = true;
        gun.pump = true;
        gun.spreadDeg = 0.8f;             // 18.5" cylinder bore: ~1 inch of pattern per yard
        gun.aimEyeToGrip = 0.25f;         // the cheek on the comb (estimate; nearer, the receiver filled the view)
        gun.Tube = TubeCapacity; gun.Chambered = Chamber.Live;
        return gun;
    }

    // ------------------------------------------------------------------ pump action (Mossberg 500)

    /// <summary>A Mossberg 500 (pump) instead of the double.</summary>
    [System.NonSerialized] public bool pump;
    public const int TubeCapacity = 5;
    public enum Chamber { Empty, Live, Fired }
    /// <summary>Pump: shells in the magazine tube, and what is in the chamber.</summary>
    public int Tube { get; private set; }
    public Chamber Chambered { get; private set; }
    /// <summary>s for one pump (back and forward), for pushing one shell into the tube.</summary>
    [System.NonSerialized] public float pumpTime = 0.42f, loadTime = 0.6f;
    float pumpStart = -1f, loadStart = -1f, loadPose;
    bool pumpEjected, loadingAll;
    public bool Pumping => pumpStart >= 0;
    public int Pumps { get; private set; }
    /// <summary>0 forward .. 1 all the way back.</summary>
    public float SlideBack
    {
        get
        {
            if (!Pumping) return 0;
            float u = (Time.time - pumpStart) / pumpTime;
            return u < 0.45f ? Mathf.SmoothStep(0, 1, u / 0.45f) : Mathf.SmoothStep(1, 0, (u - 0.45f) / 0.55f);
        }
    }

    void PumpPrimary()
    {
        if (Pumping) return;
        if (loadStart >= 0) { loadStart = -1; loadingAll = false; }      // stop loading: the gun comes up
        if (Chambered == Chamber.Live) { Fire(); return; }
        if (Chambered == Chamber.Fired || Tube > 0) { StartPump(); return; }
        DryFire();
    }

    /// <summary>Work the action (LMB with nothing live chambered; tests call it).</summary>
    public void StartPump() { if (!Pumping) { pumpStart = Time.time; pumpEjected = false; } }

    void UpdatePump()
    {
        if (Pumping)
        {
            float u = (Time.time - pumpStart) / pumpTime;
            // all the way back: the extractor throws what was in the chamber out of the port
            if (!pumpEjected && u >= 0.45f)
            {
                pumpEjected = true;
                if (Owner != null && Chambered != Chamber.Empty) Eject(1);
                Chambered = Chamber.Empty;
            }
            if (u >= 1f) FinishPump();
        }
        if (loadStart >= 0 && Time.time - loadStart >= loadTime)
        {
            Tube = Mathf.Min(TubeCapacity, Tube + 1);
            loadStart = loadingAll && Tube < TubeCapacity ? Time.time : -1f;
            if (loadStart < 0) loadingAll = false;
        }
        loadPose = Mathf.MoveTowards(loadPose, loadStart >= 0 ? 1f : 0f, Time.deltaTime / 0.25f);
        if (slide != null) slide.localPosition = slideRest - Vector3.forward * (MossbergModel.Stroke * SlideBack);
    }

    void FinishPump()
    {
        pumpStart = -1;
        if (Owner == null) return;          // someone else's: only the look
        Pumps++;
        if (Chambered == Chamber.Empty && Tube > 0) { Tube--; Chambered = Chamber.Live; }
    }

    string PumpStatus()
    {
        string ch = Chambered == Chamber.Live ? "<color=#ff6050>■</color>" : Chambered == Chamber.Fired ? "<color=#8a7a70>×</color>" : "□";
        var tube = new StringBuilder();
        for (int i = 0; i < TubeCapacity; i++) tube.Append(i < Tube ? "<color=#ff6050>■</color>" : "□");
        string state = Pumping ? "" : loadStart >= 0 ? "<color=#ffad2e>LOADING</color>"
                     : Chambered == Chamber.Live ? ""
                     : Chambered == Chamber.Fired || Tube > 0 ? "<color=#ffad2e>[LMB] PUMP</color>"
                     : (Time.time - dryAt < 0.6f ? "<color=#ff6050>EMPTY: [R] LOAD</color>" : "<color=#ffad2e>EMPTY: [R] LOAD</color>");
        return $"MOSSBERG 500  {ch} {tube}  {state}   [LMB] FIRE / PUMP   [RMB] AIM   [R] LOAD";
    }

    public int pelletsPerShell = 9;
    [Tooltip("Half-angle of the pellet cone (deg): 0.77 m across at 10 m. Cylinder bore: ~1 inch of pattern per yard (0.8 deg); sawn-off more.")]
    public float spreadDeg = 2.2f;
    [Tooltip("Health points one pellet takes off a part, up to fullDamageRange.")]
    public float pelletDamage = 25f;
    [Tooltip("m: full damage up to here, then falling to nothing at 4x this.")]
    public float fullDamageRange = 10f;
    public float range = 150f;
    [Tooltip("Momentum one pellet hands over (N·s): 3.5 g at ~400 m/s, most of it.")]
    public float pelletImpulse = 1.2f;
    public float reloadTime = 1.8f;
    // Iron sights (RMB). Code-only (not serialized), so changing them here always takes effect.
    /// <summary>View magnification while aiming down the sights.</summary>
    [System.NonSerialized] public float aimZoom = 1.35f;
    /// <summary>m from the eye forward to the grip while aiming (rear sight 7 cm further, front bead 49 cm further; 0.27 looked too far).</summary>
    [System.NonSerialized] public float aimEyeToGrip = 0.245f;
    /// <summary>s to raise the gun to the eye.</summary>
    [System.NonSerialized] public float aimTime = 0.18f;

    // Sight geometry in the prefab's frame (origin = right-hand grip, +z = muzzle), from the OBJ: the rib between the
    // side-by-side barrels runs level at 82.5 mm above the grip from the breech (z 0.06) to the muzzle (z 0.50).
    const float RibTop = 0.0825f, RearSightZ = 0.07f, BeadZ = 0.49f, SightTop = 0.0045f;
    /// <summary>Height of the line of sight (top of the rear notch = top of the bead) above the grip.</summary>
    const float SightLine = RibTop + SightTop;

    /// <summary>RMB held (or set by tests): aim down the sights.</summary>
    [System.NonSerialized] public bool aiming;
    /// <summary>0 at the hip .. 1 at the eye.</summary>
    public float Aim { get; private set; }

    /// <summary>Shells ready: the double's loaded barrels; the pump's tube plus a live one chambered.</summary>
    public int Loaded => pump ? Tube + (Chambered == Chamber.Live ? 1 : 0) : loaded;
    int loaded = 2;
    public bool Reloading => pump ? loadStart >= 0 : reloadStart >= 0;
    /// <summary>What the last shot hit (for tests and the log).</summary>
    public string LastReport { get; private set; } = "";
    public int ShotsFired { get; private set; }
    /// <summary>Spent cases popped out so far, and how many on the last reload (tests).</summary>
    public int ShellsEjected { get; private set; }
    public int LastEjected { get; private set; }
    /// <summary>World positions of the sights' tops (rear notch, front bead) for tests: they line up in the view while aiming.</summary>
    public Vector3 RearSightTop => model != null ? model.transform.TransformPoint(new Vector3(0, Sight, pump ? MossbergModel.RearSightZ : RearSightZ)) : Vector3.zero;
    public Vector3 FrontSightTop => model != null ? model.transform.TransformPoint(new Vector3(0, Sight, pump ? MossbergModel.BeadZ : BeadZ)) : Vector3.zero;
    float Sight => pump ? MossbergModel.SightLine : SightLine;

    GameObject model;
    Transform muzzle, forend, slide;
    Vector3 slideRest;
    float recoil, reloadStart = -1f;
    Vector3 gunPos; Quaternion gunRot = Quaternion.identity;
    static Texture2D icon;

    static Texture2D pumpIcon;
    public override Texture2D Icon => pump ? (pumpIcon != null ? pumpIcon : pumpIcon = MakeIcon((u, v) =>
    {
        // side view, all black: long barrel over the tube, ribbed forend, receiver, straight stock dropping to the left
        bool barrel = u > 0.42f && u < 0.98f && v > 0.6f && v < 0.65f;
        bool tube = u > 0.42f && u < 0.86f && v > 0.55f && v < 0.6f;
        bool fore = u > 0.5f && u < 0.7f && v > 0.52f && v < 0.63f && ((int)(u * 60) % 3 != 0 || v > 0.54f && v < 0.61f);
        bool rec = u > 0.24f && u < 0.43f && v > 0.53f && v < 0.68f;
        float sx = u - 0.24f, sy = v - 0.6f;
        bool stock = sx < 0.01f && sx > -0.23f && sy < 0.07f + sx * 0.25f && sy > -0.06f + sx * 0.6f;
        bool guard = (new Vector2(u - 0.32f, v - 0.49f)).magnitude is float d && d > 0.025f && d < 0.042f && v < 0.52f;
        if (barrel || tube) return new Color(0.32f, 0.34f, 0.37f);
        if (fore || rec || stock || guard) return new Color(0.14f, 0.14f, 0.15f);
        if (Mathf.Abs(u - 0.965f) < 0.012f && Mathf.Abs(v - 0.67f) < 0.012f) return new Color(0.9f, 0.75f, 0.35f);
        return Color.clear;
    })) : icon != null ? icon : icon = MakeIcon((u, v) =>
    {
        // side view: barrels to the right, stock bent down to the left
        bool barrel = u > 0.3f && u < 0.95f && v > 0.56f && v < 0.68f;
        bool rib = u > 0.3f && u < 0.95f && Mathf.Abs(v - 0.62f) < 0.008f;
        bool fore = u > 0.5f && u < 0.84f && v > 0.5f && v < 0.57f;
        bool action = u > 0.24f && u < 0.36f && v > 0.5f && v < 0.68f;
        float sx = u - 0.25f, sy = v - 0.55f;
        bool stock = sx < 0.02f && sx > -0.22f && sy < 0.02f && Mathf.Abs(sy - sx * 1.1f) < 0.065f;
        bool guard = (new Vector2(u - 0.34f, v - 0.46f)).magnitude is float d && d > 0.035f && d < 0.055f && v < 0.5f;
        if (rib) return new Color(0.35f, 0.36f, 0.38f);
        if (barrel || action) return new Color(0.72f, 0.73f, 0.75f);
        if (fore || stock) return new Color(0.45f, 0.25f, 0.12f);
        if (guard) return new Color(0.6f, 0.6f, 0.62f);
        return Color.clear;
    });

    public override string Status
    {
        get
        {
            if (pump) return PumpStatus();
            string shells = (Loaded >= 1 ? "<color=#ff6050>■</color>" : "□") + (Loaded >= 2 ? "<color=#ff6050>■</color>" : "□");
            return $"SHOTGUN  {shells}  {(Reloading ? "<color=#ffad2e>RELOADING</color>" : Loaded == 0 ? (Time.time - dryAt < 0.6f ? "<color=#ff6050>EMPTY: [R] RELOAD</color>" : "<color=#ffad2e>EMPTY: [R] RELOAD</color>") : "")}   [LMB] FIRE   [RMB] AIM   [R] RELOAD";
        }
    }

    public override void Primary()
    {
        if (pump) { PumpPrimary(); return; }
        if (Reloading) return;
        if (Loaded <= 0) { DryFire(); return; }
        Fire();
    }

    // Empty: the hammer clicks, nothing else (reloading is R only).
    void DryFire()
    {
        if (Owner == null || model == null) return;
        ComputePose(Owner);
        DamageEffects.Click(muzzle != null ? muzzle.position : gunPos);
        recoil = Mathf.Max(recoil, 0.12f);
        dryAt = Time.time;
    }
    float dryAt = -10f;

    public override void Reload()
    {
        if (pump)
        {
            // one shell at a time through the loading port, until the tube is full (LMB stops)
            if (Tube < TubeCapacity && !Pumping) { loadingAll = true; if (loadStart < 0) loadStart = Time.time; }
            return;
        }
        if (!Reloading && Loaded < 2) StartReload();
    }

    /// <summary>Multiplayer: how many cases this gun has popped out. On other players' copy of it (no owner here) a rise pops the
    /// same number out of the copy where it is now, so everyone sees (and the host simulates) the empties.</summary>
    public override int NetState
    {
        get => ShellsEjected & 0xFFFF;
        set
        {
            if (Owner != null) return;                         // ours: we pop them ourselves
            if (netEjected < 0) { netEjected = value; return; }
            int d = (value - netEjected) & 0xFFFF;
            netEjected = value;
            if (d > 0 && d <= 2 && model != null)
            {
                gunPos = model.transform.position; gunRot = model.transform.rotation;
                Eject(d);
                if (pump) { pumpStart = Time.time - pumpTime * 0.45f; pumpEjected = true; }    // the forend is back now
            }
        }
    }
    int netEjected = -1;
    public override void Held(bool primary, bool secondary) { aiming = secondary; }
    public override float Zoom => Mathf.Lerp(1f, aimZoom, Mathf.SmoothStep(0, 1, Aim));
    public override bool HidesCrosshair => Aim > 0.5f;

    // Breaking it open pops out only the fired cases (one after one shot, both after two); unfired shells stay in.
    void StartReload() { reloadStart = Time.time; spentAtReload = 2 - Loaded; ejected = false; }

    protected override void OnSelectedChanged(bool s)
    {
        if (s) RobotDamage.EnsureAll();
        else
        {
            if (pump) { if (Pumping) { pumpEjected = true; FinishPump(); } loadStart = -1; loadingAll = false; loadPose = 0; }
            else if (Reloading) { reloadStart = -1; loaded = 2; }
            aiming = false; Aim = 0;
        }
    }

    // ------------------------------------------------------------------ model

    GameObject Build(Transform parent)
    {
        if (pump)
        {
            var mg = MossbergModel.Build(parent);
            muzzle = mg.transform.Find("Muzzle");
            slide = mg.transform.Find("Slide");
            forend = slide != null ? slide.Find("Forend") : null;
            if (slide != null) slideRest = slide.localPosition;
            return mg;
        }
        var prefab = Resources.Load<GameObject>("Actors/Shotgun");
        GameObject g;
        if (prefab != null) g = Instantiate(prefab, parent, false);
        else
        {
            // stand-in if the asset is missing: grip at the origin, +z = muzzle
            g = new GameObject("Shotgun (stand-in)");
            g.transform.SetParent(parent, false);
            var steel = Mat(new Color(0.6f, 0.6f, 0.62f), 0.7f, 0.9f); var wood = Mat(new Color(0.4f, 0.22f, 0.1f), 0.4f);
            foreach (float x in new[] { -0.012f, 0.012f })
                Box(g.transform, "barrel", new Vector3(x, 0.04f, 0.29f), new Vector3(0.022f, 0.24f, 0.022f), steel, PrimitiveType.Cylinder).transform.localRotation = Quaternion.Euler(90, 0, 0);
            Box(g.transform, "action", new Vector3(0, 0.03f, 0.04f), new Vector3(0.04f, 0.05f, 0.1f), steel);
            Box(g.transform, "forend", new Vector3(0, 0.015f, 0.22f), new Vector3(0.035f, 0.025f, 0.2f), wood);
            Box(g.transform, "grip", new Vector3(0, -0.03f, -0.06f), new Vector3(0.035f, 0.05f, 0.18f), wood).transform.localRotation = Quaternion.Euler(-25, 0, 0);
            new GameObject("Muzzle").transform.SetParent(g.transform, false); g.transform.Find("Muzzle").localPosition = new Vector3(0, 0.04f, 0.53f);
            new GameObject("Forend").transform.SetParent(g.transform, false); g.transform.Find("Forend").localPosition = new Vector3(0, 0.01f, 0.24f);
        }
        foreach (var c in g.GetComponentsInChildren<Collider>()) Destroy(c);
        foreach (var r in g.GetComponentsInChildren<Renderer>()) r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.On;
        muzzle = g.transform.Find("Muzzle");
        forend = g.transform.Find("Forend");
        AddSights(g.transform);
        return g;
    }

    // The model has a plain rib: a brass front bead and a small rear notch on it make the iron sights.
    void AddSights(Transform gun)
    {
        var sights = new GameObject("Sights").transform;
        sights.SetParent(gun, false);
        var brass = Mat(new Color(0.85f, 0.68f, 0.3f), 0.75f, 1f);
        var black = Mat(new Color(0.05f, 0.05f, 0.055f), 0.25f, 0.6f);
        float r = SightTop * 0.5f;
        Box(sights, "Front bead", new Vector3(0, RibTop + SightTop - r, BeadZ), Vector3.one * (2 * r + 0.0003f), brass, PrimitiveType.Sphere);
        Box(sights, "Bead post", new Vector3(0, RibTop + 0.001f, BeadZ), new Vector3(0.002f, 0.002f, 0.003f), black);
        // rear: two blades 3.5 mm apart, tops on the sight line
        foreach (float x in new[] { -1f, 1f })
            Box(sights, "Rear blade", new Vector3(x * 0.0035f, RibTop + SightTop * 0.5f, RearSightZ), new Vector3(0.0035f, SightTop, 0.003f), black);
        Box(sights, "Rear base", new Vector3(0, RibTop + 0.0006f, RearSightZ), new Vector3(0.0105f, 0.0012f, 0.006f), black);
        foreach (var rd in sights.GetComponentsInChildren<Renderer>()) rd.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
    }

    void Start()
    {
        worldModel = model = Build(transform);
        model.SetActive(Selected);
    }

    void Update()
    {
        recoil = Mathf.MoveTowards(recoil, 0, Time.deltaTime * 4.5f);
        if (pump) UpdatePump();
        else if (Reloading && Time.time - reloadStart >= reloadTime)
        {
            reloadStart = -1;
            loaded = 2;
        }
        // the fired cases pop out when the gun is broken open
        if (!pump && Reloading && !ejected && Time.time - reloadStart > reloadTime * 0.3f) { ejected = true; Eject(spentAtReload); }
        // up to the eye while RMB is held (not while reloading: the gun comes down to be loaded)
        Aim = Mathf.MoveTowards(Aim, aiming && !Reloading && Owner != null ? 1f : 0f, Time.deltaTime / Mathf.Max(0.01f, aimTime));
    }
    bool ejected; int spentAtReload;

    /// <summary>0 .. 1 .. 0 over the reload (gun broken open and lowered at the middle); the pump: 0 .. 1 while loading the tube.</summary>
    float ReloadAmount => pump ? Mathf.SmoothStep(0, 1, loadPose) : Reloading ? Mathf.Sin(Mathf.Clamp01((Time.time - reloadStart) / reloadTime) * Mathf.PI) : 0;

    // ------------------------------------------------------------------ holding it

    /// <summary>Where the eyes' line of sight meets the world (pellets converge there), ignoring the astronaut. From the
    /// eyes in third person too: an orbiting camera must not swing the gun round.</summary>
    Vector3 AimPoint(AstronautController body, out bool hitSomething)
    {
        var L = body.Look;
        hitSomething = FirstHit(new Ray(L.position, L.forward), 300f, out var hit);
        return hitSomething ? hit.point : L.position + L.forward * 60f;
    }

    void ComputePose(AstronautController body)
    {
        var L = body.Look;
        float rel = ReloadAmount, rec = Mathf.SmoothStep(0, 1, recoil);
        // held low in front of the chest, the stock under the right forearm (close enough for the left hand to reach the forend)
        // (the pump is longer: held further back, the stock along the forearm; loading it, rolled so the port under it faces the left hand)
        float back = pump ? 0.05f : 0f;
        Vector3 hipPos = L.TransformPoint(new Vector3(0.11f + 0.03f * rel, -0.29f - 0.05f * rel + 0.015f * rec, 0.16f - back - 0.06f * rec - 0.03f * rel));
        Vector3 aim = AimPoint(body, out _);
        Vector3 fwd = aim - hipPos;
        if (fwd.sqrMagnitude < 0.25f) fwd = L.forward;
        Quaternion hipRot = Quaternion.LookRotation(fwd.normalized, L.up) * (pump ? Quaternion.Euler(-14f * rec - 4f * SlideBack + 12f * rel, 0, -40f * rel)
                                                                                  : Quaternion.Euler(-14f * rec + 40f * rel, 0, -10f * rel));
        float a = Mathf.SmoothStep(0, 1, Aim);
        if (a <= 0) { gunPos = hipPos; gunRot = hipRot; return; }
        // at the eye: the line of sight (rear notch -> bead) runs through the eye along the look, so the bead sits on
        // whatever the view's centre is (= the aim point the pellets converge on); recoil kicks the muzzle up and back
        Quaternion adsRot = L.rotation * Quaternion.Euler(-9f * rec, 0, 0);
        Vector3 adsPos = L.position + adsRot * new Vector3(0, -Sight, aimEyeToGrip - 0.05f * rec);
        gunPos = Vector3.Lerp(hipPos, adsPos, a);
        gunRot = Quaternion.Slerp(hipRot, adsRot, a);
    }

    public override void ArmTargets(AstronautController body, ref HandTarget right, ref HandTarget left)
    {
        ComputePose(body);
        Vector3 f = gunRot * Vector3.forward, u = gunRot * Vector3.up, r = gunRot * Vector3.right;
        var t = body.transform;
        // right hand round the wrist of the stock: knuckles forward and down the grip, thumb over the top
        right.active = right.ik = true;
        right.position = gunPos - f * 0.075f + r * 0.03f - u * 0.035f;
        right.fingers = (f * 0.75f - u * 0.45f - r * 0.35f).normalized;
        right.thumb = (u * 0.6f - r * 0.5f + f * 0.4f).normalized;
        right.grip = 0.92f;
        float a = Mathf.SmoothStep(0, 1, Aim);
        right.hasPole = true; right.pole = t.position + t.up * Mathf.Lerp(0.9f, 1.25f, a) + t.right * Mathf.Lerp(0.45f, 0.55f, a) - t.forward * 0.1f;
        // left hand under the forend, palm up, fingers round its right side; lets go to load
        Vector3 feLocal = forend == null ? Vector3.forward * 0.24f
                        : model != null ? model.transform.InverseTransformPoint(forend.position) : forend.localPosition;
        Vector3 fe = gunPos + gunRot * feLocal;
        float rel = ReloadAmount;
        left.active = left.ik = true;
        Vector3 under = fe - u * 0.045f - r * 0.035f - f * ((pump ? 0f : 0.03f) + 0.07f * a);   // aiming: a little further back (arm's reach)
        Vector3 loadAt = gunPos + f * 0.02f - r * 0.12f + u * 0.02f;
        if (pump)
        {
            // thumb a shell up into the loading port, then down to the belt for the next one
            float ph = loadStart >= 0 ? Mathf.Clamp01((Time.time - loadStart) / loadTime) : 1f;
            float push = Mathf.Sin(ph * Mathf.PI);
            loadAt = gunPos + gunRot * MossbergModel.LoadPort - u * (0.05f + 0.1f * (1 - push)) - r * 0.02f;
        }
        left.position = Vector3.Lerp(under, loadAt, rel);
        left.fingers = (f * 0.55f + r * 0.6f + u * 0.25f).normalized;
        left.thumb = (u * 0.5f - r * 0.3f + f * 0.7f).normalized;
        left.grip = 0.75f;
        left.hasPole = true; left.pole = t.position + t.up * Mathf.Lerp(0.8f, 1.05f, a) - t.right * 0.5f + t.forward * 0.1f;
    }

    public override void PoseWorld(AstronautController body)
    {
        if (model == null) return;
        model.transform.SetPositionAndRotation(gunPos, gunRot);
    }

    // ------------------------------------------------------------------ firing

    /// <summary>What one shell does: the gun's numbers, sent with a shot so the host (and every screen) runs the same pellets.</summary>
    public struct BlastSpec
    {
        public int pellets; public float spreadDeg, pelletDamage, fullDamageRange, range, pelletImpulse;
        public float DamageAt(float d) => pelletDamage * (d <= fullDamageRange ? 1f : Mathf.Clamp01(1 - (d - fullDamageRange) / (3 * fullDamageRange)));
        /// <summary>Fraction of full power at distance d (body parts' damage is per pellet at full power).</summary>
        public float PowerAt(float d) => pelletDamage > 0 ? DamageAt(d) / pelletDamage : 0;
    }

    public BlastSpec Spec => new BlastSpec { pellets = pelletsPerShell, spreadDeg = spreadDeg, pelletDamage = pelletDamage, fullDamageRange = fullDamageRange, range = range, pelletImpulse = pelletImpulse };

    /// <summary>The nearest thing a ray meets, not the shooter, not a person's controller capsule (people are hit by their
    /// body parts: ActorHealth) and not the lidar-only capsule of a network puppet.</summary>
    static bool FirstHit(Ray ray, float maxDist, Transform shooter, out RaycastHit best)
    {
        best = default;
        int n = Physics.RaycastNonAlloc(ray, hitBuf, maxDist, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
        float bd = float.PositiveInfinity; bool any = false;
        int puppetLayer = LayerMask.NameToLayer("NetPuppet");
        for (int i = 0; i < n; i++)
        {
            var h = hitBuf[i];
            if (h.collider == null || h.distance >= bd) continue;
            if (shooter != null && h.collider.transform.IsChildOf(shooter)) continue;
            if (h.collider is CharacterController || h.collider.gameObject.layer == puppetLayer) continue;
            best = h; bd = h.distance; any = true;
        }
        return any;
    }
    bool FirstHit(Ray ray, float maxDist, out RaycastHit best)
    {
        bool w = FirstHit(ray, maxDist, Owner != null ? Owner.transform : null, out best);
        // a person in the way of the eye's line counts too (the gun converges on them)
        var hp = NearestPerson(ray, w ? best.distance : maxDist, Owner != null ? Owner.transform : null, out _, out float pd);
        if (hp != null) { best.point = ray.GetPoint(pd); best.distance = pd; return true; }
        return w;
    }
    static readonly RaycastHit[] hitBuf = new RaycastHit[64];

    /// <summary>The first living person (body part) along the ray, not the shooter.</summary>
    static ActorHealth NearestPerson(Ray ray, float maxDist, Transform shooter, out int part, out float dist)
    {
        ActorHealth best = null; part = -1; dist = maxDist;
        foreach (var h in ActorHealth.All)
        {
            if (h == null || h.Dead || (shooter != null && (h.transform == shooter || h.transform.IsChildOf(shooter)))) continue;
            int p = h.Raycast(ray, dist, out float d);
            if (p >= 0 && d < dist) { best = h; part = p; dist = d; }
        }
        return best;
    }

    float DamageAt(float d) => Spec.DamageAt(d);

    /// <summary>Fire one barrel now.</summary>
    public void Fire() => FireAt(null);

    /// <summary>Fire one barrel at a point (tests), or where the eyes look (null).</summary>
    public void FireAt(Vector3? target)
    {
        if (Owner == null || model == null) return;
        RobotDamage.EnsureAll();
        ComputePose(Owner); PoseWorld(Owner);
        if (pump) Chambered = Chamber.Fired; else loaded--;
        ShotsFired++;
        Vector3 m = muzzle != null ? muzzle.position : gunPos + gunRot * Vector3.forward * 0.55f;
        Vector3 aim = target ?? AimPoint(Owner, out _);
        Vector3 dir0 = (aim - m).sqrMagnitude > 0.01f ? (aim - m).normalized : gunRot * Vector3.forward;
        // the barrels can't bend: never more than 8 deg off the bore
        Vector3 bore = gunRot * Vector3.forward;
        if (Vector3.Angle(bore, dir0) > 8f) dir0 = Vector3.RotateTowards(bore, dir0, 8f * Mathf.Deg2Rad, 0);
        recoil = 1f;
        DamageEffects.Muzzle(m, dir0);
        DamageEffects.Shot(m);
        int seed = Random.Range(int.MinValue, int.MaxValue);
        var net = SimFlake.Net.NetSession.Instance;
        if (SimFlake.Net.NetSession.IsClient)
        {
            // the host runs the pellets (damage to the rover and to people is its); here only what they hit, to see
            LastReport = Blast(m, dir0, seed, Spec, Owner.transform, Owner.displayName, false);
            net.SendFire(m, dir0, seed, Spec);
        }
        else
        {
            LastReport = Blast(m, dir0, seed, Spec, Owner.transform, Owner.displayName, true);
            if (SimFlake.Net.NetSession.IsHost) net.HostShot(Owner, m, dir0, seed, Spec);
        }
        Debug.Log($"[Shotgun] shot {ShotsFired} from {m:F2} towards {aim:F2} ({Vector3.Distance(m, aim):0.0} m): {LastReport}");
    }

    /// <summary>
    /// One shell's pellets from <paramref name="origin"/> along <paramref name="dir0"/>: the directions come from
    /// <paramref name="seed"/>, so every machine traces the same ones. Where <paramref name="authoritative"/> (single player,
    /// the multiplayer host) they do damage (rover parts, people) and push things; elsewhere only the effects (sparks, dust).
    /// Returns what was hit, for the log.
    /// </summary>
    public static string Blast(Vector3 origin, Vector3 dir0, int seed, BlastSpec spec, Transform shooter, string shooterName, bool authoritative)
    {
        var rng = new System.Random(seed);
        var tally = new Dictionary<string, int>();
        Quaternion q = Quaternion.LookRotation(dir0);
        for (int i = 0; i < spec.pellets; i++)
        {
            // uniform over the cone's disc
            float a = (float)rng.NextDouble() * Mathf.PI * 2, rr = Mathf.Sqrt((float)rng.NextDouble()) * Mathf.Tan(spec.spreadDeg * Mathf.Deg2Rad);
            Vector3 d = (q * new Vector3(Mathf.Cos(a) * rr, Mathf.Sin(a) * rr, 1f)).normalized;
            string what = Pellet(new Ray(origin, d), spec, shooter, shooterName, authoritative);
            tally[what] = tally.TryGetValue(what, out int c) ? c + 1 : 1;
        }
        var sb = new StringBuilder();
        foreach (var kv in tally) sb.Append(sb.Length > 0 ? ", " : "").Append(kv.Value).Append(" x ").Append(kv.Key);
        return sb.ToString();
    }

    // One pellet: the nearest of (world collider, part hit box, person). Returns what it hit, for the log.
    static string Pellet(Ray ray, BlastSpec spec, Transform shooter, string shooterName, bool auth)
    {
        bool hitWorld = FirstHit(ray, spec.range, shooter, out var hit);
        float maxD = hitWorld ? hit.distance + 0.03f : spec.range;
        Damageable boxPart = null; float boxD = float.PositiveInfinity;
        foreach (var d in Damageable.All)
        {
            if (d == null || d.box.size.sqrMagnitude <= 0) continue;
            float t = d.RayBox(ray, maxD);
            if (t < boxD) { boxD = t; boxPart = d; }
        }
        // a person before anything else?
        var person = NearestPerson(ray, Mathf.Min(maxD, boxD), shooter, out int part, out float pd);
        if (person != null)
        {
            Vector3 p = ray.GetPoint(pd);
            if (auth) person.Damage(part, spec.PowerAt(pd), p, ray.direction * spec.pelletImpulse, shooterName);
            DamageEffects.Dust(p, -ray.direction, new Color(0.85f, 0.85f, 0.82f));     // suit fabric
            return $"{person.Name} ({ActorHealth.Parts[part].name})" + (auth ? (person.Dead ? " (dead)" : $" ({person.Health:0} hp)") : "");
        }
        if (boxPart != null)
        {
            Vector3 p = ray.GetPoint(boxD);
            if (auth)
            {
                boxPart.Hit(spec.DamageAt(boxD), p, ray.direction, -ray.direction, boxPart.transform);
                Push(boxPart.GetComponentInParent<ArticulationBody>(), null, ray.direction, p, spec);
                return boxPart.label + (boxPart.Destroyed ? " (destroyed)" : $" ({boxPart.health:0} hp)");
            }
            DamageEffects.Sparks(p, Vector3.Reflect(ray.direction, -ray.direction), 10);
            return boxPart.label;
        }
        if (!hitWorld) return "nothing";
        if (auth) Push(hit.articulationBody, hit.rigidbody, ray.direction, hit.point, spec);
        var near = hit.collider.GetComponentInParent<Damageable>();
        if (near != null && auth)
        {
            // every part on that object (a wheel = its motor and its mount on the motor shaft)
            var hitBody = hit.collider.attachedArticulationBody;
            Damageable first = null;
            foreach (var part2 in near.GetComponents<Damageable>())
            {
                if (part2.onlyBody != null && hitBody != part2.onlyBody) continue;
                part2.Hit(spec.DamageAt(hit.distance), hit.point, ray.direction, hit.normal, hit.collider.transform, showEffects: first == null);
                if (first == null) first = part2;
            }
            if (first != null)
                return string.Join(" + ", near.GetComponents<Damageable>().Where(p => p.onlyBody == null || hitBody == p.onlyBody)
                                             .Select(p => p.label + (p.Destroyed ? " (destroyed)" : $" ({p.health:0} hp)")));
        }
        if (near != null || hit.collider.attachedArticulationBody != null || hit.collider.GetComponentInParent<RobotDamage>() != null
            || hit.collider.GetComponentInParent<SimFlake.Net.NetPuppetTag>() != null && hit.collider.GetComponentInParent<ActorHealth>() == null)
        {
            // structure (rocker, bogie, frame): sparks and a dent, nothing stops working
            DamageEffects.Sparks(hit.point, Vector3.Reflect(ray.direction, hit.normal), 10);
            DamageEffects.Mark(hit.point, hit.normal, hit.collider.transform);
            return "structure " + hit.collider.attachedArticulationBody?.name;
        }
        if (hit.collider.GetComponentInParent<ActorHealth>() != null)
        {
            DamageEffects.Dust(hit.point, hit.normal, new Color(0.85f, 0.85f, 0.82f));     // a body (ragdoll)
            return "a body";
        }
        DamageEffects.Dust(hit.point, hit.normal, new Color(0.62f, 0.52f, 0.4f));
        return hit.collider is TerrainCollider ? "ground" : hit.collider.name;
    }

    static void Push(ArticulationBody ab, Rigidbody rb, Vector3 dir, Vector3 p, BlastSpec spec)
    {
        // forces are applied over the next physics step: impulse / dt
        if (ab != null) ab.AddForceAtPosition(dir * spec.pelletImpulse / Time.fixedDeltaTime, p);
        else if (rb != null && !rb.isKinematic) rb.AddForceAtPosition(dir * spec.pelletImpulse, p, ForceMode.Impulse);
    }

    // Spent cases: physical, they bounce off the ground and lie there for a while.
    void Eject(int count)
    {
        LastEjected = count; ShellsEjected += count;
        if (model == null || count <= 0) return;
        for (int i = 0; i < count; i++)
        {
            var c = new GameObject("Spent shell");
            float side = count == 1 ? 0.5f : i - 0.5f;   // one fired barrel: the right one (fired first)
            // the pump throws it out of the port on the right, sideways and a little up and back
            c.transform.SetPositionAndRotation(gunPos + gunRot * (pump ? MossbergModel.Port : new Vector3(side * 0.024f, 0.06f, 0.055f)),
                                               pump ? gunRot * Quaternion.Euler(0, 90, 0) : gunRot);
            var hull = Box(c.transform, "hull", new Vector3(0, 0, 0.015f), new Vector3(0.0185f, 0.025f, 0.0185f), shellRed ??= Mat(new Color(0.65f, 0.08f, 0.06f), 0.35f), PrimitiveType.Cylinder);
            hull.transform.localRotation = Quaternion.Euler(90, 0, 0);
            var head = Box(c.transform, "head", new Vector3(0, 0, -0.008f), new Vector3(0.02f, 0.006f, 0.02f), shellBrass ??= Mat(new Color(0.78f, 0.6f, 0.25f), 0.7f, 1f), PrimitiveType.Cylinder);
            head.transform.localRotation = Quaternion.Euler(90, 0, 0);
            var col = c.AddComponent<CapsuleCollider>(); col.direction = 2; col.radius = 0.0095f; col.height = 0.065f; col.center = new Vector3(0, 0, 0.01f);
            var rb = c.AddComponent<Rigidbody>(); rb.mass = 0.008f;
            Vector3 v = (Owner != null ? Owner.Velocity : Vector3.zero) + gunRot * (pump
                ? new Vector3(2.2f + Random.Range(-0.3f, 0.3f), 1.3f + Random.Range(-0.2f, 0.2f), -0.5f + Random.Range(-0.2f, 0.2f))
                : new Vector3(side * 0.6f + Random.Range(-0.15f, 0.15f), 2.2f, -1.6f + Random.Range(-0.2f, 0.2f)));
            Vector3 w = Random.insideUnitSphere * 15f;
            if (SimFlake.Net.NetSession.IsClient)
            {
                // physics doesn't run on a network client: it falls by hand
                rb.isKinematic = true;
                var f = c.AddComponent<ShellFall>(); f.velocity = v; f.spin = w;
            }
            else { rb.velocity = v; rb.angularVelocity = w; }
            Destroy(c, 30f);
        }
    }
    static Material shellRed, shellBrass;
}
