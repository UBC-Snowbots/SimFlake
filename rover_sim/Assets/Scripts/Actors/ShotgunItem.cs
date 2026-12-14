using System.Collections.Generic;
using System.Linq;
using System.Text;
using UnityEngine;

/// <summary>
/// A double-barrelled 12-gauge (sawn-off coach gun) for testing how the rover copes with damage. LMB fires one barrel,
/// R breaks it open and reloads (the only way to reload: an empty gun just clicks; the barrels swing down on their hinge, the
/// ejectors throw the fired cases over the shoulder, the left hand brings shells from the belt; <see cref="DLowered"/> ...;
/// sounds: <see cref="GunSounds"/>), RMB (hold) raises it to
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
    /// <summary>s for one pump (back and forward), for fetching one shell and pushing it into the tube.</summary>
    [System.NonSerialized] public float pumpTime = 0.42f, loadTime = 0.7f;
    float pumpStart = -1f, loadStart = -1f, loadPose;
    bool pumpEjected, loadingAll, pumpFwdSound, tubeSound;
    int loadCycle;                    // shells pushed in since R (the first fetch starts from the forend, later ones from the port)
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
    public void StartPump()
    {
        if (Pumping) return;
        pumpStart = Time.time; pumpEjected = false; pumpFwdSound = false;
        if (model != null) GunSounds.RackBack(model.transform.position);
    }

    // One shell fetched and pushed in, as fractions of loadTime: the hand goes from the port (the forend, the first time) to the
    // belt by LoadAtPouch, holds a shell from LoadGrab, brings it under the loading port by LoadUnder, up into it by LoadUp,
    // then the thumb pushes it forward past the shell stop into the tube (click, Tube + 1) at 1.
    const float LoadAtPouch = 0.3f, LoadGrab = 0.34f, LoadLeave = 0.38f, LoadUnder = 0.68f, LoadUp = 0.8f;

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
            if (!pumpFwdSound && u >= 0.45f)
            {
                pumpFwdSound = true;
                if (model != null) GunSounds.RackForward(model.transform.position);
            }
            if (u >= 1f) FinishPump();
        }
        if (loadStart >= 0 && Time.time - loadStart >= loadTime)
        {
            // the shell is in: on to the next one (R keeps going until the tube is full; LMB stops)
            if (Owner != null) Tube = Mathf.Min(TubeCapacity, Tube + 1);
            loadCycle++; tubeSound = false;
            loadStart = loadingAll && (Owner == null || Tube < TubeCapacity) ? Time.time : -1f;
            if (loadStart < 0) loadingAll = false;
        }
        // the thumb starts pushing the shell in: the sound of it going past the shell stop
        if (loadStart >= 0 && !tubeSound && Time.time - loadStart >= LoadUp * loadTime)
        {
            tubeSound = true;
            if (model != null) GunSounds.TubeLoad(model.transform.position);
        }
        loadPose = Mathf.MoveTowards(loadPose, loadStart >= 0 ? 1f : 0f, Time.deltaTime / 0.3f);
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
    [Tooltip("s to break it open, swap the fired cases for new shells and close it (both barrels or one).")]
    public float reloadTime = 2.0f;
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
    public int Loaded => pump ? Tube + (Chambered == Chamber.Live ? 1 : 0) : (barrels[0] == Chamber.Live ? 1 : 0) + (barrels[1] == Chamber.Live ? 1 : 0);
    /// <summary>The double's chambers: 0 = right barrel (fires first), 1 = left.</summary>
    readonly Chamber[] barrels = { Chamber.Live, Chamber.Live };
    public Chamber Barrel(int i) => barrels[i];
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
    float reloadStart = -1f;
    // the double's hinge: the barrels (with the forend, the bead and the muzzle) turn about the pin under the breech
    Transform hinge;
    Vector3 hingePivot, chamberLocal;          // gun frame, closed: the pin, and the right chamber's mouth (the left one at -x)
    float hingeAngle;
    readonly GameObject[] chamberShells = new GameObject[2];   // the shells' heads you see in the open breech
    GameObject[] handShells = new GameObject[2];                // shells on their way from the belt to the chambers / the tube
    // recoil: a kick that rises in ~20 ms and dies away in ~0.1 s (time of the shot, size 0..1)
    float kickAt = -10f, kickAmp;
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
        Kick(0.12f);
        dryAt = Time.time;
    }
    float dryAt = -10f;

    void Kick(float amp) { if (Recoil < amp) { kickAt = Time.time; kickAmp = amp; } }
    /// <summary>0..1, the recoil now: (1 - e^(-t/8 ms)) e^(-t/90 ms), peak 1 at ~20 ms (a shove, then the arms bring it back).</summary>
    float Recoil
    {
        get
        {
            float t = Time.time - kickAt;
            return t < 0 || t > 0.6f ? 0 : kickAmp * (1 - Mathf.Exp(-t / 0.008f)) * Mathf.Exp(-t / 0.09f) / 0.735f;
        }
    }

    public override void Reload()
    {
        if (pump)
        {
            // one shell at a time through the loading port, until the tube is full (LMB stops)
            if (Tube < TubeCapacity && !Pumping) { loadingAll = true; if (loadStart < 0) { loadStart = Time.time; loadCycle = 0; tubeSound = false; } }
            return;
        }
        if (!Reloading && Loaded < 2) StartReload();
    }

    /// <summary>Multiplayer: how many cases this gun has popped out (low 16 bits) and whether it is being reloaded (bit 16).
    /// On other players' copy of it (no owner here) a rise pops the same number out of the copy where it is now, so everyone
    /// sees (and the host simulates) the empties; a reload plays the same moves and sounds (barrels open, shells into the tube).</summary>
    public override int NetState
    {
        get => (ShellsEjected & 0xFFFF) | (Reloading ? 1 << 16 : 0);
        set
        {
            if (Owner != null) return;                         // ours: we pop them ourselves
            bool rel = (value & (1 << 16)) != 0;
            if (rel && !netReloading && !Reloading)
            {
                if (pump) { loadingAll = true; loadStart = Time.time; loadCycle = 0; tubeSound = false; }
                else StartReload();
            }
            if (!rel && pump && loadStart >= 0) { loadStart = -1; loadingAll = false; }
            netReloading = rel;
            value &= 0xFFFF;
            if (netEjected < 0) { netEjected = value; return; }
            int d = (value - netEjected) & 0xFFFF;
            netEjected = value;
            if (d > 0 && d <= 2 && model != null)
            {
                gunPos = model.transform.position; gunRot = model.transform.rotation;
                Eject(d);
                if (pump) { pumpStart = Time.time - pumpTime * 0.45f; pumpEjected = true; pumpFwdSound = false; }    // the forend is back now
            }
        }
    }
    int netEjected = -1;
    bool netReloading;
    public override void Held(bool primary, bool secondary) { aiming = secondary; }
    public override float Zoom => Mathf.Lerp(1f, aimZoom, Mathf.SmoothStep(0, 1, Aim));
    public override bool HidesCrosshair => Aim > 0.5f;

    /// <summary>First person: while loading, the view tips down (up to <see cref="LoadDip"/>, less when already looking down)
    /// so the player sees the breech / the loading port. The aim (Look) doesn't move.</summary>
    public override float ViewDip
    {
        get
        {
            float rel = LoadBlend;
            if (Owner == null || rel <= 0) return 0;
            float down = -Mathf.Asin(Mathf.Clamp(Owner.Look.forward.y, -1, 1)) * Mathf.Rad2Deg;
            return rel * Mathf.Clamp(LoadDip - down, 0, LoadDip);
        }
    }
    const float LoadDip = 24f;

    // Breaking it open throws out only the fired cases (one after one shot, both after two); unfired shells stay in.
    void StartReload()
    {
        reloadStart = Time.time;
        spentAtReload = (barrels[0] == Chamber.Fired ? 1 : 0) + (barrels[1] == Chamber.Fired ? 1 : 0);
        loadMask = (barrels[0] != Chamber.Live ? 1 : 0) | (barrels[1] != Chamber.Live ? 2 : 0);   // the chambers that get new shells
        ejected = inserted = shut = openSound = insertSound = false;
    }

    protected override void OnSelectedChanged(bool s)
    {
        if (s) RobotDamage.EnsureAll();
        else
        {
            if (pump) { if (Pumping) { pumpEjected = true; FinishPump(); } loadStart = -1; loadingAll = false; loadPose = 0; }
            else if (Reloading) { reloadStart = -1; barrels[0] = barrels[1] = Chamber.Live; }
            hingeAngle = 0; handShellCount = 0;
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
            handShells[0] = MakeShell(mg.transform, "Shell in hand");
            handShells[0].SetActive(false);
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
        SetUpHinge(g.transform);
        for (int i = 0; i < 2; i++)
        {
            handShells[i] = MakeShell(g.transform, "Shell in hand");
            handShells[i].SetActive(false);
        }
        return g;
    }

    // The hinge pin and the chambers in the pack's OBJ coordinates (x towards the muzzle, y up; the gun's centre line at z -0.11):
    // the OBJ's origin is the pin's centre (seen on the action's side); the bores are 0.1 either side of the centre line,
    // 0.255 above the pin, and the breech face is at x -0.664.
    const float ObjChamberSide = 0.1005f, ObjChamberUp = 0.255f, ObjBreech = -0.664f;
    /// <summary>Degrees the barrels drop when broken open (a side-by-side opens ~40-45 deg: enough to load).</summary>
    const float OpenAngle = 42f;

    // Barrels, forend, bead and muzzle onto a "Hinge" at the pin, so they swing down to open. Needs the prefab from a
    // ShotgunSetup after tools/shotgun/prepare_shotgun.py named the OBJ's groups (Model/Barrels); an older prefab is one
    // mesh: then nothing moves (the reload still works).
    void SetUpHinge(Transform gun)
    {
        var m = gun.Find("Model");
        var barrelMesh = m != null ? m.Find("Barrels") : null;
        if (barrelMesh == null) { Debug.LogWarning("[Shotgun] the model has no Barrels part (rerun SimFlake > Actors > Set Up Shotgun): it won't break open"); return; }
        float s = m.localScale.x;
        hingePivot = new Vector3(0, m.localPosition.y, m.localPosition.z);
        chamberLocal = new Vector3(ObjChamberSide * s, m.localPosition.y + ObjChamberUp * s, m.localPosition.z + ObjBreech * s);
        hinge = new GameObject("Hinge").transform;
        hinge.SetParent(gun, false);
        hinge.localPosition = hingePivot;
        barrelMesh.SetParent(hinge, true);
        foreach (var n in new[] { "Muzzle", "Forend" }) { var c = gun.Find(n); if (c != null) c.SetParent(hinge, true); }
        var sights = gun.Find("Sights");
        if (sights != null) foreach (var n in new[] { "Front bead", "Bead post" }) { var c = sights.Find(n); if (c != null) c.SetParent(hinge, true); }
        // the shells in the chambers: their heads flush with the breech face (you see them when it is open)
        for (int i = 0; i < 2; i++)
        {
            chamberShells[i] = MakeShell(hinge, i == 0 ? "Right chamber" : "Left chamber");
            chamberShells[i].transform.localPosition = ChamberLocal(i) - hingePivot;
        }
    }

    /// <summary>Chamber i's mouth (bore centre on the breech face) in the gun frame with the barrels closed. 0 = right (+x).</summary>
    Vector3 ChamberLocal(int i) => new Vector3(i == 0 ? chamberLocal.x : -chamberLocal.x, chamberLocal.y, chamberLocal.z);

    /// <summary>12-gauge 2¾" shell: 18.5 mm hull, 20.5 mm brass head 12 mm high, ~65 mm long (a fired one's crimp opens a little).</summary>
    const float ShellLength = 0.065f;
    static Material shellRed, shellBrass;

    /// <summary>A shell: origin = the middle of its base (the rim), +z = towards the crimp.</summary>
    GameObject MakeShell(Transform parent, string name)
    {
        var c = new GameObject(name);
        if (parent != null) c.transform.SetParent(parent, false);
        shellRed ??= Mat(new Color(0.65f, 0.08f, 0.06f), 0.35f);
        shellBrass ??= Mat(new Color(0.78f, 0.6f, 0.25f), 0.7f, 1f);
        var hull = Box(c.transform, "hull", new Vector3(0, 0, (0.004f + ShellLength) / 2), new Vector3(0.0185f, (ShellLength - 0.004f) / 2, 0.0185f), shellRed, PrimitiveType.Cylinder);
        hull.transform.localRotation = Quaternion.Euler(90, 0, 0);
        var head = Box(c.transform, "head", new Vector3(0, 0, 0.006f), new Vector3(0.0205f, 0.006f, 0.0205f), shellBrass, PrimitiveType.Cylinder);
        head.transform.localRotation = Quaternion.Euler(90, 0, 0);
        return c;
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
        if (pump) UpdatePump();
        else UpdateDouble();
        // up to the eye while RMB is held (not while reloading: the gun comes down to be loaded)
        Aim = Mathf.MoveTowards(Aim, aiming && !Reloading && Owner != null ? 1f : 0f, Time.deltaTime / Mathf.Max(0.01f, aimTime));
    }
    bool ejected, inserted, shut, openSound, insertSound; int spentAtReload, loadMask;

    // ------------------------------------------------------------------ the double's reload, step by step

    // Times in s of a 2 s reload (scaled to reloadTime): the gun comes down in front of the belly by DLowered while the
    // thumb throws the top lever and the barrels fall open (DOpen0 .. DOpen1, onto their stop); the ejectors throw the fired
    // cases back over the shoulder at DEject; the left hand goes to the belt (DToPouch), takes a shell for each empty chamber
    // (DGrab), brings them up behind the breech (DAtBreech), pushes them in (DInserted), goes back to the forend (DOnForend)
    // and swings the barrels up shut (DShut0 .. DShut: the latch snaps); then the gun comes back up (DRaise0 .. 2).
    const float DLowered = 0.28f, DOpen0 = 0.14f, DOpen1 = 0.3f, DEject = 0.34f, DToPouch = 0.64f, DGrab = 0.68f, DLeavePouch = 0.74f,
                DAtBreech = 1.04f, DInserted = 1.2f, DOnForend = 1.42f, DShut0 = 1.42f, DShut = 1.52f, DRaise0 = 1.56f, DEnd = 2f;

    /// <summary>Where the double's reload is, in s of a 2 s reload (negative when not reloading).</summary>
    float DoubleT => Reloading ? (Time.time - reloadStart) / Mathf.Max(0.1f, reloadTime) * DEnd : -1f;

    void UpdateDouble()
    {
        float t = DoubleT;
        if (t >= 0)
        {
            Vector3 at = model != null ? model.transform.position : transform.position;
            if (!openSound && t >= DOpen0) { openSound = true; GunSounds.BreakOpen(at); }
            if (!ejected && t >= DEject)
            {
                ejected = true;
                if (Owner != null) Eject(spentAtReload);
                else for (int i = 0; i < 2; i++) if (barrels[i] == Chamber.Fired) barrels[i] = Chamber.Empty;
            }
            if (!insertSound && t >= DInserted - 0.06f) { insertSound = true; GunSounds.ShellIn(at); }     // its rim seats 60 ms in
            if (!inserted && t >= DInserted) { inserted = true; for (int i = 0; i < 2; i++) if (barrels[i] == Chamber.Empty) barrels[i] = Chamber.Live; }
            if (!shut && t >= DShut) { shut = true; GunSounds.BreakClose(at); }
            if (t >= DEnd) { reloadStart = -1; barrels[0] = barrels[1] = Chamber.Live; }
        }
        hingeAngle = HingeAt(DoubleT);
        if (hinge != null) hinge.localRotation = Quaternion.Euler(hingeAngle, 0, 0);
        for (int i = 0; i < 2; i++)
            if (chamberShells[i] != null && chamberShells[i].activeSelf != (barrels[i] != Chamber.Empty)) chamberShells[i].SetActive(barrels[i] != Chamber.Empty);
    }

    /// <summary>Barrels' angle below closed: they fall open fast and bounce a little off the stop, and are swung up shut.</summary>
    static float HingeAt(float t)
    {
        if (t < DOpen0) return 0;
        float x = Mathf.Clamp01((t - DOpen0) / (DOpen1 - DOpen0)) - 1;
        float a = OpenAngle * (1 + 2.2f * x * x * x + 1.2f * x * x);      // ease out with ~5 % overshoot (the stop)
        if (t > DShut0) { float c = Mathf.Clamp01((t - DShut0) / (DShut - DShut0)); a *= 1 - c * c; }
        return a;
    }

    static float Seg(float t, float a, float b) => Mathf.Clamp01((t - a) / (b - a));
    static float Ease(float x) => Mathf.SmoothStep(0, 1, x);

    /// <summary>0 at the hip .. 1 in the loading pose (the double's reload; the pump while loading the tube).</summary>
    float LoadBlend
    {
        get
        {
            if (pump) return Ease(loadPose);
            float t = DoubleT;
            return t < 0 ? 0 : Ease(Seg(t, 0, DLowered)) * (1 - Ease(Seg(t, DRaise0, DEnd)));
        }
    }

    // ------------------------------------------------------------------ holding it

    /// <summary>Where the eyes' line of sight meets the world (pellets converge there), ignoring the astronaut. From the
    /// eyes in third person too: an orbiting camera must not swing the gun round.</summary>
    Vector3 AimPoint(AstronautController body, out bool hitSomething)
    {
        var L = body.Look;
        hitSomething = FirstHit(new Ray(L.position, L.forward), 300f, out var hit);
        return hitSomething ? hit.point : L.position + L.forward * 60f;
    }

    // Loading poses, from the eye in the body's frame (they turn with the body, not with the look): the double comes down in
    // front of the belly, muzzle down and to the left, canted so the open breech faces the eyes; the pump is held under the
    // right arm, rolled right side down so the loading port under it faces the left hand.
    static readonly Vector3 DoubleLoadPos = new Vector3(0.06f, -0.38f, 0.28f), PumpLoadPos = new Vector3(0.1f, -0.38f, 0.16f);
    static readonly Quaternion DoubleLoadRot = Quaternion.Euler(14, -20, 12), PumpLoadRot = Quaternion.Euler(10, -14, -55);
    /// <summary>Where the left hand takes shells from: a pouch on the belt, front left (from the eye, body frame).</summary>
    static readonly Vector3 Pouch = new Vector3(-0.14f, -0.62f, 0.12f);
    static readonly Quaternion PouchShell = Quaternion.Euler(75, -20, 0);    // a shell drawn up out of it: pointing down-forward

    // the run carry (port arms), from the eye in the body's frame: the gun's origin (at the grip), its bore and its top
    // (facing out, away from the chest)
    static readonly Vector3 PortPos = new Vector3(0.06f, -0.42f, 0.06f), PortDir = new Vector3(-0.8f, 0.4f, 0.45f), PortUp = new Vector3(0.25f, 0.45f, 0.85f),
                            PortPosFp = new Vector3(0.08f, -0.40f, 0.08f), PortDirFp = new Vector3(-0.45f, 0.28f, 0.85f);
    float raisedAt = -10f;
    /// <summary>0 .. 1 into the run carry: the body's pace, but not for 1 s after a shot (then back over 0.4 s).</summary>
    float RunDip(AstronautController body) => body.RunCarry * Mathf.SmoothStep(0, 1, (Time.time - raisedAt - 1f) / 0.4f);

    // heft (estimates): the Mossberg 1.0 m, centre of mass ~0.2 m ahead of the grip (the receiver's front), the left hand
    // ~0.3 m ahead of the right; the sawn-off double ~0.7 m, ~0.12 m ahead, the hands ~0.27 m apart
    public override Heft HeldHeft => pump ? new Heft { mass = MossbergModel.Mass, comAhead = 0.2f, length = 1.0f, handSpan = 0.3f }
                                          : new Heft { mass = 2.7f, comAhead = 0.12f, length = 0.7f, handSpan = 0.27f };
    public override bool HandsStayRunning => true;

    void ComputePose(AstronautController body)
    {
        var L = body.Look;
        float rel = LoadBlend, rec = Recoil, sb = pump ? SlideBack : 0;
        // held low in front of the chest, the stock under the right forearm (close enough for the left hand to reach the forend)
        // (the pump is longer: held further back, the stock along the forearm; racking it pulls it into the body, muzzle down a touch)
        float back = pump ? 0.05f : 0f;
        Vector3 hipPos = L.TransformPoint(new Vector3(0.11f, -0.29f + 0.015f * rec, 0.16f - back - 0.06f * rec - 0.015f * sb));
        Vector3 aim = AimPoint(body, out _);
        Vector3 fwd = aim - hipPos;
        if (fwd.sqrMagnitude < 0.25f) fwd = L.forward;
        Quaternion hipRot = Quaternion.LookRotation(fwd.normalized, L.up) * Quaternion.Euler(-14f * rec + 3f * sb, 0, -4f * sb);
        // running: into the run carry; a shot brings it straight up to the hip (FireAt) and it stays there a while
        float rc = RunDip(body) * (1 - rel);
        float port = Mathf.SmoothStep(0, 1, rc);
        if (rc > 0)
        {
            // running: port arms, against the torso (it doesn't tip with the look, it leans with a sprint): right hand on the
            // grip in front of the right hip, the gun diagonal across the chest, muzzle up to the left, the left hand on the
            // forend in front of the left shoulder. Held out at the hip the forend is ~0.6 m from the left shoulder; these
            // arms reach 0.42 m
            // (seen from inside the head: turned more ahead, so the barrel crosses the lower left of the view)
            bool fpv = body.InFirstPerson;
            body.TorsoPose(fpv ? PortPosFp : PortPos, Quaternion.LookRotation(fpv ? PortDirFp : PortDir, PortUp), out var portPos, out var portRot);
            body.Carried(ref portPos, ref portRot, false);
            body.Carried(ref hipPos, ref hipRot);
            hipPos = Vector3.Lerp(hipPos, portPos, port);
            hipRot = Quaternion.Slerp(hipRot, portRot, port);
        }
        else body.Carried(ref hipPos, ref hipRot);   // moves with the chest, swings with its weight
        if (rel > 0)
        {
            Quaternion B = body.transform.rotation;
            Vector3 lp = L.position + B * (pump ? PumpLoadPos : DoubleLoadPos);
            Quaternion lr = B * (pump ? PumpLoadRot : DoubleLoadRot);
            body.Carried(ref lp, ref lr);
            hipPos = Vector3.Lerp(hipPos, lp, rel);
            hipRot = Quaternion.Slerp(hipRot, lr, rel);
        }
        float a = Mathf.SmoothStep(0, 1, Aim);
        if (a <= 0) { gunPos = hipPos; gunRot = hipRot; }
        else
        {
            // at the eye: the line of sight (rear notch -> bead) runs through the eye along the look, so the bead sits on
            // whatever the view's centre is (= the aim point the pellets converge on); recoil kicks the muzzle up and back
            Quaternion adsRot = L.rotation * Quaternion.Euler(-9f * rec + 2f * sb, 0, 0);
            Vector3 adsPos = L.position + adsRot * new Vector3(0, -Sight, aimEyeToGrip - 0.05f * rec - 0.01f * sb);
            gunPos = Vector3.Lerp(hipPos, adsPos, a);
            gunRot = Quaternion.Slerp(hipRot, adsRot, a);
        }
        // in the run carry the left hand must reach the forend however the sprint swings the shoulders: the gun moves
        // towards the left shoulder until it does (the right arm has slack there). Not at the hip: that hold is out of these
        // arms' reach (the left hand falls short of the forend) and stays as it was
        float w = port * (1 - a);
        if (w > 0)
        {
            float reach = body.ArmReach(false, out var shL) * 0.97f;
            for (int it = 0; it < 3; it++)
            {
                Vector3 d = shL - ForendWrist(a);
                float excess = d.magnitude - reach;
                if (excess <= 1e-4f) break;
                gunPos += d.normalized * (excess * w);
            }
        }
    }

    /// <summary>Where the right wrist should be, round the wrist of the stock (also tests).</summary>
    public Vector3 RightWristTarget => gunPos - gunRot * new Vector3(-0.03f, 0.035f, 0.075f);

    /// <summary>Where the left wrist should be, held at the forend (tests: how far short of it the arm falls).</summary>
    public Vector3 LeftWristTarget => ForendWrist(Mathf.SmoothStep(0, 1, Aim));

    /// <summary>Left wrist under the forend (it moves with the barrels / the slide), palm up; a little further back aiming.</summary>
    Vector3 ForendWrist(float a)
    {
        Vector3 f = gunRot * Vector3.forward, u = gunRot * Vector3.up, r = gunRot * Vector3.right;
        Vector3 fe = GunToWorld(LocalNow(forend, Vector3.forward * 0.24f));
        return fe - u * 0.045f - r * 0.035f - f * ((pump ? 0f : 0.03f) + 0.07f * a);
    }

    // shells in the left hand this frame (world), for PoseWorld
    int handShellCount;
    Vector3 handShellPos; Quaternion handShellRot = Quaternion.identity;
    readonly float[] handShellX = new float[2];

    Vector3 GunToWorld(Vector3 local) => gunPos + gunRot * local;
    /// <summary>Gun frame of a point on a moving part (the barrels on their hinge, the forend on the slide), as it is now.</summary>
    Vector3 LocalNow(Transform part, Vector3 fallback) => part == null ? fallback : model != null ? model.transform.InverseTransformPoint(part.position) : part.localPosition;

    static Vector3 Arc(Vector3 a, Vector3 b, float x, Vector3 bulge) => Vector3.Lerp(a, b, Ease(x)) + bulge * Mathf.Sin(Mathf.PI * x);

    public override void ArmTargets(AstronautController body, ref HandTarget right, ref HandTarget left)
    {
        ComputePose(body);
        Vector3 f = gunRot * Vector3.forward, u = gunRot * Vector3.up, r = gunRot * Vector3.right;
        var t = body.transform;
        // right hand round the wrist of the stock: knuckles forward and down the grip, thumb over the top
        right.active = right.ik = true;
        right.position = RightWristTarget;
        right.fingers = (f * 0.75f - u * 0.45f - r * 0.35f).normalized;
        right.thumb = (u * 0.6f - r * 0.5f + f * 0.4f).normalized;
        right.grip = 0.92f;
        float a = Mathf.SmoothStep(0, 1, Aim);
        right.hasPole = true; right.pole = t.position + t.up * Mathf.Lerp(0.9f, 1.25f, a) + t.right * Mathf.Lerp(0.45f, 0.55f, a) - t.forward * 0.1f;
        // left hand under the forend (it moves with the barrels / the slide), palm up, fingers round its right side
        left.active = left.ik = true;
        left.position = ForendWrist(a);
        left.fingers = (f * 0.55f + r * 0.6f + u * 0.25f).normalized;
        left.thumb = (u * 0.5f - r * 0.3f + f * 0.7f).normalized;
        left.grip = 0.75f;
        float rel = LoadBlend;     // loading: the elbow lower and further out (the hand works low, by the belt and the breech)
        left.hasPole = true; left.pole = t.position + t.up * Mathf.Lerp(Mathf.Lerp(0.8f, 1.05f, a), 0.6f, rel) - t.right * Mathf.Lerp(0.5f, 0.65f, rel) + t.forward * Mathf.Lerp(0.1f, -0.05f, rel);
        handShellCount = 0;
        if (pump) PumpLoadHand(body, ref left);
        else DoubleLoadHand(body, ref left);
    }

    // The left hand holding shells from their left side, palm on them, fingers pointing round towards the eyes and the thumb
    // along them to the rims (it pushes them in): the hand never comes between the eyes and the shells.
    void HoldShells(AstronautController body, ref HandTarget left, Vector3 shellPos, Quaternion shellRot, float gripBack, float halfWidth = 0.01f)
    {
        Vector3 sf = shellRot * Vector3.forward, sr = shellRot * Vector3.right;
        Vector3 e = Vector3.ProjectOnPlane(body.Look.position - shellPos, sf);
        if (Vector3.Dot(Vector3.Cross(sf, e), sr) < 0) e = -e;        // palm (thumb x fingers) towards the shells (+right)
        Vector3 fingers = e.sqrMagnitude > 1e-6f ? e.normalized : shellRot * Vector3.up, thumb = sf;
        left.position = body.WristForGrip(false, shellPos + sf * gripBack - sr * (halfWidth + 0.012f), fingers, thumb);
        left.fingers = fingers; left.thumb = thumb; left.grip = 0.55f;
    }

    /// <summary>m from a carried shell's base to where the hand holds it (near the front: the brass heads show behind the hand).</summary>
    const float CarryGrip = 0.045f;

    void DoubleLoadHand(AstronautController body, ref HandTarget left)
    {
        float t = DoubleT;
        if (t < DEject || t > DOnForend) return;
        Quaternion B = body.transform.rotation;
        Vector3 L = body.Look.position;
        // the chambers being filled, their middle, and the barrels' frame now
        int n = 0; float x0 = 0, x1 = 0;
        for (int i = 0; i < 2; i++)
            if ((loadMask & (1 << i)) != 0) { if (n == 0) x0 = ChamberLocal(i).x; else x1 = ChamberLocal(i).x; n++; }
        if (n == 0) return;
        float mid = n == 2 ? (x0 + x1) / 2 : x0;
        Quaternion bRot = gunRot * Quaternion.Euler(hingeAngle, 0, 0);
        Vector3 bore = bRot * Vector3.forward, bUp = bRot * Vector3.up;
        Vector3 mouth = GunToWorld(hingePivot + Quaternion.Euler(hingeAngle, 0, 0) * (new Vector3(mid, chamberLocal.y, chamberLocal.z) - hingePivot));
        Vector3 pre = mouth - bore * (ShellLength + 0.025f) + bUp * 0.01f;
        Vector3 pouch = L + B * Pouch;
        Quaternion pouchRot = B * PouchShell;
        Vector3 forendWrist = left.position, pouchWrist;
        { var h = new HandTarget(); HoldShells(body, ref h, pouch, pouchRot, CarryGrip); pouchWrist = h.position; }
        Vector3 outward = -(B * Vector3.right) * 0.06f + B * Vector3.forward * 0.04f;
        if (t < DToPouch) { left.position = Arc(forendWrist, pouchWrist, Seg(t, DEject, DToPouch), outward); left.grip = 0.4f; return; }
        Vector3 sp; Quaternion sr; float back;
        if (t < DLeavePouch) { sp = pouch; sr = pouchRot; back = CarryGrip; }
        else if (t < DAtBreech) { float x = Seg(t, DLeavePouch, DAtBreech); sp = Arc(pouch, pre, x, outward); sr = Quaternion.Slerp(pouchRot, bRot, Ease(x)); back = CarryGrip; }
        else if (t < DInserted) { float x = Ease(Seg(t, DAtBreech, DInserted)); sp = Vector3.Lerp(pre, mouth, x); sr = bRot; back = Mathf.Lerp(CarryGrip, -0.006f, x); }
        else
        {
            // shells in: the hand goes back to the forend
            var h = new HandTarget(); HoldShells(body, ref h, mouth, bRot, -0.006f);
            left.position = Arc(h.position, forendWrist, Seg(t, DInserted, DOnForend), outward * 0.5f);
            return;
        }
        HoldShells(body, ref left, sp, sr, back, n == 2 ? (x1 - x0) / 2 + 0.01f : 0.01f);
        if (t >= DGrab && t < DInserted)
        {
            handShellCount = n; handShellPos = sp; handShellRot = sr;
            handShellX[0] = x0 - mid; handShellX[1] = x1 - mid;
        }
    }

    void PumpLoadHand(AstronautController body, ref HandTarget left)
    {
        if (loadStart < 0 || Owner == null) return;
        float u = Mathf.Clamp01((Time.time - loadStart) / loadTime);
        Quaternion B = body.transform.rotation;
        Vector3 pouch = body.Look.position + B * Pouch;
        Quaternion pouchRot = B * PouchShell;
        // under the loading port, up into it, then forward into the tube (shell base positions, gun frame)
        float y0 = MossbergModel.LoadPort.y + 0.0175f;
        Vector3 below = GunToWorld(new Vector3(0, y0 - 0.035f, 0.165f)), inPort = GunToWorld(new Vector3(0, y0 + 0.005f, 0.165f)),
                inTube = GunToWorld(new Vector3(0, y0 + 0.005f, 0.255f));
        Vector3 outward = -(B * Vector3.right) * 0.05f - B * Vector3.up * 0.03f;
        Vector3 pouchWrist, startWrist;
        { var h = new HandTarget(); HoldShells(body, ref h, pouch, pouchRot, 0.02f); pouchWrist = h.position; }
        if (loadCycle == 0) startWrist = left.position;
        else { var h = new HandTarget(); PushShell(body, ref h, inTube); startWrist = h.position; }
        if (u < LoadAtPouch) { left.position = Arc(startWrist, pouchWrist, Seg(u, 0, LoadAtPouch), outward); left.grip = 0.4f; return; }
        Vector3 sp; Quaternion sr = gunRot;
        if (u < LoadLeave) { sp = pouch; sr = pouchRot; HoldShells(body, ref left, sp, sr, 0.02f); }
        else if (u < LoadUnder)
        {
            float x = Seg(u, LoadLeave, LoadUnder);
            sp = Arc(pouch, below, x, outward); sr = Quaternion.Slerp(pouchRot, gunRot, Ease(x));
            HoldShells(body, ref left, sp, sr, Mathf.Lerp(0.02f, 0f, x));
        }
        else if (u < LoadUp) { sp = Vector3.Lerp(below, inPort, Ease(Seg(u, LoadUnder, LoadUp))); PushShell(body, ref left, sp); }
        else { sp = Vector3.Lerp(inPort, inTube, Ease(Seg(u, LoadUp, 1f))); PushShell(body, ref left, sp); }
        if (u >= LoadGrab && u < 0.97f) { handShellCount = 1; handShellPos = sp; handShellRot = sr; handShellX[0] = 0; }
    }

    // The left thumb on the base of a shell, pushing it up and forward into the Mossberg's tube; fingers under the receiver.
    void PushShell(AstronautController body, ref HandTarget left, Vector3 shellBase)
    {
        Vector3 f = gunRot * Vector3.forward, u = gunRot * Vector3.up, r = gunRot * Vector3.right;
        Vector3 fingers = (f * 0.6f + r * 0.6f + u * 0.3f).normalized, thumb = (f * 0.9f + u * 0.3f).normalized;
        left.position = body.WristForGrip(false, shellBase - f * 0.01f - u * 0.012f, fingers, thumb);
        left.fingers = fingers; left.thumb = thumb; left.grip = 0.5f;
    }

    public override void PoseWorld(AstronautController body)
    {
        if (model == null) return;
        model.transform.SetPositionAndRotation(gunPos, gunRot);
        for (int i = 0; i < handShells.Length; i++)
        {
            var s = handShells[i];
            if (s == null) continue;
            bool show = i < handShellCount;
            if (s.activeSelf != show) s.SetActive(show);
            if (show) s.transform.SetPositionAndRotation(handShellPos + handShellRot * new Vector3(handShellX[i], 0, 0), handShellRot);
        }
    }

    // ------------------------------------------------------------------ firing

    /// <summary>What one shell does: the gun's numbers, sent with a shot so the host (and every screen) runs the same pellets.</summary>
    public struct BlastSpec
    {
        public int pellets; public float spreadDeg, pelletDamage, fullDamageRange, range, pelletImpulse;
        public float DamageAt(float d) => pelletDamage * (d <= fullDamageRange ? 1f : Mathf.Clamp01(1 - (d - fullDamageRange) / (3 * fullDamageRange)));
        /// <summary>Power at distance d in 00-buckshot pellets at full power (body parts' damage is given per such pellet): a
        /// shotgun pellet's fraction of full power; a .45 bullet more than one (<see cref="PistolItem"/>).</summary>
        public float PowerAt(float d) => DamageAt(d) / ReferencePelletDamage;
    }

    /// <summary>One 00-buckshot pellet's damage at full power: the unit of <see cref="BlastSpec.PowerAt"/> (body parts).</summary>
    public const float ReferencePelletDamage = 25f;

    /// <summary>Muzzle flash and report of a shot (the guns, and other players' shots): a single projectile is the .45.</summary>
    public static void Report(Vector3 origin, Vector3 dir, BlastSpec spec)
    {
        if (spec.pellets == 1) { DamageEffects.Muzzle(origin, dir, 0.55f); GunSounds.PistolShot(origin); }
        else { DamageEffects.Muzzle(origin, dir); DamageEffects.Shot(origin); }
    }

    /// <summary>Where <paramref name="body"/>'s eyes look (the first thing, or a person, along the look; 60 m out if nothing).</summary>
    public static Vector3 AimPointOf(AstronautController body)
    {
        var L = body.Look;
        var ray = new Ray(L.position, L.forward);
        bool w = FirstHit(ray, 300f, body.transform, out var hit);
        if (NearestPerson(ray, w ? hit.distance : 300f, body.transform, out _, out float pd) != null) return ray.GetPoint(pd);
        return w ? hit.point : L.position + L.forward * 60f;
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
        raisedAt = Time.time;   // up out of the run carry for the shot (the bore points where the pellets go)
        ComputePose(Owner); PoseWorld(Owner);
        if (pump) Chambered = Chamber.Fired;
        else barrels[barrels[0] == Chamber.Live ? 0 : 1] = Chamber.Fired;      // the right barrel first
        ShotsFired++;
        Vector3 m = muzzle != null ? muzzle.position : gunPos + gunRot * Vector3.forward * 0.55f;
        Vector3 aim = target ?? AimPoint(Owner, out _);
        Vector3 dir0 = (aim - m).sqrMagnitude > 0.01f ? (aim - m).normalized : gunRot * Vector3.forward;
        // the barrels can't bend: never more than 8 deg off the bore
        Vector3 bore = gunRot * Vector3.forward;
        if (Vector3.Angle(bore, dir0) > 8f) dir0 = Vector3.RotateTowards(bore, dir0, 8f * Mathf.Deg2Rad, 0);
        Kick(1f);
        Report(m, dir0, Spec);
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

    // Spent cases: physical, they bounce off the ground (tick) and lie there for a while.
    void Eject(int count)
    {
        LastEjected = count; ShellsEjected += count;
        if (model == null || count <= 0) return;
        Vector3 carry = Owner != null ? Owner.Velocity : Vector3.zero;
        if (pump)
        {
            // out of the port on the right, sideways and a little up and back
            SpawnCase(GunToWorld(MossbergModel.Port - Vector3.forward * (ShellLength / 2)), gunRot,
                      carry + gunRot * new Vector3(2.2f + Random.Range(-0.3f, 0.3f), 1.3f + Random.Range(-0.2f, 0.2f), -0.5f + Random.Range(-0.2f, 0.2f)));
            return;
        }
        // the double's ejectors throw the fired cases straight back out of the chambers (over the shoulder: the gun is open,
        // muzzle down); fired ones first, then (another player's copy, which doesn't know) whatever is in there
        Vector3 at = gunPos;
        for (int pass = 0; pass < 2 && count > 0; pass++)
            for (int i = 0; i < 2 && count > 0; i++)
            {
                if (barrels[i] == Chamber.Empty || (pass == 0 && barrels[i] != Chamber.Fired)) continue;
                var cs = chamberShells[i];
                Vector3 p = cs != null ? cs.transform.position : GunToWorld(ChamberLocal(i));
                Quaternion q = cs != null ? cs.transform.rotation : gunRot;
                Vector3 v = -(q * Vector3.forward) * Random.Range(2.4f, 3.0f) + Vector3.up * Random.Range(0.8f, 1.3f) + q * Vector3.right * ((i == 0 ? 0.25f : -0.25f) + Random.Range(-0.1f, 0.1f));
                SpawnCase(p, q, carry + v);
                barrels[i] = Chamber.Empty; count--; at = p;
            }
        GunSounds.EjectPop(at);
    }

    void SpawnCase(Vector3 pos, Quaternion rot, Vector3 v)
    {
        var c = MakeShell(null, "Spent shell");
        c.transform.SetPositionAndRotation(pos, rot);
        var col = c.AddComponent<CapsuleCollider>(); col.direction = 2; col.radius = 0.0095f; col.height = ShellLength; col.center = new Vector3(0, 0, ShellLength / 2);
        var rb = c.AddComponent<Rigidbody>(); rb.mass = 0.008f;
        c.AddComponent<SpentCase>();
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
