using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// A Colt M1911A1 (.45 ACP, 7 + 1), worked part by part like the guns in Receiver: nothing reloads by itself, every control is
/// its own key, and the gun's state is only what its parts say (no round counter: press-check it).
///   LMB  the trigger. Fires only with the safety off, the slide in battery (disconnector) and the hammer cocked; then the
///        hammer falls on whatever is chambered (a live round fires, nothing clicks). One shot per press.
///   RMB  (hold) aim down the sights (thin blade in a square notch).
///   R    (hold) the left hand racks the slide: it comes back while R is held, flies forward under the recoil spring when let go.
///        Pulling it back extracts and ejects whatever is chambered and cocks the hammer; going forward it strips the top round
///        from the magazine into the chamber. Slide locked open: a pull and let go (slingshot).
///   F    slide stop: locked open, pushes it down (the slide drops, chambering a round if there is one); with R held, pushes it
///        up so the slide stays open when let go.
///   Q    magazine catch: the magazine drops free (it falls to the ground with what is left in it).
///   Z    a fresh magazine (7) from the belt, into the well, palm-seated. The slide stays locked open until F or R.
///   G    thumb safety (only goes on with the hammer cocked and the slide forward; locks the slide and the sear).
///   H    hammer: thumb it back to cock, or (cocked) hold it, press the trigger and ease it down.
///   I    (hold) press check: the gun turned to the eye, the slide pinched back 10 mm: the round in the chamber shows (or not).
///
/// Mechanics (gun frame of <see cref="M1911Model"/>; numbers published unless marked estimate):
///   - .45 ACP ball: 230 gr (14.9 g) at 253 m/s (830 ft/s) from a 5" barrel; powder gas ~0.5 N·s more (estimate): ~4.3 N·s.
///   - The slide (0.37 kg with the barrel's share, estimate) is a mass on the recoil spring (16 lb: ~40 N in battery, ~71 N
///     at full stroke, estimate) integrated in 0.2 ms steps: on a shot it gets <see cref="SlideKick"/> (the bullet's momentum
///     through slide + barrel), cocks the hammer (~30 N of mainspring over 4-14 mm), ejects the case when the breech face
///     is 30 mm back (the ejector), hits the frame at 42 mm (keeps 30 % of its speed, estimate), strips a round going
///     forward (~15 N of friction, estimate) and locks up in battery. Result: back in ~6 ms, home in ~21 ms (one frame).
///     An empty magazine's follower pushes the slide stop up: the slide stays open after the last round. No magazine: it closes.
///   - Recoil in the hands: two damped springs (estimates for a two-handed hold): muzzle rise from the bullet's momentum
///     acting 70 mm above the wrists on gun + hands (I ~0.032 kg·m²): 9.4 rad/s, at 22 rad/s and damping 0.55 -> ~13 deg
///     peak, back in ~0.25 s; and 1.2 m/s back into the arms (gun + hands + forearms ~3.6 kg) -> ~22 mm.
///   - How it is handled (<c>GunHold.cs</c>): drawn from the hip, up along the ribs and pressed out; every pose is entered by a
///     minimum-jerk ramp and a spring, the hands run through paths and carry their speed over from one job to the next, and what
///     hits the gun (the slide at its stops, the magazine seating) is a push on its springs.
///   - The bullet goes where the bore points (sway and lag included), not where the crosshair is. Sights zeroed at 25 m.
///   - Damage: a .45 bullet is <see cref="bulletDamage"/> hp to rover parts (00 buck pellet 25: energy 480 J vs 280 J,
///     crush cavity ~(11.5 / 8.4)^2), full to 75 m, nothing at 300 m (estimate); people: the same ratio to a pellet's.
/// Multiplayer: <see cref="NetState"/> carries the parts (slide, hammer, safety, stop, magazine) and the cases thrown, so
/// other players see the slide cycle, the magazine drop and the brass fly.
/// </summary>
public class PistolItem : ActorItem, IHeldGun
{
    public const string Label = "M1911A1";

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void RegisterKind() => ItemPickup.RegisterKind(Label, Give, () => M1911Model.Build(null), M1911Model.Mass + MagCapacity * M1911Model.RoundMass);

    /// <summary>Add an M1911A1 to an actor's Items: "condition one" (a round chambered, hammer cocked, safety on, full magazine).</summary>
    public static PistolItem Give(Transform items)
    {
        var gun = new GameObject("M1911A1").AddComponent<PistolItem>();
        gun.transform.SetParent(items, false);
        gun.itemName = Label;
        gun.secret = true;
        return gun;
    }

    public const int MagCapacity = M1911Model.MagCapacity;
    public enum Round { None, Live, Fired }
    public enum Act { None, Rack, MagDrop, MagInsert, Cock, Decock, Safety, SlideStop, Check }

    // ------------------------------------------------------------------ state of the parts

    public bool MagIn { get; private set; } = true;
    public int MagRounds { get; private set; } = MagCapacity;
    public Round Chamber { get; private set; } = Round.Live;
    public bool HammerCocked { get; private set; } = true;
    public bool Safe { get; private set; } = true;
    public bool SlideStopUp { get; private set; }
    /// <summary>m the slide is back from battery.</summary>
    public float Slide => slideS;
    public bool InBattery => slideS < 0.0005f;
    public bool SlideLocked => SlideStopUp && !handOnSlide && Mathf.Abs(slideS - M1911Model.LockBack) < 0.001f;
    public Act Action => act;
    public int ShotsFired { get; private set; }
    public int DryFires { get; private set; }
    /// <summary>Cases and rounds thrown out of the port, and magazines dropped (tests, the network).</summary>
    public int Ejected { get; private set; }
    public int LiveEjected { get; private set; }
    public int MagsDropped { get; private set; }
    public string LastReport { get; private set; } = "";
    /// <summary>Times of the last shot's slide events (s after the shot): back at the frame, home. Tests and the shot sound.</summary>
    public float LastCycleBack { get; private set; } = -1;
    public float LastCycleHome { get; private set; } = -1;
    /// <summary>Peak muzzle rise of the last shot (deg) and when it was back under 1 deg (s). Tests.</summary>
    public float LastRecoilPeak { get; private set; }
    public float LastRecoilSettle { get; private set; } = -1;

    // ------------------------------------------------------------------ settings

    [Tooltip("hp a bullet takes off a rover part, up to fullDamageRange (a 00 buck pellet is 25).")]
    public float bulletDamage = 45f;
    public float fullDamageRange = 75f, range = 300f;
    [Tooltip("Momentum handed to what the bullet hits (N·s): 14.9 g at 253 m/s, most of it.")]
    public float bulletImpulse = 3.4f;
    [Tooltip("Half-angle of the mechanical dispersion (deg): GI M1911A1, ~4-5 MOA.")]
    public float spreadDeg = 0.04f;
    [System.NonSerialized] public float aimZoom = 1.25f, aimTime = 0.2f;
    /// <summary>m from the eye to the grip at full aim (both arms out, isosceles).</summary>
    [System.NonSerialized] public float aimEyeToGrip = 0.46f;
    /// <summary>RMB held (or set by tests).</summary>
    [System.NonSerialized] public bool aiming;
    /// <summary>Tests: R / I held (the keys are read directly when the player has control), no breathing sway.</summary>
    [System.NonSerialized] public bool rackHeld, checkHeld, steady;
    public float Aim => aimB.Clamped;

    public ShotgunItem.BlastSpec Spec => new ShotgunItem.BlastSpec
    {
        pellets = 1, spreadDeg = spreadDeg, pelletDamage = bulletDamage, fullDamageRange = fullDamageRange, range = range, pelletImpulse = bulletImpulse,
    };

    // ------------------------------------------------------------------ slide model

    const float SlideMass = 0.37f;                        // estimate (slide + the barrel's share)
    const float SpringPreload = 40f, SpringFull = 71f;    // N, 16 lb recoil spring (estimate of the preload)
    const float HammerResist = 30f, StripFriction = 15f;  // N (estimates)
    const float Restitution = 0.3f;
    /// <summary>m/s the slide leaves with on a shot: ~4.3 N·s on slide + barrel (0.53 kg), less the frame's own recoil (estimate).</summary>
    public const float SlideKick = 7.5f;
    const float CockAt = 0.012f, EjectAt = 0.030f, FeedAt = 0.034f, CheckPull = 0.010f;
    /// <summary>A hand racking the slide: up to this speed (m/s) at this rate (m/s2): a brisk pull, ~0.1 s.</summary>
    const float PullSpeed = 0.6f, PullAccel = 14f;
    float slideS, slideV;
    bool handOnSlide, stopThumb, feeding; float pullV;
    float handTargetS, lastShotAt = -10f;

    float SpringForce(float s) => SpringPreload + (SpringFull - SpringPreload) * s / M1911Model.Stroke;

    void StepSlide(float dt)
    {
        if (dt <= 0) return;
        int n = Mathf.Clamp(Mathf.CeilToInt(dt / 0.0002f), 1, 400);
        float h = dt / n;
        for (int i = 0; i < n; i++)
        {
            float prev = slideS;
            if (handOnSlide)
            {
                // the hand drags it (kinematic: the arm beats the spring)
                pullV = Mathf.Min(PullSpeed, pullV + PullAccel * h);
                slideS = Mathf.MoveTowards(slideS, handTargetS, pullV * h);
                slideV = (slideS - prev) / h;
                if (prev < M1911Model.Stroke && slideS >= M1911Model.Stroke) springs.Jolt(new Vector3(0, 0, -0.14f), new Vector3(0.7f, 0, -0.3f));   // hauled against the frame
            }
            else
            {
                if (slideS <= 0 && slideV <= 0) { slideS = 0; slideV = 0; continue; }
                if (SlideStopUp && Mathf.Abs(slideS - M1911Model.LockBack) < 1e-5f && slideV <= 0) { slideV = 0; continue; }
                float f = -SpringForce(slideS);
                if (slideV > 0 && !HammerCocked && slideS > 0.004f && slideS < 0.014f) f -= HammerResist;
                if (slideV < 0 && feeding) f += StripFriction;
                slideV += f / SlideMass * h;
                slideS += slideV * h;
                if (slideS >= M1911Model.Stroke)
                {
                    slideS = M1911Model.Stroke;
                    if (slideV > 0) { if (LastCycleBack < 0 && Time.time - lastShotAt < 0.1f) LastCycleBack = cycleT; slideV = -Restitution * slideV; }
                }
                if (SlideStopUp && prev > M1911Model.LockBack && slideS <= M1911Model.LockBack && slideV < 0)
                {
                    slideS = M1911Model.LockBack; slideV = 0;
                    GunSounds.SlideLock(At);
                    Debug.Log($"[Pistol] slide locked open (magazine {(MagIn ? MagRounds + " left" : "out")})");
                }
                if (slideS <= 0)
                {
                    float speed = -slideV;
                    slideS = 0; slideV = 0;
                    if (feeding) { feeding = false; Chamber = Round.Live; }
                    if (Time.time - lastShotAt < 0.1f) { if (LastCycleHome < 0) LastCycleHome = cycleT; }
                    else if (speed > 0.2f)
                    {
                        GunSounds.SlideHome(At, speed);
                        // its momentum goes into the gun and the hands (~3 kg): a nudge forward, the muzzle nods
                        springs.Jolt(new Vector3(0, 0, SlideMass * speed / 3f), new Vector3(-0.45f * speed, 0, 0.12f * speed));
                    }
                }
            }
            cycleT += h;
            SlideEvents(prev, slideS);
        }
    }
    float cycleT;

    // what the parts do as the slide passes them (prev -> now)
    void SlideEvents(float prev, float now)
    {
        if (Owner == null) return;          // another player's copy: only the look (its state comes with NetState)
        if (now > prev)
        {
            if (prev < CockAt && now >= CockAt) HammerCocked = true;
            if (prev < EjectAt && now >= EjectAt && Chamber != Round.None) { EjectRound(Chamber == Round.Live); Chamber = Round.None; }
            if (prev < EjectAt && now >= EjectAt && feeding) { EjectRound(true); feeding = false; }     // a round half fed, pulled back: it falls out
            // an empty magazine's follower lifts the slide stop as the slide passes its notch
            if (now >= M1911Model.LockBack && MagIn && MagRounds == 0) SlideStopUp = true;
            // off the notch: the stop drops unless something holds it up (the follower, the thumb)
            if (now > M1911Model.LockBack + 0.001f && SlideStopUp && !(MagIn && MagRounds == 0) && !stopThumb) SlideStopUp = false;
        }
        else if (now < prev)
        {
            if (prev >= FeedAt && now < FeedAt && MagIn && MagRounds > 0 && Chamber == Round.None && !feeding)
            {
                feeding = true;
                MagRounds--;
            }
        }
    }

    Vector3 At => model != null ? model.transform.position : transform.position;

    // ------------------------------------------------------------------ the controls

    public override void Primary() => PullTrigger();

    /// <summary>LMB: the trigger.</summary>
    public void PullTrigger()
    {
        triggerAt = Time.time;
        if (Owner == null) return;
        if (Safe) { Flash("SAFETY ON  [G]"); return; }
        if (act == Act.Cock || act == Act.Decock || act == Act.MagInsert || act == Act.Rack || act == Act.Check) return;
        if (!InBattery) { Flash(SlideLocked ? "SLIDE LOCKED OPEN" : "SLIDE OUT OF BATTERY"); return; }   // the disconnector
        if (!HammerCocked) { Flash("HAMMER DOWN  [H] / [R]"); return; }
        // being drawn, or in the run carry: it comes up first (~0.1 s), then fires
        if (!Up && Chamber == Round.Live) { raisedAt = Time.time; if (!pending) pendingAt = Time.time; pending = true; return; }
        HammerCocked = false;
        hammerAngle = M1911Model.HammerDown;
        if (Chamber == Round.Live) Fire();
        else
        {
            DryFires++;
            GunSounds.HammerDrop(At);
            Flash("CLICK");
            Debug.Log($"[Pistol] click: nothing chambered (magazine {(MagIn ? MagRounds.ToString() : "out")})");
        }
    }

    /// <summary>R pressed: start racking (the key is then watched while held; tests set <see cref="rackHeld"/>).</summary>
    public override void Reload()
    {
        if (Owner == null || act != Act.None) return;
        if (Safe && InBattery) { Flash("SAFETY ON: THE SLIDE IS LOCKED  [G]"); return; }
        StartAct(Act.Rack);
    }

    /// <summary>Q: the magazine catch.</summary>
    public void MagRelease()
    {
        if (Owner == null) return;
        if (!MagIn) { Flash("NO MAGAZINE IN"); return; }
        if (act != Act.None && act != Act.Rack) return;
        if (act == Act.Rack) { DropMagazine(); return; }      // the right thumb is free while the left hand holds the slide
        StartAct(Act.MagDrop);
    }

    /// <summary>Z: a fresh magazine from the belt.</summary>
    public void InsertMag()
    {
        if (Owner == null || act != Act.None) return;
        if (MagIn) { Flash("MAGAZINE ALREADY IN  [Q] DROPS IT"); return; }
        StartAct(Act.MagInsert);
    }

    /// <summary>F: the slide stop.</summary>
    public void SlideStop()
    {
        if (Owner == null) return;
        if (act == Act.Rack && handOnSlide) { stopThumb = true; SlideStopUp = true; GunSounds.SafetyClick(At); return; }   // hold it open
        if (act != Act.None) return;
        if (!SlideLocked) { Flash("SLIDE STOP: THE SLIDE IS FORWARD"); return; }
        StartAct(Act.SlideStop);
    }

    /// <summary>G: the thumb safety.</summary>
    public void ToggleSafety()
    {
        if (Owner == null || act != Act.None) return;
        if (!Safe && !HammerCocked) { Flash("SAFETY WON'T GO ON: HAMMER DOWN"); return; }
        if (!Safe && !InBattery) { Flash("SAFETY WON'T GO ON: SLIDE OPEN"); return; }
        StartAct(Act.Safety);
    }

    /// <summary>H: cock the hammer, or lower it (thumb on it, trigger pressed).</summary>
    public void Hammer()
    {
        if (Owner == null || act != Act.None) return;
        if (Safe) { Flash("SAFETY ON  [G]"); return; }
        if (!InBattery) { Flash("SLIDE OPEN: THE SLIDE COCKS IT"); return; }
        StartAct(HammerCocked ? Act.Decock : Act.Cock);
    }

    void Flash(string text) { flash = text; flashAt = Time.time; }
    string flash = ""; float flashAt = -10f, triggerAt = -10f;
    bool triggerHeld;

    // ------------------------------------------------------------------ actions of the hands (one at a time)

    Act act = Act.None;
    float actStart, releaseAt = -1f;     // Rack / Check: when the hand let go of the slide
    bool actDone;                         // the act's moment has happened (seated, toggled, ...)
    bool tapped;                          // Rack / Check: the key was let go before the hand reached the slide
    int magInsertRounds;

    /// <summary>Seconds each act takes (Rack and Check: reach; then as long as the key is held; then the hand comes back).</summary>
    static float Duration(Act a) => a switch
    {
        Act.MagDrop => 0.45f, Act.MagInsert => 1.25f, Act.Cock => 0.5f, Act.Decock => 0.9f, Act.Safety => 0.26f, Act.SlideStop => 0.32f,
        _ => 0f,
    };
    const float ReachRack = 0.15f, ReachCheck = 0.2f, HandBack = 0.24f;
    float Reach => act == Act.Check ? ReachCheck : ReachRack;
    // thumb jobs (s): the thumb gets to the part, works it (the part moves with it), the hand goes back
    const float MagDropAt = 0.14f, CockFrom = 0.15f, CockDoneAt = 0.32f, DecockFrom = 0.15f, DecockAt = 0.68f, SafetyFrom = 0.08f, SafetyAt = 0.12f,
                StopFrom = 0.1f, StopAt = 0.14f;
    // magazine change (s): hand to the belt, grab, under the well, in (catch clicks), palm slap, back on the gun
    const float MToPouch = 0.3f, MGrab = 0.36f, MUnder = 0.76f, MSeated = 0.9f, MSlap = 0.98f, MBack = 1.25f;

    void StartAct(Act a)
    {
        act = a; actStart = Time.time; pullV = 0; pending = false; actWas = a; releaseAt = -1f; actDone = false; tapped = false;
        if (a == Act.Rack || a == Act.Check) { stopThumb = false; }
        if (a == Act.MagInsert) magInsertRounds = MagCapacity;
    }

    float ActT => Time.time - actStart;

    void UpdateAct(bool rHeld, bool iHeld)
    {
        float t = ActT;
        switch (act)
        {
            case Act.Rack:
            case Act.Check:
            {
                bool held = act == Act.Rack ? rHeld : iHeld;
                if (releaseAt >= 0) { if (Time.time - releaseAt >= HandBack) act = Act.None; break; }
                // let go before the hand got there (a tap): still a full pull, then let go
                if (!held && !handOnSlide) tapped = true;
                if (t >= Reach && !handOnSlide)
                {
                    if (Safe && InBattery) { releaseAt = Time.time; break; }
                    handOnSlide = true;
                    handTargetS = act == Act.Rack ? M1911Model.Stroke : Mathf.Max(slideS, CheckPull);
                    if (act == Act.Rack) GunSounds.SlideBack(At);
                }
                if (handOnSlide && (tapped ? Mathf.Abs(slideS - handTargetS) < 1e-4f : !held))
                {
                    // let go where it is: from the back it flies home (half a pull may not feed: that is the gun, not a bug)
                    handOnSlide = false; releaseAt = Time.time; slideV = 0; stopThumb = false; trackL.Change(0.11f);
                    if (act == Act.Check) Debug.Log($"[Pistol] press check: {(Chamber == Round.Live ? "a round chambered" : "chamber empty")}");
                }
                break;
            }
            case Act.MagDrop:
                if (!actDone && t >= MagDropAt) { actDone = true; DropMagazine(); }
                if (t >= Duration(act)) act = Act.None;
                break;
            case Act.MagInsert:
                if (!actDone && t >= MSeated)
                {
                    actDone = true; MagIn = true; MagRounds = magInsertRounds;
                    GunSounds.MagIn(At);
                    springs.Jolt(new Vector3(0, 0.2f, 0), new Vector3(0.9f, 0, 0.2f));       // the heel of the hand on the floorplate
                    Debug.Log($"[Pistol] magazine in ({MagRounds}), slide {(SlideLocked ? "locked open" : InBattery ? "forward" : "back")}");
                }
                if (t >= MBack) act = Act.None;
                break;
            case Act.Cock:
                if (!actDone && t >= CockDoneAt) { actDone = true; HammerCocked = true; GunSounds.HammerCock(At); }
                if (t >= Duration(act)) act = Act.None;
                break;
            case Act.Decock:
                if (!actDone && t >= DecockAt) { actDone = true; HammerCocked = false; GunSounds.SafetyClick(At); }
                if (t >= Duration(act)) act = Act.None;
                break;
            case Act.Safety:
                if (!actDone && t >= SafetyAt) { actDone = true; Safe = !Safe; GunSounds.SafetyClick(At); }
                if (t >= Duration(act)) act = Act.None;
                break;
            case Act.SlideStop:
                if (!actDone && t >= StopAt)
                {
                    actDone = true; SlideStopUp = false; slideV = 0;     // the spring takes it home (feeding as it passes the magazine)
                    GunSounds.SafetyClick(At);
                }
                if (t >= Duration(act)) act = Act.None;
                break;
        }
    }

    // ------------------------------------------------------------------ firing

    void Fire()
    {
        if (Owner == null || model == null) return;
        RobotDamage.EnsureAll();
        raisedAt = Time.time;   // up out of the run carry: the bullet goes along the bore
        ComputePose(Owner); PoseWorld(Owner);
        Chamber = Round.Fired;
        ShotsFired++;
        lastShotAt = Time.time; cycleT = 0; LastCycleBack = LastCycleHome = -1;
        handOnSlide = false;
        slideV = SlideKick;
        Vector3 m = muzzle != null ? muzzle.position : gunPos + gunRot * new Vector3(0, M1911Model.Bore, M1911Model.MuzzleZ);
        // along the bore (sway, lag and all), tipped up to meet the line of sight at 25 m
        float zero = Mathf.Atan2(M1911Model.SightLine - M1911Model.Bore, 25f) * Mathf.Rad2Deg;
        Vector3 dir = gunRot * Quaternion.Euler(-zero, 0, 0) * Vector3.forward;
        // recoil into the hands
        recPv += 9.4f * Random.Range(0.92f, 1.08f);
        recBv += 1.2f;
        recYv += Random.Range(-1.6f, 1.6f);
        recRv += Random.Range(-1.0f, 2.0f);
        springs.KickView(0.8f);
        LastRecoilPeak = 0; LastRecoilSettle = -1;
        ShotgunItem.Report(m, dir, Spec);
        int seed = Random.Range(int.MinValue, int.MaxValue);
        var net = SimFlake.Net.NetSession.Instance;
        if (SimFlake.Net.NetSession.IsClient)
        {
            LastReport = ShotgunItem.Blast(m, dir, seed, Spec, Owner.transform, Owner.displayName, false);
            net.SendFire(m, dir, seed, Spec);
        }
        else
        {
            LastReport = ShotgunItem.Blast(m, dir, seed, Spec, Owner.transform, Owner.displayName, true);
            if (SimFlake.Net.NetSession.IsHost) net.HostShot(Owner, m, dir, seed, Spec);
        }
        Debug.Log($"[Pistol] shot {ShotsFired} from {m:F2} dir {dir:F3}: {LastReport}");
    }

    // ------------------------------------------------------------------ brass and magazines in the world

    static readonly Queue<GameObject> droppedMags = new Queue<GameObject>();

    void EjectRound(bool live)
    {
        Ejected++; if (live) LiveEjected++;
        if (model == null) return;
        // out of the port on the right, up and a little back; harder when the slide is fast (a shot) than by hand
        float speed = Mathf.Clamp01(Mathf.Abs(slideV) / SlideKick);
        Vector3 carry = Owner != null ? Owner.Velocity : Vector3.zero;
        Vector3 local = new Vector3(Random.Range(1.2f, 1.8f) + 2.0f * speed, Random.Range(0.6f, 1.0f) + 1.3f * speed, -0.2f - 0.6f * speed + Random.Range(-0.2f, 0.2f));
        Vector3 p = model.transform.TransformPoint(new Vector3(M1911Model.SlideHalf - 0.004f, M1911Model.Bore + 0.004f, M1911Model.Breech - EjectAt));
        var c = M1911Model.BuildCartridge(null, live ? "Ejected round" : "Spent .45 case", live);
        c.transform.SetPositionAndRotation(p, model.transform.rotation * Quaternion.Euler(0, Random.Range(60f, 120f), 0));
        Throw(c, carry + model.transform.rotation * local, Random.insideUnitSphere * 30f, 1, 0.006f,
              live ? M1911Model.RoundMass : M1911Model.CaseMass, live ? M1911Model.CartridgeLength : M1911Model.CaseLength, 30f);
    }

    /// <summary>The magazine catch let go: the magazine falls out of the well (with what is left in it).</summary>
    void DropMagazine()
    {
        if (!MagIn) return;
        MagIn = false; MagsDropped++;
        GunSounds.MagOut(At);
        Debug.Log($"[Pistol] magazine dropped with {MagRounds} in it");
        if (model != null) SpawnFallingMag(MagRounds, Owner != null ? Owner.Velocity : Vector3.zero);
        MagRounds = 0;
    }

    void SpawnFallingMag(int rounds, Vector3 carry)
    {
        var seat = model.transform;
        Quaternion magRot = seat.rotation * M1911Model.MagSeatRot;
        // a wrapper whose +z runs up the magazine (ShellFall lays its z along the ground)
        var root = new GameObject("Dropped magazine");
        root.transform.SetPositionAndRotation(seat.TransformPoint(M1911Model.MagSeat), magRot * Quaternion.Euler(-90, 0, 0));
        var mag = M1911Model.BuildMagazine(root.transform, "Magazine", rounds);
        mag.transform.localRotation = Quaternion.Euler(90, 0, 0);
        Throw(root, carry + magRot * Vector3.down * 0.9f, Random.insideUnitSphere * 3f, 2, 0.008f, M1911Model.MagMass + rounds * M1911Model.RoundMass, 0f, 120f,
              new Vector3(0, 0, -M1911Model.MagLength / 2), new Vector3(M1911Model.MagWidth + 0.002f, M1911Model.MagDepth + 0.002f, M1911Model.MagLength));
        droppedMags.Enqueue(root);
        while (droppedMags.Count > 8) { var o = droppedMags.Dequeue(); if (o != null) Destroy(o); }
    }

    /// <summary>A loose thing (brass, a magazine): a Rigidbody where physics runs, a <see cref="ShellFall"/> on a network client.</summary>
    static void Throw(GameObject g, Vector3 v, Vector3 w, int sound, float radius, float mass, float length, float life, Vector3? boxCentre = null, Vector3? boxSize = null)
    {
        if (boxSize.HasValue) { var b = g.AddComponent<BoxCollider>(); b.center = boxCentre ?? Vector3.zero; b.size = boxSize.Value; }
        else { var col = g.AddComponent<CapsuleCollider>(); col.direction = 2; col.radius = radius; col.height = length; col.center = new Vector3(0, 0, length / 2); }
        var rb = g.AddComponent<Rigidbody>(); rb.mass = mass;
        rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
        g.AddComponent<SpentCase>().sound = sound;
        if (SimFlake.Net.NetSession.IsClient)
        {
            rb.isKinematic = true;
            var f = g.AddComponent<ShellFall>(); f.velocity = v; f.spin = w; f.radius = radius; f.sound = sound;
        }
        else { rb.velocity = v; rb.angularVelocity = w; }
        Destroy(g, life);
    }

    // ------------------------------------------------------------------ model

    GameObject model, gunMag, handMag;
    Transform muzzle, slide, barrel, hammer, trigger, safety, stopLever, magCatch;
    GameObject chamberRound, breechRound;
    Vector3 gunPos; Quaternion gunRot = Quaternion.identity;
    float hammerAngle = M1911Model.HammerCockedDeg;

    void Start()
    {
        worldModel = model = M1911Model.Build(transform);
        var t = model.transform;
        muzzle = t.Find("Muzzle"); slide = t.Find("Slide"); barrel = t.Find("Barrel"); hammer = t.Find("Hammer"); trigger = t.Find("Trigger");
        safety = t.Find("Thumb safety"); stopLever = t.Find("Slide stop"); magCatch = t.Find("Mag catch");
        gunMag = t.Find("Magazine")?.gameObject;
        chamberRound = barrel != null ? barrel.Find("Chambered round")?.gameObject : null;
        breechRound = slide != null ? slide.Find("Breech round")?.gameObject : null;
        handMag = M1911Model.BuildMagazine(t, "Magazine in hand", MagCapacity);
        handMag.SetActive(false);
        hammerAngle = HammerCocked ? M1911Model.HammerCockedDeg : M1911Model.HammerDown;
        model.SetActive(Selected);
    }

    protected override void OnSelectedChanged(bool s)
    {
        bool change = s != inHand; inHand = s;
        if (s) { RobotDamage.EnsureAll(); if (change) Draw(); return; }
        // put away mid-job: the hand lets go of the slide (it flies home), a magazine not yet in goes back on the belt
        if (handOnSlide) { handOnSlide = false; slideV = 0; }
        stopThumb = false;
        if (act == Act.MagDrop && !actDone) DropMagazine();
        act = Act.None; aiming = pending = false; aimB.Snap(0); workB.Snap(0);
        if (handMag != null) handMag.SetActive(false);
        if (change && model != null) GunStow.Put(this, model.transform, Owner, StowRot, 0.22f);
    }
    bool inHand;

    // ------------------------------------------------------------------ holding it: blends, springs, the draw

    readonly GunSprings springs = new GunSprings();      // being worked, drift, the view's kick (the shot has its own, StepRecoil)
    readonly HandTrack trackR = new HandTrack(), trackL = new HandTrack();
    readonly HandPath path = new HandPath();
    Blend aimB, workB, drawB; Spring1 port, push; Spring3 workPos, workEul; Spring1 workReady;
    Act actWas = Act.None;      // the last act: its pose is the one being left
    bool pending; float pendingAt;

    // holstered at the right hip, muzzle down: the hand goes down to it (DrawReach), draws it up along the ribs, turns it level
    // there and presses it out to meet the support hand (DrawUp and the settling after it)
    const float DrawReach = 0.12f, DrawUp = 0.24f;
    static Vector3 StowPos = new Vector3(0.19f, -0.6f, 0f), DrawVia = new Vector3(0.15f, -0.3f, 0.12f); static Quaternion StowRot = Quaternion.Euler(80, 0, 0);
    float drawnAt = -10f;

    void Draw()
    {
        drawnAt = Time.time; pending = false;
        drawB.Snap(0); aimB.Snap(0); workB.Snap(0); port = push = default; springs.Clear();
        if (TryGetComponent(out GunStow st)) st.Cancel();
        if (Owner == null) return;
        if (!GunMath.OwnDraw) { drawB.Snap(1); drawnAt = -10f; trackR.Forget(); trackL.Forget(); return; }
        if (trackR.StartFrom(Owner, true, 0.3f)) trackR.Change(DrawReach + 0.03f);
        if (trackL.StartFrom(Owner, false, 0.3f)) trackL.Change(DrawReach + DrawUp + 0.05f);
    }

    /// <summary>Out and up: it points where the eyes look.</summary>
    bool Up => Owner == null || drawB.Value > 0.93f && port.x < 0.12f;

    void StepHold()
    {
        float dt = Time.deltaTime;
        if (Owner == null || dt <= 0) return;
        drawB.Step(Time.time - drawnAt >= DrawReach, DrawUp, dt, 28f, 0.7f);
        bool bigJob = act == Act.Rack || act == Act.Check || act == Act.MagInsert || act == Act.MagDrop || act == Act.Cock || act == Act.Decock;
        aimB.Step(aiming && !bigJob && drawB.Value > 0.8f && !(pending && !Up), aimTime * 0.9f, dt, 34f, 0.74f);
        float t = ActT;
        bool working = act == Act.None ? false : act == Act.Rack || act == Act.Check ? releaseAt < 0 : t < (act == Act.MagInsert ? MBack : Duration(act)) - 0.24f;
        bool first = workB.Value < 0.03f;
        workB.Step(working, act == Act.Safety || act == Act.SlideStop ? 0.1f : 0.15f, dt, 34f, 0.76f);
        // the pose of the act (kept while it is left; from one straight into another it moves over)
        WorkPose(actWas, out var wp, out var we);
        float rd = actWas == Act.Safety || actWas == Act.SlideStop || actWas == Act.None ? 1 : 0;
        if (first) { workPos.x = wp; workEul.x = we; workReady.x = rd; workPos.v = workEul.v = Vector3.zero; workReady.v = 0; }
        else { workPos.Step(wp, 22f, 0.9f, dt); workEul.Step(we, 22f, 0.9f, dt); workReady.Step(rd, 22f, 1f, dt); }
        push.Step(act == Act.Rack && handOnSlide ? slideS * 0.5f : 0, 45f, 0.75f, dt);
        // the run carry; a shot brings it up for a while
        float rc = Owner.RunCarry * Mathf.SmoothStep(0, 1, (Time.time - raisedAt - 1f) / 0.4f);
        port.Step(rc, rc < port.x ? 34f : 15f, 0.85f, dt);
        springs.Step(Owner, dt, 26f, 0.6f, 20f, 0.5f, 0, 10f, 1f);
        if (pending) { raisedAt = Time.time; if (Up) { pending = false; PullTrigger(); } else if (Time.time - pendingAt > 1.5f) pending = false; }
    }

    public bool OwnsDraw => GunMath.OwnDraw;
    /// <summary>Square behind it (isosceles), leaning into it a little; the shoulders give with each shot.</summary>
    public BodyHold Hold
    {
        get
        {
            if (Owner == null) return default;
            float up = GunMath.MinJerk((Time.time - drawnAt - DrawReach * 0.4f) / 0.12f) * (1 - Mathf.Clamp01(port.x)), a = Aim, w = workB.Clamped;
            return new BodyHold { lean = up * Mathf.Lerp(Mathf.Lerp(2f, 5f, a), 3f, w), reachLeft = up * w * (act == Act.MagInsert ? 12f : 0), blade = up * Mathf.Lerp(3f, 0f, a) * (1 - w), push = Mathf.Max(0, recB) * 0.7f };
        }
    }
    /// <summary>A shot kicks the view up a little.</summary>
    public override float ViewDip => -springs.ViewKick;

    void ApplyParts()
    {
        if (model == null) return;
        float s = slideS;
        if (slide != null) slide.localPosition = new Vector3(0, 0, -s);
        if (barrel != null)
        {
            // back with the slide for 2.5 mm, then the link pulls its rear down 1.5 mm (out of the slide's lugs)
            float back = Mathf.Min(s, 0.0025f), tilt = Mathf.Clamp01((s - 0.0025f) / 0.004f) * Mathf.Atan2(0.0015f, 0.075f) * Mathf.Rad2Deg;
            barrel.localPosition = M1911Model.BarrelPivot - new Vector3(0, 0, back);
            barrel.localRotation = Quaternion.Euler(-tilt, 0, 0);
        }
        // hammer: pushed back by the slide, held by the sear, thumbed, falls in ~3 ms
        float target = HammerCocked ? M1911Model.HammerCockedDeg : M1911Model.HammerDown;
        float t = ActT;
        // the thumb draws it back past the sear (it clicks), or takes its weight off the sear and lets it down slowly
        if (act == Act.Cock) target = Mathf.Lerp(M1911Model.HammerDown, M1911Model.HammerCockedDeg - 5f, Ease(Seg(t, CockFrom, CockDoneAt)));
        else if (act == Act.Decock) target = t < DecockFrom + 0.1f ? Mathf.Lerp(M1911Model.HammerCockedDeg, M1911Model.HammerCockedDeg - 5f, Seg(t, DecockFrom, DecockFrom + 0.1f))
                                               : Mathf.Lerp(M1911Model.HammerCockedDeg - 5f, M1911Model.HammerDown, Ease(Seg(t, DecockFrom + 0.13f, DecockAt)));
        if (s > 0.003f) target = Mathf.Min(target, Mathf.Lerp(M1911Model.HammerDown, M1911Model.HammerCockedDeg - 4f, Mathf.Clamp01((s - 0.003f) / 0.011f)));
        hammerAngle = target > hammerAngle ? Mathf.MoveTowards(hammerAngle, target, 20000f * Time.deltaTime) : target;
        if (hammer != null) hammer.localRotation = Quaternion.Euler(hammerAngle, 0, 0);
        if (trigger != null)
        {
            bool pulled = triggerHeld || Time.time - triggerAt < 0.12f || act == Act.Decock && t > DecockFrom + 0.1f && t < DecockAt;
            trigger.localPosition = new Vector3(0, 0, pulled ? -0.003f : 0);
        }
        float safeT = act == Act.Safety ? Ease(Seg(t, SafetyFrom, SafetyAt)) : 0;
        float safeAngle = (Safe ? 1 - safeT : safeT) * M1911Model.SafetyOnDeg;
        if (safety != null) safety.localRotation = Quaternion.Euler(safeAngle, 0, 0);
        if (stopLever != null)
        {
            float up = SlideStopUp ? 1 : 0;
            if (act == Act.SlideStop) up = 1 - Ease(Seg(t, StopFrom, StopAt));
            stopLever.localRotation = Quaternion.Euler(up * M1911Model.StopUpDeg, 0, 0);
        }
        if (magCatch != null)
        {
            bool pressed = act == Act.MagDrop && t > MagDropAt - 0.03f && t < MagDropAt + 0.12f;
            magCatch.localPosition = M1911Model.CatchPos + new Vector3(pressed ? 0.002f : 0, 0, 0);
        }
        // the round: in the chamber, or held on the breech face by the extractor once the slide moves (it comes back with it
        // until the ejector throws it out); a round being fed rides in front of the breech face
        bool inChamber = Chamber != Round.None || feeding;
        bool onFace = inChamber && s > 0.0005f;
        if (chamberRound != null && chamberRound.activeSelf != (inChamber && !onFace)) chamberRound.SetActive(inChamber && !onFace);
        if (breechRound != null && breechRound.activeSelf != onFace) breechRound.SetActive(onFace);
        bool magVisible = MagIn && !(act == Act.MagInsert && !actDone);
        if (gunMag != null)
        {
            if (gunMag.activeSelf != magVisible) gunMag.SetActive(magVisible);
            M1911Model.SetRounds(gunMag, feeding ? MagRounds + 1 : MagRounds);
        }
    }

    // ------------------------------------------------------------------ update

    void Update()
    {
        bool input = Owner != null && Owner.IsControlled && !SimMenu.IsOpen && !Owner.scripted && !Owner.lookLocked && Selected;
        if (input)
        {
            if (Input.GetKeyDown(KeyCode.Q)) MagRelease();
            if (Input.GetKeyDown(KeyCode.Z)) InsertMag();
            if (Input.GetKeyDown(KeyCode.F)) SlideStop();
            if (Input.GetKeyDown(KeyCode.G)) ToggleSafety();
            if (Input.GetKeyDown(KeyCode.H)) Hammer();
        }
        bool scripted = Owner != null && Owner.scripted;
        bool rHeld = scripted ? rackHeld : input && Input.GetKey(KeyCode.R);
        bool iHeld = scripted ? checkHeld : input && Input.GetKey(KeyCode.I);
        if (Owner != null && act == Act.None && iHeld && !checkWas) { if (Safe) Flash("SAFETY ON: THE SLIDE IS LOCKED  [G]"); else StartAct(Act.Check); }
        checkWas = iHeld;
        if (Owner != null) UpdateAct(rHeld, iHeld);
        StepSlide(Time.deltaTime);
        StepRecoil(Time.deltaTime);
        StepHold();
        ApplyParts();
    }
    bool checkWas;

    public override void Held(bool primary, bool secondary) { aiming = secondary; triggerHeld = primary; }
    public override float Zoom => Mathf.Lerp(1f, aimZoom, Aim);
    public override bool HidesCrosshair => Aim > 0.5f;

    // ------------------------------------------------------------------ recoil and sway (springs)

    float recP, recPv, recB, recBv, recY, recYv, recR, recRv;     // muzzle rise (rad), back (m), yaw and roll (rad)
    Vector2 sway, swayV;                                          // lag behind the look: yaw, pitch (deg)
    float bobPhase;

    void StepRecoil(float dt)
    {
        if (dt <= 0) return;
        int n = Mathf.Clamp(Mathf.CeilToInt(dt / 0.001f), 1, 200);
        float h = dt / n;
        const float wp = 22f, zp = 0.55f, wb = 25f, zb = 0.7f;
        for (int i = 0; i < n; i++)
        {
            recPv += (-wp * wp * recP - 2 * zp * wp * recPv) * h; recP += recPv * h;
            recYv += (-wp * wp * recY - 2 * zp * wp * recYv) * h; recY += recYv * h;
            recRv += (-wp * wp * recR - 2 * zp * wp * recRv) * h; recR += recRv * h;
            recBv += (-wb * wb * recB - 2 * zb * wb * recBv) * h; recB += recBv * h;
        }
        float deg = recP * Mathf.Rad2Deg;
        if (Time.time - lastShotAt < 1f)
        {
            if (deg > LastRecoilPeak) LastRecoilPeak = deg;
            if (LastRecoilSettle < 0 && LastRecoilPeak > 1f && Mathf.Abs(deg) < 1f && recPv < 0) LastRecoilSettle = Time.time - lastShotAt;
        }
        // the gun lags the look: a spring towards an offset proportional to how fast the view turns (deg/s x 40 ms, max 6 deg)
        if (Owner != null)
        {
            Vector2 md = Owner.MouseDelta;
            float lag = Mathf.Lerp(0.04f, 0.018f, Aim);
            Vector2 want = Vector2.ClampMagnitude(new Vector2(-md.x, md.y) / Mathf.Max(dt, 1e-3f) * lag, 6f);
            const float ws = 14f, zs = 0.75f;
            swayV += (ws * ws * (want - sway) - 2 * zs * ws * swayV) * dt;
            sway += swayV * dt;
            float speed = new Vector2(Owner.Velocity.x, Owner.Velocity.z).magnitude;
            bobPhase += dt * speed * 4.2f;
        }
    }

    // ------------------------------------------------------------------ holding it

    static float Seg(float t, float a, float b) => Mathf.Clamp01((t - a) / (b - a));
    static float Ease(float x) => GunMath.MinJerk(x);
    static Vector3 Arc(Vector3 a, Vector3 b, float x, Vector3 bulge) => Vector3.Lerp(a, b, Ease(x)) + bulge * GunMath.Hump(Ease(x));
    Vector3 GunToWorld(Vector3 local) => gunPos + gunRot * local;

    /// <summary>How far into the act's own pose the gun is (0..1).</summary>
    float WorkWeight => workB.Clamped;

    // Where the gun goes for each job, from the eye (look frame): position and (pitch, yaw, roll) in deg; the muzzle stays
    // downrange. Rack: drawn in to the middle of the chest, canted ~40 deg inboard (the port up, the brass away from the face)
    // for the overhand push-pull; press check: up under the eyes, canted so the port faces them; magazine: in the "workspace"
    // under the chin, muzzle up ~30 deg and the butt turned towards the support hand, the eyes on the well; hammer: tipped up
    // a little for the support thumb.
    static void WorkPose(Act act, out Vector3 pos, out Vector3 euler)
    {
        switch (act)
        {
            case Act.Rack: pos = new Vector3(0.02f, -0.19f, 0.3f); euler = new Vector3(-2, -10, 40); return;
            case Act.Check: pos = new Vector3(0.03f, -0.15f, 0.27f); euler = new Vector3(-8, -8, 45); return;
            case Act.MagInsert: pos = new Vector3(0.02f, -0.17f, 0.3f); euler = new Vector3(-30, -10, -15); return;
            case Act.MagDrop: pos = new Vector3(0.04f, -0.15f, 0.33f); euler = new Vector3(-10, -6, -18); return;
            case Act.Cock: case Act.Decock: pos = new Vector3(0.04f, -0.15f, 0.32f); euler = new Vector3(-10, -6, 10); return;
            default: pos = HipLocal; euler = new Vector3(0, 0, 8); return;      // thumb jobs: a slight cant
        }
    }
    /// <summary>Ready (not aiming): both hands, low in front of the chest, arms nearly straight (wrists a little below the
    /// shoulders: these arms are short, held higher or closer the elbows have to bend out to the sides), at the bottom of a
    /// first-person view.</summary>
    static readonly Vector3 HipLocal = new Vector3(0.05f, -0.2f, 0.4f);

    float raisedAt = -10f;
    // heft: ~1.1 kg, the centre of mass a little ahead of the hands round the grip, 0.22 m long, both hands on one grip
    public override Heft HeldHeft => new Heft { mass = M1911Model.Mass, comAhead = 0.03f, length = 0.22f, handSpan = 0f };
    public override bool HandsStayRunning => true;

    void ComputePose(AstronautController body)
    {
        var L = body.Look;
        // ready: low in front of the chest, both hands, pointing where the eyes look. It follows half of the look's pitch
        // (a low ready stays at chest height: looking up it drops in the view, looking down it comes up), so looking up
        // doesn't lift it out of the arms' reach and pull it back into the face
        Quaternion readyFrame = Quaternion.Slerp(body.transform.rotation, L.rotation, 0.5f);
        Vector3 hipPos = L.position + readyFrame * HipLocal;
        Vector3 aimPt = ShotgunItem.AimPointOf(body);
        Vector3 fwd = aimPt - hipPos;
        if (fwd.sqrMagnitude < 0.25f) fwd = L.forward;
        Quaternion hipRot = Quaternion.LookRotation(fwd.normalized, L.up);
        // running: drawn in to the chest, the muzzle down ahead (compressed ready); a shot brings it up (Fire) for a while
        float rc = port.x;
        if (Mathf.Abs(rc) > 1e-4f)
        {
            float fp = body.InFirstPerson ? 0.4f : 1f;    // seen from inside the head only a little (it stays in view)
            hipPos += readyFrame * new Vector3(-0.02f, -0.03f, -0.09f) * (rc * fp);
            hipRot = hipRot * Quaternion.Euler(25f * rc * fp, -6f * rc * fp, 0);
        }
        body.Carried(ref hipPos, ref hipRot);   // moves with the chest, swings with its weight
        float a = aimB.Value;
        // at the eye: arms out, the sight line (notch -> blade) through the eye along the look
        Quaternion adsRot = L.rotation;
        Vector3 adsPos = L.position + adsRot * new Vector3(0, -M1911Model.SightLine, aimEyeToGrip);
        Vector3 p = Vector3.LerpUnclamped(hipPos, adsPos, a);
        // on the way up the muzzle leads the sights a little: the blade is seen first and settles into the notch
        Quaternion q = Quaternion.SlerpUnclamped(hipRot, adsRot, a) * Quaternion.Euler(-2.5f * GunMath.Hump(a), 0, 0);
        // within the arms' reach: drawn back along the bore until both wrists get to the grip (the body's arms are short for
        // its hands: held all the way out, the gun would float in front of them); aiming, that is along the line of sight
        float pulled = KeepInReach(body, ref p, q, true, 0);
        float w = workB.Value;
        if (Mathf.Abs(w) > 1e-4f)
        {
            // thumb jobs (safety, slide stop) stay at the ready, in its frame; the rest come up into the look's
            Quaternion wf = Quaternion.Slerp(L.rotation, readyFrame, workReady.x);
            p = Vector3.LerpUnclamped(p, L.position + wf * workPos.x, w);
            q = Quaternion.SlerpUnclamped(q, wf * Quaternion.Euler(workEul.x), w);
            // racking: push-pull, the gun hand pushes the frame forward as the support hand pulls the slide back (half each)
            p += q * Vector3.forward * push.x;
            pulled += KeepInReach(body, ref p, q, LeftOnGrip, Mathf.Clamp01(w));
        }
        float d = drawB.Value;
        if (Mathf.Abs(d - 1) > 1e-4f)
        {
            Quaternion B = body.transform.rotation;
            Vector3 sp = L.position + B * StowPos, via = L.position + B * DrawVia;
            p = Vector3.LerpUnclamped(Vector3.LerpUnclamped(sp, via, d), Vector3.LerpUnclamped(via, p, d), d);
            q = Quaternion.SlerpUnclamped(B * StowRot, q, d + 0.25f * GunMath.Hump(d));       // level before it is all the way out
        }
        LastPullBack = pulled;
        // walking bob, breathing and tremor while aiming, lag behind the look, recoil (about the grip)
        float speed = new Vector2(body.Velocity.x, body.Velocity.z).magnitude, walk = Mathf.Clamp01(speed / 1.5f) * (1 - 0.6f * Mathf.Clamp01(a));
        p += q * new Vector3(Mathf.Sin(bobPhase) * 0.006f, Mathf.Abs(Mathf.Cos(bobPhase)) * 0.008f - 0.004f, 0) * walk;
        float bp = 0, by = 0;
        if (!steady)
        {
            float tt = Time.time;
            float amp = Mathf.Lerp(0.25f, 1f, a);
            springs.Sway(Mathf.Lerp(1f, 0.3f, a), out var drift, out _);
            p += body.transform.rotation * drift;
            bp = (0.35f * Mathf.Sin(2 * Mathf.PI * 0.23f * tt) + 0.08f * (Mathf.PerlinNoise(tt * 3f, 0.3f) - 0.5f)) * amp;
            by = (0.2f * Mathf.Sin(2 * Mathf.PI * 0.13f * tt + 1.3f) + 0.08f * (Mathf.PerlinNoise(0.7f, tt * 3f) - 0.5f)) * amp;
        }
        Vector3 jr = springs.rot.x;
        q = q * Quaternion.Euler(sway.y + bp - (recP + jr.x) * Mathf.Rad2Deg, sway.x + by + (recY + jr.y) * Mathf.Rad2Deg, -sway.x * 0.5f + (recR + jr.z) * Mathf.Rad2Deg);
        p += q * (new Vector3(0, recB * 0.25f, -recB) + springs.Offset);
        gunPos = p; gunRot = q;
    }

    /// <summary>Draw the gun back along its bore until the right wrist (and the left on the grip, or on the slide while
    /// racking / press-checking, weighted by <paramref name="work"/>) is within reach. Returns how far (m).</summary>
    float KeepInReach(AstronautController body, ref Vector3 p, Quaternion q, bool leftOnGrip, float work)
    {
        float pulled = 0;
        float rr = body.ArmReach(true, out var shR) * ReachUse, rl = body.ArmReach(false, out var shL) * ReachUse;
        for (int it = 0; it < 4; it++)
        {
            GripWrists(body, p, q, out var wr, out var wl, out _, out _, out _, out _);
            float excess = Vector3.Distance(wr, shR) - rr;
            if (leftOnGrip) excess = Mathf.Max(excess, Vector3.Distance(wl, shL) - rl);
            else if (work > 0 && (act == Act.Rack || act == Act.Check))
            {
                Vector3 lw = act == Act.Rack ? SlideWrist(body, p, q, out _, out _) : PinchWrist(body, p, q, out _, out _);
                excess = Mathf.Max(excess, (Vector3.Distance(lw, shL) - rl) * work);
            }
            if (work > 0 && (act == Act.MagDrop || act == Act.Safety || act == Act.Cock || act == Act.Decock || act == Act.SlideStop))
            {
                Vector3 tw = ThumbWrist(body, p, q, out bool rightThumb, out _, out _);
                excess = Mathf.Max(excess, (Vector3.Distance(tw, rightThumb ? shR : shL) - (rightThumb ? rr : rl)) * work);
            }
            if (excess <= 1e-4f) break;
            p -= q * Vector3.forward * (excess * 1.1f);
            pulled += excess * 1.1f;
        }
        return pulled;
    }

    /// <summary>Fraction of the arm's full length the wrist may be from the shoulder (a straight arm locks and looks wrong).</summary>
    const float ReachUse = 0.97f;
    /// <summary>m the gun was drawn back this frame to stay in the arms' reach (tests).</summary>
    public float LastPullBack { get; private set; }
    /// <summary>The support hand stays on the grip during this act (it is part of the reach the gun keeps within).</summary>
    bool LeftOnGrip => act != Act.Rack && act != Act.Check && act != Act.MagInsert;

    /// <summary>Both hands on the grip of a gun at (p, q): wrist targets and hand directions.</summary>
    void GripWrists(AstronautController body, Vector3 p, Quaternion q, out Vector3 wr, out Vector3 wl, out Vector3 rf, out Vector3 rt, out Vector3 lf, out Vector3 lt)
    {
        Vector3 f = q * Vector3.forward, u = q * Vector3.up, r = q * Vector3.right;
        // right hand high on the grip, web under the tang, a handshake turned onto the gun: the back of the hand along the
        // forearm (forward, a little down), palm on the right stock and the back strap, fingers round the front strap to the
        // left, thumb up and forward along the frame's left side (palm = fingers x thumb faces left)
        rf = (f * 0.93f - u * 0.3f - r * 0.12f).normalized; rt = (f * 0.7f + u * 0.4f - r * 0.6f).normalized;
        wr = body.WristForGrip(true, p + q * M1911Model.GripRight, rf, rt);
        // support hand: wrapped over the right hand's fingers from the left, thumb forward under the slide stop
        lf = (f * 0.45f - u * 0.6f + r * 0.55f).normalized; lt = (f * 0.95f + u * 0.15f - r * 0.1f).normalized;
        wl = body.WristForGrip(false, p + q * M1911Model.GripLeft, lf, lt);
    }

    public override void ArmTargets(AstronautController body, ref HandTarget right, ref HandTarget left)
    {
        ComputePose(body);
        Vector3 f = gunRot * Vector3.forward, u = gunRot * Vector3.up, r = gunRot * Vector3.right;
        var t = body.transform;
        float a = Aim;
        GripWrists(body, gunPos, gunRot, out var wr, out var support, out var rf, out var rt, out var lf, out var lt);
        right.active = right.ik = true;
        right.position = wr;
        right.fingers = rf; right.thumb = rt; right.grip = Time.time - drawnAt < DrawReach - 0.04f ? 0.35f : 0.95f;
        // elbows: at the ready and aiming they point down from the shoulders, a little out (arms hanging forward to the gun,
        // the forearms come up into a first-person view from below, not across it from the sides); working the gun (rack,
        // magazine, ...) out to the sides as those moves were made with
        float wk = WorkWeight;
        body.ArmReach(true, out var shR); body.ArmReach(false, out var shL);
        Vector3 downR = shR - t.up * 0.45f + t.right * Mathf.Lerp(0.12f, 0.22f, a) - t.forward * 0.05f;
        Vector3 downL = shL - t.up * 0.45f - t.right * Mathf.Lerp(0.12f, 0.22f, a) - t.forward * 0.05f;
        right.hasPole = true;
        right.pole = Vector3.Lerp(downR, t.position + t.up * Mathf.Lerp(0.85f, 1.15f, a) + t.right * Mathf.Lerp(0.5f, 0.35f, a) - t.forward * 0.1f, wk);
        left.active = left.ik = true;
        left.position = support; left.fingers = lf; left.thumb = lt; left.grip = 0.85f;
        left.hasPole = true;
        left.pole = Vector3.Lerp(downL, t.position + t.up * Mathf.Lerp(0.85f, 1.15f, a) - t.right * Mathf.Lerp(0.55f, 0.4f, a) - t.forward * 0.1f, wk);
        handMagShown = false;
        float T = ActT;
        switch (act)
        {
            case Act.Rack: SlideHand(body, ref left, support, lf, lt); break;
            case Act.Check: PinchHand(body, ref left, support, lf, lt); break;
            case Act.MagInsert: MagHand(body, ref left, support, lf, lt); break;
            case Act.MagDrop:
            {
                Vector3 b = ThumbWrist(body, gunPos, gunRot, out _, out var tf, out var tt);
                ThumbOn(ref right, wr, rf, rt, b, tf, tt, 0.6f * Seg(T, 0, MagDropAt - 0.03f) * (1 - Seg(T, MagDropAt + 0.12f, Duration(act))), 0.95f, 0.8f);
                // the support hand eases off (out of the magazine's way) and back
                float x = Mathf.Sin(Mathf.PI * Seg(T, 0, Duration(act)));
                left.position = support - u * 0.015f * x - r * 0.02f * x; left.grip = Mathf.Lerp(0.85f, 0.5f, x);
                break;
            }
            case Act.Safety:
            {
                Vector3 b = ThumbWrist(body, gunPos, gunRot, out _, out var tf, out var tt);
                // the body has no thumb joint of its own to flex: the hand only leans a third of the way towards it
                ThumbOn(ref right, wr, rf, rt, b, tf, tt, 0.35f * Seg(T, 0, SafetyFrom) * (1 - Seg(T, SafetyAt + 0.04f, Duration(act))), 0.95f, 0.95f);
                break;
            }
            case Act.Cock: case Act.Decock:
            {
                Vector3 b = ThumbWrist(body, gunPos, gunRot, out _, out var tf, out var tt);
                float on = act == Act.Cock ? CockFrom : DecockFrom, off = act == Act.Cock ? CockDoneAt + 0.02f : DecockAt + 0.02f;
                ThumbOn(ref left, support, lf, lt, b, tf, tt, Seg(T, 0, on) * (1 - Seg(T, off, Duration(act))), 0.85f, 0.3f);
                break;
            }
            case Act.SlideStop:
            {
                Vector3 b = ThumbWrist(body, gunPos, gunRot, out _, out var tf, out var tt);
                ThumbOn(ref left, support, lf, lt, b, tf, tt, Seg(T, 0, StopFrom) * (1 - Seg(T, StopAt + 0.04f, Duration(act))), 0.85f, 0.6f);
                break;
            }
        }
        // while a job goes on the hand belongs to the parts; what is left of the last one dies out (HandTrack)
        trackR.Apply(t, ref right, Time.deltaTime); trackL.Apply(t, ref left, Time.deltaTime);
        LastWristTargets = (right.position, left.position);
        LeftHandOn = act == Act.None ? model != null ? model.transform : null : act == Act.Rack && handOnSlide ? slide : null;
        if (Time.time - drawnAt < DrawReach + DrawUp + 0.09f) LeftHandOn = null;
    }

    /// <summary>The wrist targets handed to the body last (tests: did the hands get there?).</summary>
    public (Vector3 right, Vector3 left) LastWristTargets { get; private set; }

    /// <summary>The part the left hand holds (null while it moves from one to another): tests.</summary>
    public Transform LeftHandOn { get; private set; }

    /// <summary>The thumb jobs, for a gun at (p, q): which hand, where its wrist goes to put the thumb on the part, and how the
    /// hand is turned. Magazine catch: the right thumb turns in onto the button and presses it (the hand shifts round the grip,
    /// the support hand holds the gun meanwhile). Safety: the right thumb on its shelf pushes it down (off) or up from under it
    /// (on). Hammer: the support thumb comes up over the back of the gun onto the spur and rides it (back to cock; held back,
    /// trigger, then let down to decock). Slide stop: the support thumb rides up onto its pad and presses it down.</summary>
    Vector3 ThumbWrist(AstronautController body, Vector3 p, Quaternion q, out bool right, out Vector3 tf, out Vector3 tt)
    {
        Vector3 f = q * Vector3.forward, u = q * Vector3.up, r = q * Vector3.right;
        Vector3 W(Vector3 local) => p + q * local;
        float T = ActT;
        switch (act)
        {
            case Act.MagDrop:
            {
                right = true;
                tf = (f * 0.93f - u * 0.3f - r * 0.12f).normalized; tt = (f * 0.35f - r * 0.9f - u * 0.25f).normalized;
                bool press = T > MagDropAt - 0.03f && T < MagDropAt + 0.12f;
                return body.WristForThumbTip(true, W(M1911Model.CatchPos + new Vector3(press ? -0.0025f : -0.0065f, 0, 0)), tf, tt);
            }
            case Act.Safety:
            {
                right = true;
                tf = (f * 0.93f - u * 0.3f - r * 0.12f).normalized; tt = (f * 0.7f + u * 0.4f - r * 0.6f).normalized;
                float ang = safety != null ? safety.localEulerAngles.x : 0;
                return body.WristForThumbTip(true, W(M1911Model.SafetyPivot + Quaternion.Euler(ang, 0, 0) * new Vector3(-0.0045f, 0, 0.02f)) + u * (Safe ? 0.004f : -0.004f), tf, tt);
            }
            case Act.Cock: case Act.Decock:
            {
                right = false;
                tf = (r * 0.8f + f * 0.2f - u * 0.5f).normalized; tt = (-f * 0.6f + u * 0.7f - r * 0.2f).normalized;
                return body.WristForThumbTip(false, W(M1911Model.HammerPivot + Quaternion.Euler(hammerAngle, 0, 0) * new Vector3(0, 0.026f, -0.012f)), tf, tt);
            }
            case Act.SlideStop:
            {
                right = false;
                tf = (f * 0.45f - u * 0.6f + r * 0.55f).normalized; tt = (f * 0.8f + u * 0.35f - r * 0.2f).normalized;
                float ang = stopLever != null ? stopLever.localEulerAngles.x : 0;
                return body.WristForThumbTip(false, W(M1911Model.StopPivot + Quaternion.Euler(ang, 0, 0) * new Vector3(-0.0042f, 0.006f, -0.028f)), tf, tt);
            }
            default: right = true; tf = f; tt = u; return p;
        }
    }

    /// <summary>A hand that leaves its place on the grip (a, its directions) to put its thumb on a part (b), by weight x.</summary>
    static void ThumbOn(ref HandTarget h, Vector3 a, Vector3 af, Vector3 at, Vector3 b, Vector3 bf, Vector3 bt, float x, float gripA, float gripB)
    {
        float e = Ease(x);
        h.position = Vector3.Lerp(a, b, e);
        var q = Quaternion.Slerp(Quaternion.LookRotation(af, at), Quaternion.LookRotation(bf, bt), e);
        h.fingers = q * Vector3.forward; h.thumb = q * Vector3.up; h.grip = Mathf.Lerp(gripA, gripB, e);
    }

    /// <summary>A hand going from one place and turn to another (an arc through <paramref name="bulge"/>), turning on the way.</summary>
    static void Move(ref HandTarget h, Vector3 a, Vector3 af, Vector3 at, Vector3 b, Vector3 bf, Vector3 bt, float x, Vector3 bulge)
    {
        h.position = Arc(a, b, x, bulge);
        var q = Quaternion.Slerp(Quaternion.LookRotation(af, at), Quaternion.LookRotation(bf, bt), Ease(x));
        h.fingers = q * Vector3.forward; h.thumb = q * Vector3.up;
    }

    // overhand rack: the support hand over the top of the slide at its rear serrations (palm down on it, fingers down the
    // right side, heel of the hand on the left, thumb pointing back), clamps it and pulls it back (push-pull, see ComputePose);
    // let go at the back, the hand opens and springs up off the slide on its way back to the grip
    Vector3 SlideWrist(AstronautController body, Vector3 p, Quaternion q, out Vector3 fingers, out Vector3 thumb)
    {
        Vector3 f = q * Vector3.forward, u = q * Vector3.up, r = q * Vector3.right;
        fingers = (r * 0.75f - u * 0.6f + f * 0.1f).normalized; thumb = (-f * 0.85f - u * 0.4f).normalized;
        return body.WristForGrip(false, p + q * new Vector3(0.002f, M1911Model.SlideTop + 0.004f, M1911Model.SlideRear + 0.016f - HandS), fingers, thumb);
    }
    /// <summary>Where the hand holds the slide: let go, it doesn't fly forward with it.</summary>
    float HandS { get { if (handOnSlide || releaseAt < 0) handS = slideS; return handS; } }
    float handS;

    void SlideHand(AstronautController body, ref HandTarget left, Vector3 support, Vector3 lf, Vector3 lt)
    {
        Vector3 u = gunRot * Vector3.up, r = gunRot * Vector3.right;
        Vector3 onSlide = SlideWrist(body, gunPos, gunRot, out var fingers, out var thumb);
        Vector3 lift = u * 0.05f - r * 0.02f;
        if (releaseAt < 0)
        {
            Move(ref left, support, lf, lt, onSlide, fingers, thumb, Seg(ActT, 0, Reach), lift);
            left.grip = handOnSlide ? 0.8f : Mathf.Lerp(0.85f, 0.3f, Seg(ActT, 0, Reach));
        }
        else
        {
            float x = Seg(Time.time - releaseAt, 0, HandBack);
            Move(ref left, onSlide, fingers, thumb, support, lf, lt, x, lift);
            left.grip = Mathf.Lerp(0.2f, 0.85f, x);
        }
    }

    // press check, the 1911 pinch: the support hand under the dust cover, palm up, thumb back into the front of the trigger
    // guard, the fingers curled up round the front of the slide by the bushing: squeezing draws the slide back 10 mm (the
    // fingers go with it), and nothing of the hand is over the port
    Vector3 PinchWrist(AstronautController body, Vector3 p, Quaternion q, out Vector3 fingers, out Vector3 thumb)
    {
        Vector3 f = q * Vector3.forward, u = q * Vector3.up, r = q * Vector3.right;
        fingers = (f * 0.85f + u * 0.45f).normalized; thumb = (-r * 0.7f - f * 0.45f).normalized;
        return body.WristForGrip(false, p + q * new Vector3(-0.004f, 0.008f, 0.075f - HandS * 0.8f), fingers, thumb);
    }

    void PinchHand(AstronautController body, ref HandTarget left, Vector3 support, Vector3 lf, Vector3 lt)
    {
        Vector3 u = gunRot * Vector3.up, r = gunRot * Vector3.right;
        Vector3 at = PinchWrist(body, gunPos, gunRot, out var fingers, out var thumb);
        float x = releaseAt < 0 ? Seg(ActT, 0, Reach) : 1 - Seg(Time.time - releaseAt, 0, HandBack);
        Move(ref left, support, lf, lt, at, fingers, thumb, x, -u * 0.04f - r * 0.02f);
        left.grip = Mathf.Lerp(0.85f, handOnSlide ? 0.8f : 0.55f, x);
    }

    // the support hand fetches a magazine from the pouch on the belt (front left) and pushes it into the well: it reaches down
    // over the pouch (fingers down, palm to the body) and draws the magazine up by its top, turns it upright on the way
    // (the hand under it, index side along its front), puts it in the well and drives it home with the heel of the palm on the
    // floorplate, then wraps straight back round the grip
    void MagHand(AstronautController body, ref HandTarget left, Vector3 support, Vector3 lf, Vector3 lt)
    {
        float t = ActT;
        Quaternion B = body.transform.rotation;
        Vector3 bU = B * Vector3.up, bR = B * Vector3.right, bF = B * Vector3.forward;
        Vector3 pouch = body.Look.position + B * new Vector3(-0.13f, -0.6f, 0.1f);
        Quaternion pouchRot = B * Quaternion.Euler(-8, 0, 0);
        Quaternion seatRot = gunRot * M1911Model.MagSeatRot;
        Vector3 seat = GunToWorld(M1911Model.MagSeat);
        Vector3 below = seat - seatRot * Vector3.up * MagUnder + seatRot * Vector3.forward * 0.006f;
        Vector3 outward = -bR * 0.06f + bF * 0.06f;
        // the hand on the magazine, in the magazine's frame: from above by its top (at the pouch), and from under it
        // (carrying and inserting): grip point, fingers, thumb
        Vector3 Hold(Vector3 magTop, Quaternion magRot, float upright, out Vector3 fingers, out Vector3 thumb)
        {
            var qa = Quaternion.LookRotation(-bU, bR);                                      // fingers down, palm to the body
            var qm = Quaternion.LookRotation(Vector3.Slerp(bF, -bU, 0.3f), bU);            // halfway: fingers forward
            var qb = Quaternion.LookRotation(magRot * Vector3.up, -(magRot * Vector3.forward));   // under it, fingers up its side
            var qh = upright < 0.5f ? Quaternion.Slerp(qa, qm, Ease(upright * 2)) : Quaternion.Slerp(qm, qb, Ease(upright * 2 - 1));
            fingers = qh * Vector3.forward; thumb = qh * Vector3.up;
            Vector3 gp = magTop + magRot * Vector3.Lerp(new Vector3(0, -0.028f, 0.002f), new Vector3(-0.004f, -0.075f, -0.004f), Ease(upright));
            return body.WristForGrip(false, gp, fingers, thumb);
        }
        path.Clear();
        if (t < MGrab)
        {
            Vector3 pw = Hold(pouch, pouchRot, 0, out var pf, out var pt);
            var at = new GunMath.Pose(pw, pf, pt);
            path.Add(0, new GunMath.Pose(support, lf, lt), 0.85f, true);
            path.Add(MToPouch, at, 0.3f, true);
            path.Add(MGrab, at, 0.75f, true);
            path.At(t, out left.grip).To(ref left);
            if (t < MToPouch) left.position += outward * GunMath.Hump(GunMath.MinJerk(t / MToPouch));
            if (t < MGrab - 0.04f) return;
            handMagShown = true; handMagPos = pouch; handMagRot = pouchRot;
            return;
        }
        Vector3 magPos = seat; Quaternion magRot = seatRot;
        if (t >= MSeated)
        {
            // home: the hand stays on the floorplate a moment, then wraps back round the grip
            var plate = Plate(out var hf, out var ht);
            Move(ref left, plate, hf, ht, support, lf, lt, Seg(t, MSlap, MBack), -(gunRot * Vector3.right) * 0.025f);
            left.grip = Mathf.Lerp(0.45f, 0.85f, Seg(t, MSlap, MBack));
            return;
        }
        // the magazine's way: up out of the pouch, swung out and round upright, through under the well and in, without a stop;
        // the hand under it turns so that the heel of the palm drives the floorplate the last bit home
        path.Add(MGrab, new GunMath.Pose(pouch, pouchRot), 0, true);
        path.Add(MGrab + MagViaT, new GunMath.Pose(Vector3.Lerp(pouch, below, 0.4f) + B * MagVia, Quaternion.Slerp(pouchRot, seatRot, 0.45f)), 0.5f, false);
        path.Add(MUnder, new GunMath.Pose(below, seatRot), 1, false);
        path.Add(MSeated, new GunMath.Pose(seat, seatRot), 1, true);
        var mp = path.At(t, out _);
        magPos = mp.p; magRot = mp.q;
        float upr = GunMath.MinJerk(Seg(t, MGrab, MGrab + MagTurn)), home = GunMath.MinJerk(Seg(t, MUnder - 0.05f, MSeated - 0.01f));
        // (the hand on the floorplate: fingers forward round the front strap)
        Vector3 Plate(out Vector3 hf, out Vector3 ht)
        {
            Quaternion mr = magRot;
            hf = (mr * Vector3.forward * 0.9f + mr * Vector3.up * 0.3f).normalized; ht = -(mr * Vector3.right);
            return body.WristForGrip(false, magPos - mr * Vector3.up * (M1911Model.MagLength + 0.022f) + mr * Vector3.forward * 0.05f, hf, ht);
        }
        left.position = Hold(magPos, magRot, upr, out var mf, out var mt);
        if (home > 0)
        {
            var on = Plate(out var hf, out var ht);
            left.position = Vector3.Lerp(left.position, on, home);
            var hq = Quaternion.Slerp(Quaternion.LookRotation(mf, mt), Quaternion.LookRotation(hf, ht), home);
            mf = hq * Vector3.forward; mt = hq * Vector3.up;
        }
        left.fingers = mf; left.thumb = mt; left.grip = Mathf.Lerp(0.75f, 0.45f, home);
        handMagShown = true; handMagPos = magPos; handMagRot = magRot;
    }

    static float MagUnder = 0.05f; static Vector3 MagVia = new Vector3(0, 0, 0.06f); static float MagViaT = 0.19f, MagTurn = 0.5f;     // under the well, and the swing out on the way there (m; s)
    bool handMagShown;
    Vector3 handMagPos; Quaternion handMagRot;

    public override void PoseWorld(AstronautController body)
    {
        if (model == null) return;
        model.transform.SetPositionAndRotation(gunPos, gunRot);
        if (handMag != null)
        {
            if (handMag.activeSelf != handMagShown) handMag.SetActive(handMagShown);
            if (handMagShown) handMag.transform.SetPositionAndRotation(handMagPos, handMagRot);
        }
    }

    // ------------------------------------------------------------------ HUD

    static Texture2D icon;
    public override Texture2D Icon => icon != null ? icon : icon = MakeIcon((u, v) =>
    {
        // side view, muzzle right: slide, barrel bushing, the grip leaning back, the trigger guard
        bool slideB = u > 0.2f && u < 0.86f && v > 0.62f && v < 0.76f;
        bool frame = u > 0.26f && u < 0.84f && v > 0.56f && v < 0.63f;
        float gy = v - 0.56f, gx = u - 0.26f + gy * 0.32f;
        bool grip = gy < 0 && gy > -0.4f && gx > 0.0f && gx < 0.2f;
        bool stocks = grip && gx > 0.03f && gx < 0.17f && gy < -0.04f && gy > -0.34f;
        bool guard = (new Vector2(u - 0.52f, v - 0.53f)).magnitude is float d && d > 0.06f && d < 0.085f && v < 0.56f && u > 0.45f;
        bool hammerB = u > 0.15f && u < 0.22f && v > 0.7f && v < 0.8f;
        if (stocks) return new Color(0.42f, 0.22f, 0.1f);
        if (slideB || frame || grip || guard || hammerB) return new Color(0.36f, 0.38f, 0.36f);
        return Color.clear;
    });

    public override string Status
    {
        get
        {
            var sb = new System.Text.StringBuilder("M1911A1  ");
            string Chip(string s, string col) => $"<color={col}>{s}</color>  ";
            if (Safe) sb.Append(Chip("SAFE", "#7ad16a"));
            sb.Append(HammerCocked ? Chip("COCKED", "#ffad2e") : Chip("HAMMER DOWN", "#7a9499"));
            if (SlideLocked) sb.Append(Chip("SLIDE LOCKED", "#ff6050"));
            else if (!InBattery && !handOnSlide) sb.Append(Chip("OUT OF BATTERY", "#ff6050"));
            if (!MagIn) sb.Append(Chip("NO MAG", "#ff6050"));
            if (act == Act.Check && handOnSlide && slideS > CheckPull * 0.6f)
                sb.Append(Chamber == Round.Live ? Chip("CHAMBER: ROUND", "#ffd27a") : Chip("CHAMBER: EMPTY", "#ff6050"));
            if (Time.time - flashAt < 1.2f) sb.Append($"<color=#ff6050>{flash}</color>   ");
            else sb.Append("  ").Append(Hint());
            return sb.ToString();
        }
    }

    string Hint()
    {
        if (act == Act.Rack && handOnSlide) return "<color=#ffad2e>LET GO OF [R]   [F] HOLD IT OPEN   [Q] DROP MAG</color>";
        if (Safe) return "[G] SAFETY OFF   [I] PRESS CHECK   [RMB] AIM";
        if (SlideLocked) return MagIn ? (MagRounds > 0 ? "[F] SLIDE STOP   [R] RACK" : "[Q] DROP MAG") : "[Z] NEW MAGAZINE";
        return "[LMB] FIRE  [RMB] AIM  [R] SLIDE  [Q] MAG OUT  [Z] MAG IN  [F] STOP  [G] SAFE  [H] HAMMER  [I] CHECK";
    }

    // ------------------------------------------------------------------ multiplayer

    /// <summary>bits 0-7 rounds / cases thrown out (mod 256), 8 magazine in, 9 slide stop up, 10 hammer cocked, 11 safe,
    /// 12-15 slide position (sixteenths of the stroke) while a hand holds it or it is locked, 16 hand on the slide,
    /// 17 magazine has rounds, 18 a round in the chamber. Another player's copy (no owner) shows the parts and, when the count
    /// rises, kicks the slide (a shot: no hand on it) and throws the brass; the magazine falling when bit 8 drops.</summary>
    public override int NetState
    {
        get
        {
            int q = Mathf.Clamp(Mathf.RoundToInt(slideS / M1911Model.Stroke * 15f), 0, 15);
            return (Ejected & 0xFF) | (MagIn ? 1 << 8 : 0) | (SlideStopUp ? 1 << 9 : 0) | (HammerCocked ? 1 << 10 : 0) | (Safe ? 1 << 11 : 0)
                   | ((handOnSlide || SlideLocked) ? q << 12 : 0) | (handOnSlide ? 1 << 16 : 0) | (MagRounds > 0 ? 1 << 17 : 0)
                   | (Chamber != Round.None ? 1 << 18 : 0);
        }
        set
        {
            if (Owner != null) return;
            bool magIn = (value & (1 << 8)) != 0, hand = (value & (1 << 16)) != 0;
            if (MagIn && !magIn && model != null) SpawnFallingMag((value & (1 << 17)) != 0 ? 3 : 0, Vector3.zero);
            MagIn = magIn;
            MagRounds = (value & (1 << 17)) != 0 ? MagCapacity : 0;
            SlideStopUp = (value & (1 << 9)) != 0;
            HammerCocked = (value & (1 << 10)) != 0;
            Safe = (value & (1 << 11)) != 0;
            Chamber = (value & (1 << 18)) != 0 ? Round.Live : Round.None;
            float sq = ((value >> 12) & 0xF) / 15f * M1911Model.Stroke;
            handOnSlide = hand;
            if (hand) handTargetS = sq;
            else if (SlideStopUp && sq > 0) { slideS = M1911Model.LockBack; slideV = 0; }
            int count = value & 0xFF;
            if (netEjected < 0) { netEjected = count; return; }
            int d = (count - netEjected) & 0xFF;
            netEjected = count;
            if (d > 0 && d <= 3 && model != null)
            {
                for (int i = 0; i < d; i++) EjectRound(false);
                if (!hand) { slideV = SlideKick; lastShotAt = Time.time; }
            }
        }
    }
    int netEjected = -1;
}
