using UnityEngine;
using static SimAudio;

/// <summary>
/// The arm's sound (part Arm): one <see cref="StepperSound"/> at each axis, from its <see cref="StepperDrive"/>.
/// Sits on the ArmController; sources are (re)made when a link is replaced (FIX ARM).
/// Plus the gripper in the soil (<see cref="SoilScrapeSound"/>), made the first time the soil gives way under it.
/// </summary>
public class ArmSound : MonoBehaviour
{
    ArmController arm;
    readonly StepperSound[] axes = new StepperSound[ArmController.NUM_CMD];
    ArmInSoil inSoil;
    SoilScrapeSound scrape;
    /// <summary>The gripper's soil sound (null until it first went into soil that gave way), e.g. for a test's log.</summary>
    public SoilScrapeSound Scrape => scrape;

    public void Init(ArmController a) => arm = a;

    public void Step(float dt)
    {
        if (arm == null) return;
        for (int i = 0; i < axes.Length; i++)
        {
            var d = arm.Drive(i);
            if (d == null || d.outputs.Count == 0 || d.outputs[0].body == null) continue;
            var body = d.outputs[0].body;
            if (axes[i] == null || axes[i].Body != body)
            {
                if (axes[i] != null) Destroy(axes[i].gameObject);
                axes[i] = SoundEmitter.Create<StepperSound>(body.transform, body.transform.TransformPoint(body.anchorPosition), "Sound (" + d.name + ")");
                axes[i].Init(body, s => s.holdingTorque > 1f);
                AddRelays();
            }
            axes[i].Step(d, dt);
        }
        Soil(dt);
    }

    /// <summary>What the soil took from the gripper's parts as it gave way (<see cref="SoilPush.ShearPower"/>, <see cref="SoilPush.PressPower"/>).</summary>
    void Soil(float dt)
    {
        if (inSoil == null && !TryGetComponent(out inSoil)) return;
        var parts = inSoil.Parts;
        float shear = 0, press = 0, rate = 0, speed = 0, w = 0;
        GroundSpec g = null; Vector3 at = Vector3.zero; Transform frame = null;
        for (int i = 0; i < parts.Count; i++)       // (by index: foreach over the interface would allocate)
        {
            var p = parts[i]; var push = p.push;
            if (p.name == "link_6" && p.frame != null) frame = p.frame;     // the hand: hangs there (a finger can break off)
            if (push == null) continue;
            float s = push.ShearPower, d = push.PressPower;
            if (s + d <= 0) continue;
            var r = p.held;
            if (r.ground != null) g = r.ground;
            float v = Mathf.Sqrt(r.velocity.x * r.velocity.x + r.velocity.z * r.velocity.z);
            shear += s; press += d; speed += v * s;
            // grains the part's front passes, a second: width x speed / grain size²
            if (r.ground != null && r.ground.grainSize > 0) rate += Mathf.Max(r.width, 0.005f) * v / (r.ground.grainSize * r.ground.grainSize);
            at += push.Point * (s + d); w += s + d;
            if (frame == null) frame = p.frame;
        }
        if (scrape == null)
        {
            if (w <= 0 || frame == null) return;
            scrape = SoundEmitter.Create<SoilScrapeSound>(frame, at / w, "Sound (gripper in soil)");
            scrape.Init();
        }
        if (w > 0) scrape.transform.position = at / w;
        scrape.Step(shear, press, shear > 0 ? speed / shear : 0, rate, g, dt);
    }

    /// <summary>Every link (also new ones after FIX ARM) reports its collisions to <see cref="Hit"/>.</summary>
    void AddRelays()
    {
        foreach (var b in arm.GetComponentsInChildren<ArticulationBody>())
            if (b.GetComponent<ArmHitRelay>() == null) b.gameObject.AddComponent<ArmHitRelay>().owner = this;
    }

    /// <summary>A link hit something: J² / 2m of the impulse rings the link, heard at the nearest axis.</summary>
    internal void Hit(Collision c, ArticulationBody body)
    {
        if (body == null) return;
        float J = c.impulse.magnitude, m = Mathf.Max(body.mass, 0.05f);
        float e = J * J / (2 * m) * StepperSound.HitEfficiency;
        if (e < 1e-9f) return;
        Nearest(c.contactCount > 0 ? c.GetContact(0).point : body.worldCenterOfMass)?.LinkHit(Mathf.Min(e, 0.05f));
    }

    StepperSound Nearest(Vector3 p)
    {
        StepperSound best = null; float bd = float.MaxValue;
        foreach (var a in axes) if (a != null) { float dd = (a.transform.position - p).sqrMagnitude; if (dd < bd) { bd = dd; best = a; } }
        return best;
    }

    /// <summary>A link broke off: a crash at the nearest axis.</summary>
    public void Broke(ArmBreakage.Link l)
    {
        var best = Nearest(l.body != null ? l.body.worldCenterOfMass : transform.position);
        if (best != null) best.Crash(l.body != null ? l.body.mass : 1f);
    }
}

/// <summary>
/// One arm stepper + gearbox (<see cref="StepperMotorSpec"/> Acoustics):
///   - step whine at the full-step rate (motor speed / step angle) and its harmonics (detent torque), and at the electrical
///     frequency (a quarter of it) and 2x (phase current offset and the two phases' mismatch, which microstepping does not
///     remove): power = stepNoise x torque ripple x speed, ripple shrinking with microstepping. The finer the microstepping, the
///     more of what is left sits at the low electrical lines. The step clock is a crystal: these lines are steady, no wobble;
///   - each full step also jerks the rotor and rings the motor case (a pulse train through the case's modes, NEMA 23 lower
///     than NEMA 17): the buzz that makes a stepper sound mechanical rather than like pure tones;
///   - gear mesh whine per stage, power = gearNoise x (load loss + churning);
///   - lost steps: each pole slip releases the stepper's energy barrier (2 x torque / rotor teeth) and rings the case. Stalled,
///     the field keeps turning, so it slips at a steady rate (field speed / one pole): a rough, regular grind, not random clicks;
///   - link collisions (<see cref="ArmSound.Hit"/>), a crash when a link breaks off.
/// </summary>
public class StepperSound : SoundEmitter
{
    public const float SlipEfficiency = 5e-5f, CrashEfficiency = 1e-2f, HitEfficiency = 1e-3f;
    const int MaxStages = 4;
    ProcSynth.Tone[] step = new ProcSynth.Tone[6], gear = new ProcSynth.Tone[6 * MaxStages];
    ProcSynth.Ring buzz, knock, crash, link;
    long lastLost = -1;
    float slipRateLp, lastHit = -1;

    public ArticulationBody Body { get; private set; }
    public float LastWatts { get; private set; }

    /// <param name="big">which specs are the big frame size (NEMA 23: the case rings lower)</param>
    public void Init(ArticulationBody b, System.Func<StepperMotorSpec, bool> big = null)
    {
        Body = b;
        int a = (int)Part.Arm;
        for (int i = 0; i < step.Length; i++) { step[i] = synth.AddTone(a); step[i].jitter = 0; step[i].flutter = 0.02f; }
        for (int i = 0; i < gear.Length; i++) { gear[i] = synth.AddTone(a); gear[i].jitter = 0.001f; gear[i].flutter = 0.04f; }
        bigFrame = big;
        // case modes, set per frame size on the first step (estimates: a NEMA 17 can rings around 1.4 kHz, a NEMA 23 ~0.95)
        buzz = synth.AddRing(a, 1400, 0.003f, 1, 3600, 0.0015f, 0.5f, 760, 0.004f, 0.5f);
        buzz.pulseJitter = 0.03f;
        knock = synth.AddRing(a, 1100, 0.006f, 1, 2900, 0.003f, 0.5f, 600, 0.008f, 0.6f);
        knock.pulseJitter = 0.2f;
        link = synth.AddRing(a, 380, 0.03f, 1, 1150, 0.015f, 0.6f, 2700, 0.006f, 0.35f);
        crash = synth.AddRing(a, 160, 0.25f, 1, 610, 0.15f, 0.7f, 1700, 0.08f, 0.5f, 3900, 0.04f, 0.3f);
    }

    System.Func<StepperMotorSpec, bool> bigFrame;
    StepperMotorSpec modesFor;

    void SetCaseModes(StepperMotorSpec s)
    {
        float k = bigFrame != null && bigFrame(s) ? 0.68f : 1f;
        float[] bf = { 1400, 3600, 760 }, kf = { 1100, 2900, 600 };
        for (int i = 0; i < 3; i++) { buzz.freq[i] = bf[i] * k; knock.freq[i] = kf[i] * k; }
        modesFor = s;
    }

    public void Step(StepperDrive d, float dt)
    {
        var s = d.spec;
        if (s == null) { synth.Silence(); return; }
        if (s != modesFor) SetCaseModes(s);
        float G = Mathf.Max(s.gearRatio, 1f), eff = Mathf.Max(s.gearEfficiency, 0.05f);
        float wOut = Mathf.Abs((float)d.fieldVel), wM = wOut * G;
        float stepsPerSec = wM / (Mathf.Max(s.stepAngle, 0.1f) * Mathf.Deg2Rad);
        float Tm = d.powered ? d.available / (G * eff) : 0;   // torque at the motor shaft now
        float ripple = 0.05f + 0.5f / Mathf.Max(s.microsteps, 1);
        float W = d.powered ? Finite(s.stepNoise * ripple * Tm * wM) : 0;
        // share of the ripple at the electrical lines: none in full-step drive, ~half at 16 microsteps
        float elec = Mathf.Clamp01(Mathf.Log(Mathf.Max(s.microsteps, 1), 2) / 8f);
        float fe = stepsPerSec / 4, Wd = W * (1 - elec), We = W * elec;
        Set(step[0], stepsPerSec, Wd * 0.35f); Set(step[1], 2 * stepsPerSec, Wd * 0.15f); Set(step[2], 3 * stepsPerSec, Wd * 0.06f);
        Set(step[3], 4 * stepsPerSec, Wd * 0.04f); Set(step[4], 2 * fe, We * 0.6f); Set(step[5], fe, We * 0.4f);
        Pulse(buzz, stepsPerSec, Wd * 0.4f);

        float Pg = Mathf.Abs(d.torque) * wOut * (1f / eff - 1f) + 0.03f * Tm * wM;
        float Wg = Finite(s.gearNoise * Pg);
        GearTones(gear, wM, G, s.gearStages > 0 ? Mathf.Min(s.gearStages, MaxStages) : Mathf.Min(GearStages(G), MaxStages), 12, 3, Wg);

        // lost steps: 4 full steps per pole slip (the remainder carries over to the next step)
        if (lastLost < 0) lastLost = d.lostSteps;
        long slips = (d.lostSteps - lastLost) / 4;
        lastLost += slips * 4;
        slipRateLp += (slips / dt - slipRateLp) * Mathf.Clamp01(dt / 0.05f);
        float barrier = 2f * s.holdingTorque * (d.powered ? Mathf.Max(s.runCurrent, 0.1f) : 0) / (90f / Mathf.Max(s.stepAngle, 0.1f));
        float Wslip = slipRateLp > 2f ? barrier * SlipEfficiency * slipRateLp : 0;
        Pulse(knock, slipRateLp > 2f ? slipRateLp : 0, Wslip);
        LastWatts = W + Wg + Wslip;
    }

    public void LinkHit(float joules)
    {
        if (Time.time - lastHit < 0.03f) return;   // one knock per contact, not the solver's re-contacts
        lastHit = Time.time;
        link.HitEnergy(joules);
    }

    public void Crash(float mass) => crash.HitEnergy(Mathf.Min(0.5f * mass * 2f * 2f, 20f) * CrashEfficiency);
}

/// <summary>
/// The gripper going through soil (part Arm): power = the ground's acoustic efficiency x what the soil takes as it gives way
/// (<see cref="SoilPush"/>: its force at the limit x how far its point is carried along; the elastic give below the limit is silent):
///   - shear (fingers dragged sideways, the scrape): <see cref="GroundSpec.slipNoise"/>, as for a tyre slipping on the same ground: fine soil
///     hisses (band noise, a little higher the faster it goes); on coarse ground (crust, gravel, talus) part of it is grains and stones hit by
///     the finger, a hard contact: they ring at their own pitch (<see cref="WheelSound.GrainHz"/>), clicks that blur into noise over ~600 a second;
///   - pressing in or pulling out (compaction): <see cref="GroundSpec.rollingNoise"/>, a dull low crunch.
/// Silent when nothing gives way (held still, in the air). Smoothed over 20 ms: the soil gives way in single physics steps.
/// </summary>
public class SoilScrapeSound : SoundEmitter
{
    ProcSynth.Band hiss, crunch;
    ProcSynth.Ring grains;
    float shearLp, pressLp, rateLp, clickHz = -1;
    GroundSpec ground;
    /// <summary>Last step: soil power (W) taken by shear / pressing, and the sound power (W) made of them.</summary>
    public float ShearW, PressW, LastWatts;

    public void Init()
    {
        int a = (int)Part.Arm;
        hiss = synth.AddBand(a, 1000, 0.6f); hiss.modDepth = 0.35f; hiss.modRate = 14;
        crunch = synth.AddBand(a, 450, 0.7f); crunch.modDepth = 0.3f; crunch.modRate = 9;
        grains = synth.AddRing(a, 3000, 0.004f, 1, 5500, 0.0025f, 0.6f, 1650, 0.006f, 0.4f);
    }

    /// <param name="shear">W taken by the soil sideways</param><param name="press">W pressing in / pulling out</param>
    /// <param name="speed">m/s, how fast the parts go through it</param><param name="rate">grains passed a second</param>
    public void Step(float shear, float press, float speed, float rate, GroundSpec g, float dt)
    {
        float k = Mathf.Clamp01(dt / 0.02f);
        shearLp += (Finite(shear) - shearLp) * k; pressLp += (Finite(press) - pressLp) * k; rateLp += (Finite(rate) - rateLp) * k;
        if (shearLp < 1e-3f) shearLp = 0;
        if (pressLp < 1e-3f) pressLp = 0;
        ShearW = shearLp; PressW = pressLp;
        if (g != null) ground = g;      // (none this step: the one it was in)
        g = ground;
        if (shearLp + pressLp <= 0 || g == null) { hiss.rms = crunch.rms = 0; grains.rate = 0; grains.grainAmp = 0; LastWatts = 0; return; }
        float d = g.grainSize, Ws = Finite(g.slipNoise * shearLp), Wp = Finite(g.rollingNoise * pressLp);
        bool coarse = d >= 0.001f;
        float f = WheelSound.GrainHz(coarse ? d : 0.003f);
        if (Mathf.Abs(f - clickHz) > 0.05f * f) { WheelSound.SetGrainModes(grains, f); clickHz = f; }
        // share heard as separate hits: none in sand, all of it for stones; above ~600 a second they blur into the hiss
        float hits = coarse ? Mathf.Clamp01((d - 0.001f) / 0.011f) * (1 - WheelSound.Blur(rateLp)) : 0;
        Grains(grains, rateLp, Ws * hits);
        float fs = Mathf.Clamp(700f + 4000f * speed, 700f, 1400f);
        Set(hiss, fs, Ws * (1 - hits)); hiss.lowpass = fs * 1.5f;
        Set(crunch, 450f, Wp); crunch.lowpass = 700f;
        LastWatts = Ws + Wp;
    }
}

/// <summary>Sends an arm link's collisions to its <see cref="ArmSound"/>.</summary>
public class ArmHitRelay : MonoBehaviour
{
    internal ArmSound owner;
    ArticulationBody body;
    void Awake() => body = GetComponent<ArticulationBody>();
    void OnCollisionEnter(Collision c) { if (owner != null) owner.Hit(c, body); }
}
