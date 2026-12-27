using SimFlake.Audio;
using UnityEngine;
using static SimAudio;

/// <summary>
/// The arm's sound (part Arm): one <see cref="StepperSound"/> at each axis, from its <see cref="StepperDrive"/>. Sits on the ArmController; sources are (re)made
/// when a link is replaced (FIX ARM). Links hitting things (<see cref="ArmHitRelay"/>) and breaking off ring at the nearest axis; the gripper's rubber pads thump and
/// squeak; the gripper in the soil: <see cref="SoilScrapeSound"/>, made the first time the soil gives way under it.
/// </summary>
public class ArmSound : MonoBehaviour
{
    ArmController arm;
    readonly StepperSound[] axes = new StepperSound[ArmController.NUM_CMD];
    ArmInSoil inSoil;
    SoilScrapeSound scrape;
    PadSound pads; float padW, padV, padSmooth; Vector3 padAt;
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
                axes[i] = SoundSource.Create<StepperSound>(body.transform, body.transform.TransformPoint(body.anchorPosition), "Sound (" + d.name + ")");
                axes[i].Init(body, i);
                AddRelays();
            }
            axes[i].Step(d, dt);
        }
        Soil(dt);
        if (padW > 0 && pads == null) { var on = Nearest(padAt); if (on != null) pads = SoundSource.Create<PadSound>(on.transform.parent, padAt, "Sound (gripper pads)"); }
        if (pads != null) { if (padW > 0) pads.transform.position = padAt; pads.Step(padW, padV, padSmooth, dt); }
        padW = padV = 0;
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
            scrape = SoundSource.Create<SoilScrapeSound>(frame, at / w, "Sound (gripper in soil)");
        }
        if (w > 0) scrape.transform.position = at / w;
        scrape.Step(shear, press, shear > 0 ? speed / shear : 0, rate, g, dt);
    }

    /// <summary>Every link (also new ones after FIX ARM) reports its collisions here.</summary>
    void AddRelays()
    {
        foreach (var b in arm.GetComponentsInChildren<ArticulationBody>())
            if (b.GetComponent<ArmHitRelay>() == null) b.gameObject.AddComponent<ArmHitRelay>().owner = this;
    }

    /// <summary>A link hit something at <paramref name="speed"/>, with impulse <paramref name="J"/>: heard at the nearest axis.</summary>
    internal void Hit(Collision c, ArticulationBody body, ContactPoint at, float J, float speed)
    {
        // the arm behind the link pushes too, and its joints give: at most four times the link's own energy counts (estimate)
        float m = Mathf.Max(body.mass, 0.05f), e = Mathf.Min(J * J / (2 * m), 2 * m * speed * speed);
        if (e < 1e-4f) return;
        var mine = Surfaces.Of(at.thisCollider, at.point, out _); if (mine != Stuff.Rubber) mine = Stuff.Aluminium;
        var on = Surfaces.Of(c.collider, at.point, out float grain);
        Nearest(at.point)?.LinkHit(e, m, speed, mine, on, grain);
    }

    /// <summary>A pad slides on something: friction power (W) and speed (m/s) this step.</summary>
    internal void Slip(Collision c, Vector3 at, float watts, float speed)
    {
        padW += watts; padV = Mathf.Max(padV, speed); padAt = at;
        var on = Surfaces.Of(c.collider, at, out _);
        padSmooth = StruckVoices.Loose(on) || on == Stuff.Foam || on == Stuff.Fabric ? 0 : on == Stuff.Concrete || on == Stuff.Rock || on == Stuff.Wood ? 0.3f : 1;
    }

    StepperSound Nearest(Vector3 p)
    {
        StepperSound best = null; float bd = float.MaxValue;
        foreach (var a in axes) if (a != null) { float dd = (a.transform.position - p).sqrMagnitude; if (dd < bd) { bd = dd; best = a; } }
        return best;
    }

    /// <summary>A link broke off: its bracket and gearbox let go with a crack, then the loose parts rattle.</summary>
    public void Broke(ArmBreakage.Link l)
    {
        var best = Nearest(l.body != null ? l.body.worldCenterOfMass : transform.position);
        if (best != null) best.Crash(l.body != null ? l.body.mass : 1f);
    }
}

/// <summary>
/// One arm stepper with its gearbox (<see cref="StepperVoices"/>: what a stepper does). The powers, from the drive's state (<see cref="StepperMotorSpec"/> Acoustics):
///   - torque ripple: stepNoise x ripple x torque x speed, the ripple shrinking with microstepping;
///   - gears: gearNoise x (load loss + churning);
///   - lost steps: each pole slip releases the stepper's energy barrier (2 x torque / rotor teeth). The field keeps turning, so they come at a steady rate;
///   - the load reversing: the gear train crosses its play and lands on the other flank.
/// Only a NEMA 23 (over 1 N m) and a 17 differ in the case; every axis has its own link length and its own scatter of modes.
/// </summary>
public class StepperSound : SoundSource
{
    public const float SlipEfficiency = 5e-5f, KnockEfficiency = 1e-5f;
    /// <summary>Length (m) of what each motor is bolted to (the arm's URDF, rounded): base, shoulder, elbow, forearm roll, wrist, wrist roll, gripper.</summary>
    static readonly float[] LinkM = { 0.12f, 0.36f, 0.45f, 0.12f, 0.10f, 0.08f, 0.09f };
    StepperVoices v; ImpactVoices hit; StepperMotorSpec made; int axis;
    long lastLost = -1; float slipRate, lastHit = -1, lastKnock = -1, flank, still;

    public ArticulationBody Body { get; private set; }
    public float LastWatts { get; private set; }

    public void Init(ArticulationBody b, int index) { Body = b; axis = index; }

    public void Step(StepperDrive d, float dt)
    {
        var s = d.spec;
        if (s == null) { synth.Silence(); return; }
        float G = Mathf.Max(s.gearRatio, 1f), eff = Mathf.Max(s.gearEfficiency, 0.05f);
        if (made == null) { made = s; v = new StepperVoices(synth, (int)Part.Arm, axis + 1, s.holdingTorque > 1f, s.holdingTorque, G, s.gearStages > 0 ? s.gearStages : GearStages(G), LinkM[Mathf.Clamp(axis, 0, LinkM.Length - 1)]); }
        float wOut = Mathf.Abs((float)d.fieldVel), wM = wOut * G;
        float Tm = d.powered ? d.available / (G * eff) : 0;   // torque at the motor shaft now
        float ripple = 0.05f + 0.5f / Mathf.Max(s.microsteps, 1);
        float W = d.powered ? Finite(s.stepNoise * ripple * Tm * wM) : 0;
        float elec = Mathf.Clamp01(Mathf.Log(Mathf.Max(s.microsteps, 1), 2) / 8f);      // share at the electrical lines: none in full steps, half at 16 microsteps
        float Wg = Finite(s.gearNoise * (Mathf.Abs(d.torque) * wOut * (1f / eff - 1f) + 0.03f * Tm * wM));

        // lost steps: 4 full steps per pole slip (the remainder carries over to the next step)
        if (lastLost < 0) lastLost = d.lostSteps;
        long slips = (d.lostSteps - lastLost) / 4;
        lastLost += slips * 4;
        slipRate += (slips / dt - slipRate) * Mathf.Clamp01(dt / 0.05f);
        if (slipRate < 0.5f) slipRate = 0;
        float barrier = 2f * s.holdingTorque * (d.powered ? Mathf.Max(s.runCurrent, 0.1f) : 0) / (90f / Mathf.Max(s.stepAngle, 0.1f));
        float Wslip = barrier * SlipEfficiency * slipRate;
        // (the voices count full steps of 1.8 degrees)
        v.Run(wM / (2 * Mathf.PI) * (1.8f / Mathf.Max(s.stepAngle, 0.1f)), W, elec, Wg, slipRate, Wslip, d.powered, dt);
        LastWatts = W + Wg + (slipRate > 2 ? Wslip : 0);

        // crossing the play: only a real reversal while it turns, not the contact chattering
        float side = Mathf.Sign(d.torque), load = Mathf.Abs(d.torque);
        still = side == flank || load < 0.02f * d.available ? 0 : still + dt;
        if (still > 0.03f)
        {
            if (flank != 0 && wOut > 0.01f && Time.time - lastKnock > 0.15f) { lastKnock = Time.time; v.Knock(Mathf.Min(load * 0.0035f, 0.2f) * KnockEfficiency, 0.0002f); }      // over ~0.2 degrees of play
            flank = side; still = 0;
        }
    }

    ImpactVoices Link() => hit ?? (hit = LinkVoices());
    ImpactVoices LinkVoices() { var t = Things.ArmLink; var i = new ImpactVoices(synth, (int)Part.Arm, t.eff, Ring.Own(t.modes, axis, 0.08f)) { radius = t.radius }; i.Clutter(t.clutter, 2.5f, t.eff * 0.15f); return i; }

    public void LinkHit(float joules, float mass, float speed, Stuff mine, Stuff on, float grain)
    {
        if (Time.time - lastHit < 0.03f) return;   // one knock per contact, not the solver's re-contacts
        lastHit = Time.time;
        Link().Hit(0, Mathf.Min(joules, 20), mass, speed, mine, on, grain);
    }

    /// <summary>About 2 m/s of the link's mass let go at once (estimate): metal tearing, then what is left of it rattling.</summary>
    public void Crash(float mass)
    {
        float e = Mathf.Min(2f * mass, 10f); var h = Link();
        h.Hit(0, e, mass, 3, Stuff.Steel, Stuff.Aluminium);
        h.Hit(0, e * 0.3f, mass, 2, Stuff.Aluminium, Stuff.Plastic, 0, 0.035f + 0.02f * Random.value);
        h.Hit(0, e * 0.12f, mass, 1, Stuff.Aluminium, Stuff.Plastic, 0, 0.09f + 0.04f * Random.value);
    }
}

/// <summary>
/// The gripper going through soil (part Arm): power = the ground's acoustic efficiency x what the soil takes as it gives way (<see cref="SoilPush"/>: its force at the limit
/// x how far its point is carried along; the elastic give below the limit is silent): shear (<see cref="GroundSpec.slipNoise"/>) and pressing in or
/// pulling out (<see cref="GroundSpec.rollingNoise"/>), heard as <see cref="SoilScrapeVoices"/>. Silent when nothing gives way (held still, in the air). Smoothed over 20 ms:
/// the soil gives way in single physics steps.
/// </summary>
public class SoilScrapeSound : SoundSource
{
    SoilScrapeVoices v; float shearLp, pressLp, rateLp; GroundSpec ground;
    /// <summary>Last step: soil power (W) taken by shear / pressing, and the sound power (W) made of them.</summary>
    public float ShearW, PressW, LastWatts;

    /// <param name="shear">W taken by the soil sideways</param><param name="press">W pressing in / pulling out</param>
    /// <param name="speed">m/s, how fast the parts go through it</param><param name="rate">grains passed a second</param>
    public void Step(float shear, float press, float speed, float rate, GroundSpec g, float dt)
    {
        if (v == null) v = new SoilScrapeVoices(synth, (int)Part.Arm);
        float k = Mathf.Clamp01(dt / 0.02f);
        shearLp += (Finite(shear) - shearLp) * k; pressLp += (Finite(press) - pressLp) * k; rateLp += (Finite(rate) - rateLp) * k;
        if (shearLp < 1e-3f) shearLp = 0;
        if (pressLp < 1e-3f) pressLp = 0;
        ShearW = shearLp; PressW = pressLp;
        if (g != null) ground = g;      // (none this step: the one it was in)
        if (shearLp + pressLp <= 0 || ground == null) { v.Run(0, 0, 0, 0, 0); LastWatts = 0; return; }
        float Ws = Finite(ground.slipNoise * shearLp), Wp = Finite(ground.rollingNoise * pressLp);
        v.Run(Ws, Wp, speed, Mathf.Max(rateLp, 30), ground.grainSize);
        LastWatts = Ws + Wp;
    }
}

/// <summary>The gripper's rubber pads slipping on what they hold (<see cref="SqueakVoices"/>).</summary>
public class PadSound : SoundSource
{
    SqueakVoices v; float w;
    public void Step(float watts, float speed, float smooth, float dt)
    {
        if (v == null) v = new SqueakVoices(synth, (int)Part.Arm);
        w += (Mathf.Min(watts, 20) - w) * Mathf.Clamp01(dt / 0.015f);
        if (watts <= 0 && w < 1e-3f) w = 0;
        v.Run(w, speed, smooth, dt);
    }
}

/// <summary>Sends an arm link's collisions to its <see cref="ArmSound"/>: knocks (the impulse jumps) and, for the rubber pads, slipping.</summary>
public class ArmHitRelay : MonoBehaviour
{
    internal ArmSound owner;
    ArticulationBody body; float last, lastT; Vector3 slip;
    void Awake() => body = GetComponent<ArticulationBody>();
    void OnCollisionEnter(Collision c) => Touch(c);
    void OnCollisionStay(Collision c) => Touch(c);

    void Touch(Collision c)
    {
        if (owner == null || body == null || c.contactCount == 0) return;
        float J = c.impulse.magnitude, dt = Time.fixedDeltaTime, prev = Time.fixedTime - lastT > 1.5f * dt ? 0 : last;
        last = J; lastT = Time.fixedTime;
        if (J < 1e-4f) return;
        var p = c.GetContact(0);
        // a knock: it came in at more than 2 cm/s, with over three times what holding the link takes and twice the step before
        float speed = Mathf.Abs(Vector3.Dot(c.relativeVelocity, p.normal));
        if (speed > 0.02f && J > 3 * Mathf.Max(body.mass, 0.05f) * 9.81f * dt && J > 2 * prev) { owner.Hit(c, body, p, J, speed); return; }
        var pm = p.thisCollider != null ? p.thisCollider.sharedMaterial : null;
        if (pm == null || Surfaces.Of(p.thisCollider, p.point, out _) != Stuff.Rubber) return;
        Vector3 v = body.GetPointVelocity(p.point);
        if (c.rigidbody != null) v -= c.rigidbody.GetPointVelocity(p.point); else if (c.articulationBody != null) v -= c.articulationBody.GetPointVelocity(p.point);
        // over 50 ms: a firm grip shivers without going anywhere
        v -= Vector3.Dot(v, p.normal) * p.normal; slip = prev == 0 ? Vector3.zero : slip + (v - slip) * Mathf.Clamp01(dt / 0.05f);
        float vt = Mathf.Min(v.magnitude, slip.magnitude);
        if (vt > 0.002f) owner.Slip(c, p.point, 0.8f * J / dt * vt, vt);
    }
}
