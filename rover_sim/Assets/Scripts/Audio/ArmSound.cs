using UnityEngine;
using static SimAudio;

/// <summary>
/// The arm's sound (part Arm): one <see cref="StepperSound"/> at each axis, from its <see cref="StepperDrive"/>.
/// Sits on the ArmController; sources are (re)made when a link is replaced (FIX ARM).
/// </summary>
public class ArmSound : MonoBehaviour
{
    ArmController arm;
    readonly StepperSound[] axes = new StepperSound[ArmController.NUM_CMD];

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
                axes[i].Init(body);
            }
            axes[i].Step(d, dt);
        }
    }

    /// <summary>A link broke off: a crash at the nearest axis.</summary>
    public void Broke(ArmBreakage.Link l)
    {
        StepperSound best = null; float bd = float.MaxValue;
        Vector3 p = l.body != null ? l.body.worldCenterOfMass : transform.position;
        foreach (var a in axes) if (a != null) { float dd = (a.transform.position - p).sqrMagnitude; if (dd < bd) { bd = dd; best = a; } }
        if (best != null) best.Crash(l.body != null ? l.body.mass : 1f);
    }
}

/// <summary>
/// One arm stepper + gearbox (<see cref="StepperMotorSpec"/> Acoustics):
///   - step whine at the full-step rate (motor speed / step angle) and its harmonics (detent torque), and at the electrical
///     frequency (a quarter of it) and 2x (phase current offset and the two phases' mismatch, which microstepping does not
///     remove): power = stepNoise x torque ripple x speed, ripple shrinking with microstepping. The finer the microstepping, the
///     more of what is left sits at the low electrical lines;
///   - gear mesh whine per stage, power = gearNoise x (load loss + churning);
///   - lost steps: each pole slip releases the stepper's energy barrier (2 x torque / rotor teeth) as a knock; a stalled
///     axis buzzes because it slips many times a second;
///   - a crash when a link breaks off.
/// </summary>
public class StepperSound : SoundEmitter
{
    public const float SlipEfficiency = 2e-4f, CrashEfficiency = 1e-2f;
    const int MaxStages = 4;
    ProcSynth.Tone[] step = new ProcSynth.Tone[6], gear = new ProcSynth.Tone[6 * MaxStages];
    ProcSynth.Ring knock, crash;
    long lastLost = -1;

    public ArticulationBody Body { get; private set; }
    public float LastWatts { get; private set; }

    public void Init(ArticulationBody b)
    {
        Body = b;
        int a = (int)Part.Arm;
        for (int i = 0; i < step.Length; i++) { step[i] = synth.AddTone(a); step[i].jitter = 0.001f; step[i].flutter = 0.08f; }
        for (int i = 0; i < gear.Length; i++) { gear[i] = synth.AddTone(a); gear[i].jitter = 0.003f; gear[i].flutter = 0.12f; }
        knock = synth.AddRing(a, 220, 0.03f, 1, 780, 0.02f, 0.6f, 2100, 0.01f, 0.4f);
        crash = synth.AddRing(a, 160, 0.25f, 1, 610, 0.15f, 0.7f, 1700, 0.08f, 0.5f, 3900, 0.04f, 0.3f);
    }

    public void Step(StepperDrive d, float dt)
    {
        var s = d.spec;
        if (s == null) { synth.Silence(); return; }
        float G = Mathf.Max(s.gearRatio, 1f), eff = Mathf.Max(s.gearEfficiency, 0.05f);
        float wOut = Mathf.Abs((float)d.fieldVel), wM = wOut * G;
        float stepsPerSec = wM / (Mathf.Max(s.stepAngle, 0.1f) * Mathf.Deg2Rad);
        float Tm = d.powered ? d.available / (G * eff) : 0;   // torque at the motor shaft now
        float ripple = 0.05f + 0.5f / Mathf.Max(s.microsteps, 1);
        float W = d.powered ? Finite(s.stepNoise * ripple * Tm * wM) : 0;
        // share of the ripple at the electrical lines: none in full-step drive, ~half at 16 microsteps
        float elec = Mathf.Clamp01(Mathf.Log(Mathf.Max(s.microsteps, 1), 2) / 8f);
        float fe = stepsPerSec / 4, Wd = W * (1 - elec), We = W * elec;
        Set(step[0], stepsPerSec, Wd * 0.55f); Set(step[1], 2 * stepsPerSec, Wd * 0.25f); Set(step[2], 3 * stepsPerSec, Wd * 0.1f);
        Set(step[3], 4 * stepsPerSec, Wd * 0.1f); Set(step[4], 2 * fe, We * 0.6f); Set(step[5], fe, We * 0.4f);

        float Pg = Mathf.Abs(d.torque) * wOut * (1f / eff - 1f) + 0.03f * Tm * wM;
        float Wg = Finite(s.gearNoise * Pg);
        GearTones(gear, wM, G, s.gearStages > 0 ? Mathf.Min(s.gearStages, MaxStages) : Mathf.Min(GearStages(G), MaxStages), 12, 3, Wg);

        // lost steps: 4 full steps per pole slip
        if (lastLost < 0) lastLost = d.lostSteps;
        long slips = (d.lostSteps - lastLost) / 4;
        lastLost = d.lostSteps;
        float eSlip = 0;
        if (slips > 0)
        {
            float barrier = 2f * s.holdingTorque * (d.powered ? Mathf.Max(s.runCurrent, 0.1f) : 0) / (90f / Mathf.Max(s.stepAngle, 0.1f));
            eSlip = barrier * SlipEfficiency;
            for (int i = 0; i < Mathf.Min(slips, 8); i++) knock.HitEnergy(eSlip, i * dt / Mathf.Min(slips, 8));
        }
        LastWatts = W + Wg + eSlip * slips / dt;
    }

    public void Crash(float mass) => crash.HitEnergy(Mathf.Min(0.5f * mass * 2f * 2f, 20f) * CrashEfficiency);
}
