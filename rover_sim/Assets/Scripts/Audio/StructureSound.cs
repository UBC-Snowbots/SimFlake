using System.Collections.Generic;
using UnityEngine;
using static SimAudio;

/// <summary>
/// The rover's frame, at its centre of mass (part Impacts):
///   - body hits: any non-wheel link colliding with something outside the rover (rocks, the ground, a wall). Energy
///     = J² / 2m from the collision impulse J and the link mass; <see cref="HitEfficiency"/> of it rings the frame
///     (aluminium tube and panels: a few low modes with long decays);
///   - suspension stops: a rocker or bogie joint running into its limit; energy = ½ I Δω² from the joint speed it lost;
///   - rattle: when the frame accelerates up or down by more than ~0.8 g, loose parts (cables, panels, fasteners) lift
///     off and land again: random clicks at a rate and energy that grow with the excess acceleration.
/// </summary>
public class StructureSound : SoundEmitter
{
    public const float HitEfficiency = 1e-3f;
    public const float RattleEfficiency = 5e-3f;   // light parts on metal radiate well
    const float LooseMass = 0.02f;                 // kg per loose part (estimate)

    ProcSynth.Ring frame, knock, rattle;
    ArticulationBody root;
    readonly List<ArticulationBody> joints = new List<ArticulationBody>();
    readonly List<float> lastVel = new List<float>();
    readonly Vector3[] hist = new Vector3[5]; int samples;
    float energy;   // J of sound in the last step, for the log

    public float LastWatts { get; private set; }

    public void Init(ArticulationBody rootBody)
    {
        root = rootBody;
        int im = (int)Part.Impacts;
        frame = synth.AddRing(im, 170, 0.12f, 1, 520, 0.08f, 0.6f, 1450, 0.04f, 0.4f, 3100, 0.02f, 0.25f);
        knock = synth.AddRing(im, 240, 0.04f, 1, 900, 0.02f, 0.5f, 2600, 0.008f, 0.3f);
        // cable bundles, panels, fasteners on aluminium: dull clatter, not the ticks of 2-4 kHz it had
        rattle = synth.AddRing(im, 1100, 0.012f, 1, 2400, 0.006f, 0.5f, 520, 0.02f, 0.5f);
        foreach (var b in root.GetComponentsInChildren<ArticulationBody>())
        {
            if (b.GetComponent<DriveWheel>() != null) continue;
            if (b.gameObject.layer == ArmController.ArmLayer) continue;   // the arm has its own sounds
            b.gameObject.AddComponent<StructureHitRelay>().owner = this;
            if (!b.isRoot && b.jointType == ArticulationJointType.RevoluteJoint && b.twistLock == ArticulationDofLock.LimitedMotion)
            {
                joints.Add(b); lastVel.Add(0);
            }
        }
        samples = 0;
    }

    internal void Hit(Collision c, ArticulationBody body)
    {
        if (c.collider != null && root != null && c.collider.transform.IsChildOf(root.transform.root)) return;   // own parts
        if (c.collider != null && c.collider.GetComponentInParent<DriveWheel>() != null) return;
        float j = c.impulse.magnitude, m = Mathf.Max(body != null ? body.mass : 5f, 0.5f);
        float e = j * j / (2 * m) * HitEfficiency;
        if (e < 1e-9f) return;
        frame.HitEnergy(Mathf.Min(e, 0.5f));
        energy += e;
    }

    void FixedUpdate()
    {
        if (root == null) return;
        float dt = Time.fixedDeltaTime;
        energy = 0;
        // suspension: a joint at its limit that suddenly lost its speed towards it
        for (int i = 0; i < joints.Count; i++)
        {
            var b = joints[i];
            if (b == null || b.jointPosition.dofCount == 0) continue;
            float q = b.jointPosition[0] * Mathf.Rad2Deg, w = b.jointVelocity[0], w0 = lastVel[i];
            var d = b.xDrive;
            bool atLow = q < d.lowerLimit + 0.5f, atHigh = q > d.upperLimit - 0.5f;
            bool into = (atLow && w0 < -0.2f) || (atHigh && w0 > 0.2f);
            if (into && Mathf.Abs(w) < 0.5f * Mathf.Abs(w0))
            {
                // ½ I Δω², I of the link about its joint ~ m (0.1 m)²
                float I = b.mass * 0.01f, dw = w0 - w;
                float e = 0.5f * I * dw * dw * HitEfficiency * 3f;
                knock.HitEnergy(Mathf.Min(e, 0.2f));
                energy += e;
            }
            lastVel[i] = w;
        }
        // rattle from the frame's vertical acceleration (from positions: ArticulationBody velocities read high)
        // over 10 ms windows, like the wheel impacts: step to step the contacts buzz at 100 Hz with several g that the
        // frame's own compliance would not pass on (that buzz rattled the frame non-stop on rough ground)
        Vector3 p = root.worldCenterOfMass;
        if (samples > 0 && (p - hist[(samples - 1) % 5]).sqrMagnitude > 0.25f) samples = 0;   // teleport
        hist[samples % 5] = p; samples++;
        Vector3 a = Vector3.zero;
        if (samples >= 5)
        {
            Vector3 h0 = hist[(samples - 5) % 5], h2 = hist[(samples - 3) % 5], h4 = hist[(samples - 1) % 5];
            a = ((h4 - h2) - (h2 - h0)) / (4 * dt * dt);
        }
        float excess = samples >= 5 ? Mathf.Max(0, Mathf.Abs(Vector3.Dot(a, root.transform.up)) - 0.8f * 9.81f) : 0;
        if (excess > 0)
        {
            float rate = Mathf.Min(40f * excess / 9.81f, 300f);
            float lift = excess * 0.01f;   // m/s a loose part gains while it is off its seat (~10 ms)
            float eClick = 0.5f * LooseMass * lift * lift * RattleEfficiency;
            Grains(rattle, rate, eClick * rate);
            energy += eClick * rate * dt;
        }
        else rattle.rate = 0;
        LastWatts = energy / dt;
    }
}

/// <summary>Forwards a rover link's collisions to its <see cref="StructureSound"/>.</summary>
public class StructureHitRelay : MonoBehaviour
{
    internal StructureSound owner;
    ArticulationBody body;
    void Awake() => body = GetComponent<ArticulationBody>();
    void OnCollisionEnter(Collision c) { if (owner != null) owner.Hit(c, body); }
}
