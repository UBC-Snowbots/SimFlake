using System.Collections.Generic;
using SimFlake.Audio;
using UnityEngine;
using static SimAudio;

/// <summary>
/// The rover's frame, at its centre of mass: what makes it sound (recipes in <see cref="FrameVoices"/>):
///   - links hitting something outside the rover: energy J^2 / 2m of the collision, short contact on rock, long on soil;
///   - the frame dragging over rock or dirt: friction power of the contacts;
///   - a rocker or bogie running into its stop: energy 1/2 I dw^2 of the speed it lost;
///   - what the wheels' impacts pass on through the suspension;
///   - four loose parts lifted off their seats by the frame's own acceleration (over 10 ms windows: step to step the contacts buzz).
/// Parts that come off (<see cref="ChassisBreakage.Broke"/>) get a <see cref="DebrisSound"/> of their own.
/// </summary>
public class StructureSound : SoundSource
{
    FrameVoices voices;
    ArticulationBody root;
    readonly List<ArticulationBody> joints = new List<ArticulationBody>();
    readonly List<float> lastVel = new List<float>();
    readonly List<WheelSound> wheels = new List<WheelSound>();
    readonly Vector3[] hist = new Vector3[5]; int samples;
    float drag, dragSpeed, mass;

    /// <summary>W of sound in the last step, for the log.</summary>
    public float LastWatts { get; private set; }

    static int made;

    public void Init(ArticulationBody rootBody)
    {
        root = rootBody;
        foreach (var b in root.GetComponentsInChildren<ArticulationBody>())
        {
            if (b.gameObject.layer == ArmController.ArmLayer) continue;   // the arm has its own sounds
            mass += b.mass;
            if (b.GetComponent<DriveWheel>() != null) continue;
            b.gameObject.AddComponent<StructureHitRelay>().owner = this;
            if (!b.isRoot && b.jointType == ArticulationJointType.RevoluteJoint && b.twistLock == ArticulationDofLock.LimitedMotion) { joints.Add(b); lastVel.Add(0); }
        }
        voices = new FrameVoices(synth, mass, ++made);
    }

    internal void Mount(WheelSound w) { if (!wheels.Contains(w)) wheels.Add(w); w.Mount(this); }

    bool Settled { get { foreach (var w in wheels) if (w != null && w.isActiveAndEnabled) return w.Awake01 > 0; return true; } }

    /// <summary>A wheel of this rover took a hit: <paramref name="soundJoules"/> of its own sound, dv at the hub.</summary>
    internal void WheelHit(float soundJoules, float tc, float dv, float wheelMass)
    {
        float reaches = dv * Mathf.Min(1, 4 * wheelMass / Mathf.Max(mass, 1));
        voices.Shock(soundJoules, tc, reaches); WheelSound.Tracer?.WriteLine($"S 0 {F(Time.fixedTime)} {F(soundJoules * 1e6f)} {F(tc)} {F(reaches)}");
    }

    /// <summary>What a collider's surface does to a blow: rock and slabs answer hard, soil gives.</summary>
    internal static bool Soft(Collider c)
    {
        if (c == null) return false;
        var g = GroundSpecTable.Lookup(c.sharedMaterial);
        return c is TerrainCollider ? g == null || g.deformable || g.grainSize > 0 : g != null && g.deformable;
    }

    bool Outside(Collision c) => root != null && c.collider != null && !c.collider.transform.IsChildOf(root.transform.root) && c.collider.GetComponentInParent<DriveWheel>() == null;

    internal void Hit(Collision c, ArticulationBody body)
    {
        if (voices == null || !Outside(c) || !Settled) return;
        float j = c.impulse.magnitude, m = Mathf.Max(body != null ? body.mass : 5f, 0.5f), v = Mathf.Max(c.relativeVelocity.magnitude, 0.05f); bool soft = Soft(c.collider);
        // aluminium on rock ~1 ms, on soil ~7 ms; longer when slow (Hertz: v^-1/5)
        voices.Hit(j * j / (2 * m) * (soft ? 0.3f : 1), (soft ? 0.007f : 0.0011f) * Mathf.Pow(v, -0.2f));
    }

    internal void Drag(Collision c)
    {
        if (voices == null || !Outside(c)) return;
        float v = c.relativeVelocity.magnitude; if (v < 0.02f) return;
        drag += 0.5f * c.impulse.magnitude / Time.fixedDeltaTime * v * (Soft(c.collider) ? 0.35f : 1f); dragSpeed = Mathf.Max(dragSpeed, v);
    }

    static string F(float v) => v.ToString("0.#####", System.Globalization.CultureInfo.InvariantCulture);
    float dragLp;

    void FixedUpdate()
    {
        if (root == null || voices == null) return;
        float dt = Time.fixedDeltaTime; bool on = Settled;
        for (int i = 0; i < joints.Count; i++)
        {
            var b = joints[i]; if (b == null || b.jointPosition.dofCount == 0) continue;
            float q = b.jointPosition[0] * Mathf.Rad2Deg, w = b.jointVelocity[0], w0 = lastVel[i]; var d = b.xDrive; lastVel[i] = w;
            bool into = (q < d.lowerLimit + 0.5f && w0 < -0.2f) || (q > d.upperLimit - 0.5f && w0 > 0.2f);
            // half its speed gone at the stop: 1/2 I dw^2, I of the link about its joint ~ m (0.1 m)^2, metal on metal
            if (into && on && Mathf.Abs(w) < 0.5f * Mathf.Abs(w0)) voices.Hit(0.5f * b.mass * 0.01f * (w0 - w) * (w0 - w) * 3f, 0.0009f);
        }
        // from positions (ArticulationBody velocities read high), over 10 ms windows
        Vector3 p = root.worldCenterOfMass;
        if (samples > 0 && (p - 2 * hist[(samples - 1) % 5] + hist[(samples > 1 ? samples - 2 : samples - 1) % 5]).sqrMagnitude > 49f * dt * dt) samples = 0;   // put somewhere else (see WheelSound.Hub)
        hist[samples % 5] = p; samples++;
        float up = 0;
        if (samples >= 5 && on) up = Vector3.Dot(hist[(samples - 1) % 5] - 2 * hist[(samples - 3) % 5] + hist[(samples - 5) % 5], root.transform.up) / (4 * dt * dt);
        dragLp += ((on ? drag : 0) - dragLp) * Mathf.Clamp01(dt / 0.03f); if (dragLp < 1e-4f) dragLp = 0;
        float roll = 0; foreach (var w in wheels) if (w != null && w.isActiveAndEnabled) roll += w.SoundWatts[(int)Part.Tyres];
        if (WheelSound.Tracer != null) { var r = root.transform.right; WheelSound.Tracer.WriteLine($"F 0 {F(Time.fixedTime)} {F(p.x)} {F(p.y)} {F(p.z)} {F(r.x)} {F(r.y)} {F(r.z)} {F(up)} {F(dragLp)} {F(dragSpeed)} {F(mass)}"); }
        voices.Step(up, dragLp, dragSpeed, roll, dt);
        drag = dragSpeed = 0;
        LastWatts = voices.Joules / dt;
    }

    // ---------------------------------------------------------------- coming off

    internal static void Broke(ChassisBreakage rover, ChassisBreakage.Joint j)
    {
        if (j.body == null) return;
        var d = DebrisSound.On(j.body, j.part != ChassisBreakage.Part.Wheel);
        // what the part held when it let go: bent by ~3 deg, pulled by ~2 mm (estimates)
        d.Break(0.5f * (j.MomentLimit * 0.05f + j.ForceLimit * 0.002f));
        var s = rover.GetComponentInChildren<StructureSound>();
        if (s != null && s.voices != null) s.voices.Hit(0.15f * (j.MomentLimit * 0.05f + j.ForceLimit * 0.002f), 0.0008f, 0.001f);
    }
}

/// <summary>Forwards a rover link's collisions to its <see cref="StructureSound"/>.</summary>
public class StructureHitRelay : MonoBehaviour
{
    internal StructureSound owner;
    ArticulationBody body;
    void Awake() => body = GetComponent<ArticulationBody>();
    void OnCollisionEnter(Collision c) { if (owner != null) owner.Hit(c, body); }
    void OnCollisionStay(Collision c) { if (owner != null) owner.Drag(c); }
}

/// <summary>A part that came off the rover: the break, then every knock on the ground until it lies still. Gone again when it is repaired.</summary>
public class DebrisSound : SoundSource
{
    DebrisVoices voices; ArticulationBody body; float quiet; DebrisHitRelay relay;

    internal static DebrisSound On(ArticulationBody b, bool tube)
    {
        var old = b.GetComponentInChildren<DebrisSound>(true); if (old != null && old.transform.parent == b.transform) { old.gameObject.SetActive(true); old.Listen(); return old; }
        float m = 0; foreach (var x in b.GetComponentsInChildren<ArticulationBody>()) m += x.mass;
        var d = Create<DebrisSound>(b.transform, b.worldCenterOfMass, "Sound (came off)");
        d.body = b; d.voices = new DebrisVoices(d.synth, m, tube, b.GetInstanceID()); d.Listen();
        return d;
    }

    void Listen() { if (relay == null) relay = body.gameObject.AddComponent<DebrisHitRelay>(); relay.owner = this; }
    internal void Break(float joules) { voices.Break(joules); quiet = Time.fixedTime + 0.05f; }

    internal void Hit(Collision c)
    {
        if (Time.fixedTime < quiet || !isActiveAndEnabled) return;
        float j = c.impulse.magnitude, v = c.relativeVelocity.magnitude, e = j * j / (2 * Mathf.Max(body.mass, 0.1f));
        if (v < 0.08f || e < 1e-4f) return;
        quiet = Time.fixedTime + 0.02f; voices.Hit(e, !StructureSound.Soft(c.collider), v);
    }

    void FixedUpdate()
    {
        if (body != null && body.transform.parent == null) return;
        if (relay != null) Destroy(relay);             // back on the rover
        gameObject.SetActive(false);
    }
}

/// <summary>Collisions of a part that came off.</summary>
public class DebrisHitRelay : MonoBehaviour
{
    internal DebrisSound owner;
    void OnCollisionEnter(Collision c) { if (owner != null) owner.Hit(c); }
}
