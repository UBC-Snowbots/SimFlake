using System;
using UnityEngine;

/// <summary>
/// One key: keycap + stem as a Rigidbody on a ConfigurableJoint to the keyboard (slides along the switch axis only, stops
/// at the top and at <see cref="KeySwitchSpec.totalTravel"/>), pushed back up by the switch's force curve every physics step.
/// Anything that touches the keycap (a gripper, a finger from <see cref="PropPoke"/>, a dropped object) presses it through
/// physics. Events, from the travel and the jacket state:
///   - Click / UpClick (click-jacket snapping down / dragged back up), BottomOut / TopOut (stem on the housing);
///   - the electrical contact (<see cref="Down"/>): closes at the actuation point, opens above the reset point.
/// Created by <see cref="KeyboardProp"/>; don't add by hand.
/// </summary>
[DefaultExecutionOrder(-10)]
public class KeyboardKey : MonoBehaviour, IPressable
{
    public enum SwitchEvent { Click, UpClick, BottomOut, TopOut }
    /// <summary>Any key, any keyboard: (key, event, mechanical energy in J). The sound model listens to this.</summary>
    public static event Action<KeyboardKey, SwitchEvent, float> Events;
    /// <summary>Keys alive in the scene (for menus).</summary>
    public static int Count { get; private set; }
    void OnEnable() => Count++;
    void OnDisable() => Count--;

    public KeyboardProp Board { get; private set; }
    public KeyDef Def { get; private set; }
    public KeySwitchSpec Spec => Board.switchSpec;
    public Rigidbody Body { get; private set; }

    /// <summary>Travel now (mm down from the top).</summary>
    public float TravelMm { get; private set; }
    /// <summary>Speed (mm/s, + = going down).</summary>
    public float SpeedMm { get; private set; }
    /// <summary>Switch force on the keycap now (N, + = pushing it back up).</summary>
    public float SpringN { get; private set; }
    /// <summary>Electrical contact closed (the key is "down").</summary>
    public bool Down { get; private set; }
    /// <summary>Click jacket is below the leaf (clicked).</summary>
    public bool Snapped { get; private set; }
    public string PressName => Def.id;

    Transform frame;          // the plate frame: +y = up out of the switch
    Vector3 restLocal;        // keycap origin at the top of travel, in the plate frame
    float keyMass, pressForce, fingerMass, pusherMass, pusherSpeed, lastSpeed, lastX, lastPress;
    bool pressing, atBottom, atTop = true;

    // KEEP: shooting a keyboard makes it freak out and rebuild itself, a happy accident the team wants kept (claude/props.md,
    // "Shotgun bug"). The mass, projection, maxDepenetrationVelocity and limit settings below probably cause it: shoot one after changing them.
    internal void Init(KeyboardProp board, KeyDef def, Transform plateFrame, Vector3 rest, Rigidbody boardBody, Collider[] boardColliders)
    {
        Board = board; Def = def; frame = plateFrame; restLocal = rest;
        keyMass = Spec.KeyMassKg(def.w);
        Body = gameObject.AddComponent<Rigidbody>();
        Body.mass = keyMass;
        Body.useGravity = true;
        Body.interpolation = RigidbodyInterpolation.None;
        Body.collisionDetectionMode = CollisionDetectionMode.Discrete;
        Body.maxDepenetrationVelocity = 0.05f;
        Body.solverIterations = 12;
        Body.solverVelocityIterations = 4;
        Body.drag = 0; Body.angularDrag = 0;
        Body.centerOfMass = new Vector3(0, 0.004f, 0);
        Body.inertiaTensor = Vector3.one * 1e-7f;   // rotation is locked by the joint; a tiny tensor keeps it out of the solver's way

        var j = gameObject.AddComponent<ConfigurableJoint>();
        j.autoConfigureConnectedAnchor = false;
        j.connectedBody = boardBody;
        j.axis = Vector3.right; j.secondaryAxis = Vector3.up;   // joint y = the switch axis
        j.xMotion = ConfigurableJointMotion.Locked; j.zMotion = ConfigurableJointMotion.Locked;
        j.yMotion = ConfigurableJointMotion.Limited;
        j.angularXMotion = j.angularYMotion = j.angularZMotion = ConfigurableJointMotion.Locked;
        float half = Spec.totalTravel * 0.0005f;
        // contact distance = half the travel: both stops are always in the solver, so a fast key can't run through one in a step
        j.linearLimit = new SoftJointLimit { limit = half, bounciness = 0, contactDistance = half * 0.98f };
        // the limit is symmetric about the anchor: put the anchor at mid-travel
        Vector3 midWorld = frame.TransformPoint(rest + Vector3.down * half);
        j.anchor = Vector3.zero;
        j.connectedAnchor = boardBody != null ? boardBody.transform.InverseTransformPoint(midWorld) : midWorld;
        j.projectionMode = JointProjectionMode.PositionAndRotation;
        j.projectionDistance = 0.0002f; j.projectionAngle = 0.5f;
        j.enablePreprocessing = false;

        var col = GetComponent<Collider>();
        if (col != null) foreach (var bc in boardColliders) if (bc != null) Physics.IgnoreCollision(col, bc);
    }

    public void Press(float forceN, float fingerMassKg)
    {
        pressing = true;
        pressForce = Mathf.Max(0, forceN);
        fingerMass = Mathf.Max(0, fingerMassKg);
    }

    public void ReleasePress() { pressing = false; pressForce = 0; fingerMass = 0; }
    int stillSteps;

    void OnCollisionStay(Collision c)
    {
        // what's pushing the key (for the bottom-out impact): the touching body's mass, up to a contact patch's worth
        float m = c.rigidbody != null ? c.rigidbody.mass : c.articulationBody != null ? c.articulationBody.mass : 0;
        if (m <= 0) return;
        Vector3 up = frame.up;
        Vector3 vOther = c.rigidbody != null ? c.rigidbody.GetPointVelocity(transform.position) : c.articulationBody.velocity;
        float down = -Vector3.Dot(vOther, up);
        if (down <= 0) return;
        pusherMass = Mathf.Max(pusherMass, Mathf.Min(m, Spec.maxPusherMass));
        pusherSpeed = Mathf.Max(pusherSpeed, down);
    }

    void FixedUpdate()
    {
        if (Board == null || Body == null || PropJoints.Rest(Body, ref stillSteps, pressing)) return;
        var spec = Spec;
        Vector3 up = frame.up;
        Vector3 local = frame.InverseTransformPoint(Body.position);
        float x = Mathf.Clamp((restLocal.y - local.y) * 1000f, -0.5f, spec.totalTravel + 0.5f);
        Vector3 boardV = Board.Body != null ? Board.Body.GetPointVelocity(Body.position) : Vector3.zero;
        float v = -Vector3.Dot(Body.velocity - boardV, up) * 1000f;
        TravelMm = x; SpeedMm = v;

        // jacket and contact state
        if (spec.kind == KeySwitchSpec.Kind.Clicky)
        {
            if (!Snapped && x >= spec.peakTravel) { Snapped = true; Fire(SwitchEvent.Click, spec.ClickEnergy()); }
            else if (Snapped && x <= spec.jacketReset) { Snapped = false; Fire(SwitchEvent.UpClick, spec.ClickEnergy() * spec.upClickFraction); }
        }
        else Snapped = x >= spec.peakTravel;
        if (!Down && x >= spec.actuation) { Down = true; Board.KeyChanged(this, true); }
        else if (Down && x < spec.resetPoint) { Down = false; Board.KeyChanged(this, false); }

        // hitting the ends of travel. A fast key crosses its whole travel within one 5 ms step (a released key returns at ~1 m/s),
        // so the impact energy is the energy balance from the last step: its kinetic energy then plus the work of the forces
        // (switch, finger, gravity, friction) over the rest of the way. The joint stop has already zeroed the speed.
        bool bottom = x >= spec.totalTravel - 0.03f, top = x <= 0.03f;
        float mass = keyMass + (pressing ? fingerMass : 0);
        float gUp = Vector3.Dot(Physics.gravity, up);
        if (bottom && !atBottom)
        {
            float vs = Mathf.Max(lastSpeed, 0) * 0.001f;
            float e = 0.5f * mass * vs * vs + Work(lastX, spec.totalTravel, lastPress, mass * gUp, true);
            float pv = Mathf.Max(pusherSpeed, vs);
            e += 0.5f * pusherMass * pv * pv;
            if (e > 1e-7f) Fire(SwitchEvent.BottomOut, e);
        }
        if (top && !atTop)
        {
            float vs = Mathf.Max(-lastSpeed, 0) * 0.001f;
            float e = 0.5f * mass * vs * vs + Work(lastX, 0, lastPress, mass * gUp, false);
            if (e > 1e-7f) Fire(SwitchEvent.TopOut, e);
        }
        atBottom = bottom; atTop = top;
        lastSpeed = v; lastX = x;
        pusherMass = 0; pusherSpeed = 0;

        // forces along the switch axis (+ = up): the switch, a finger, Coulomb friction (whatever stops the stem this step, up to
        // the friction force: it sticks, or slides against the motion). PhysX adds gravity itself.
        Body.mass = mass;
        float spring = spec.SpringN(Mathf.Max(x, 0), Snapped);
        float press = pressing ? pressForce : 0;
        lastPress = press;
        float vUp = -v * 0.001f, dt = Time.fixedDeltaTime;
        float free = spring - press + mass * gUp;
        float fric = Mathf.Clamp(-mass * vUp / dt - free, -spec.FrictionN, spec.FrictionN);
        SpringN = spring + fric;
        Body.AddForce(up * (spring - press + fric), ForceMode.Force);
        if (Board.Body != null && !Board.Body.isKinematic) Board.Body.AddForceAtPosition(-up * (spring + fric), Body.position, ForceMode.Force);
    }

    /// <summary>Work (J) the forces do on the key moving from <paramref name="from"/> to <paramref name="to"/> mm (toward the end
    /// it's heading for), with the switch curve of the jacket state along the way and friction against the motion.</summary>
    float Work(float from, float to, float press, float weightUp, bool down)
    {
        var spec = Spec;
        float a = Mathf.Clamp(from, 0, spec.totalTravel), b = Mathf.Clamp(to, 0, spec.totalTravel);
        if (down ? b <= a : b >= a) return 0;
        const int n = 12;
        float w = 0, dx = (b - a) / n;
        for (int i = 0; i < n; i++)
        {
            float x = a + (i + 0.5f) * dx;
            bool snapped = spec.kind == KeySwitchSpec.Kind.Clicky ? (down ? x >= spec.peakTravel : x > spec.jacketReset) : x >= spec.peakTravel;
            float up = spec.SpringN(x, snapped) - press + weightUp;          // net force up without friction (N)
            float along = down ? -up - spec.FrictionN : up - spec.FrictionN; // in the direction of motion
            w += along * Mathf.Abs(dx) * 0.001f;
        }
        return w;
    }

    void Fire(SwitchEvent e, float joules)
    {
        if (joules <= 0 && (e == SwitchEvent.BottomOut || e == SwitchEvent.TopOut)) return;
        Events?.Invoke(this, e, joules);
        Board.SwitchEvent(this, e, joules);
    }
}
