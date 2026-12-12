using System;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// A stand-in for the arm's gripper in prop tests: two finger pads on a palm that a compliant "wrist" carries along. It never
/// touches a prop any other way: no joint to it, no force or pose set on it. The pads close on it, and whatever it does after that
/// comes through contact and friction, as with the real gripper.
/// The numbers are the sim arm's (claude/arm.md): pads 50 mm wide with the GripperPad friction (1.0 / 0.9), one motor for both
/// fingers through a 15 N/mm flex that stalls at ~37 N a finger. The wrist is springy and limited (<see cref="MaxForce"/>,
/// <see cref="MaxTorque"/>: estimates of what an arm this size gives at reach), so a stuck prop stops it instead of being torn loose,
/// and <see cref="PeakForce"/> / <see cref="PeakTorque"/> say what the job asks of an arm.
/// Grip frame: +z = the way the fingers point, x = the way they close, y = across the pads.
/// </summary>
public sealed class GripRig
{
    public const float Flex = 15000f, StallN = 37f, PadT = 0.012f, PadW = 0.050f, PadL = 0.040f, CloseSpeed = 0.04f;
    public const float MaxForce = 100f, MaxTorque = 18f;
    const float WristK = 20000f, WristC = 600f, WristKr = 250f, WristCr = 5f;

    public readonly Rigidbody Target, Palm;
    readonly Rigidbody[] pads = new Rigidbody[2];
    readonly ConfigurableJoint[] slides = new ConfigurableJoint[2];
    float halfGap;
    public float PeakForce { get; private set; }
    public float PeakTorque { get; private set; }
    public float Squeeze { get; private set; }
    public float Gap => Mathf.Abs(Vector3.Dot(pads[1].position - pads[0].position, Palm.transform.right)) - PadT;
    public readonly PhysicMaterial PadMaterial;
    /// <summary>Called after every physics step while the rig moves or waits (traces, pictures).</summary>
    public Action OnStep;

    public GripRig(Vector3 at, Quaternion rot, float openGap, bool slippery = false)
    {
        PadMaterial = slippery
            ? new PhysicMaterial("Pad (no friction)") { staticFriction = 0, dynamicFriction = 0, frictionCombine = PhysicMaterialCombine.Minimum }
            : new PhysicMaterial("Pad (GripperPad)") { staticFriction = 1.0f, dynamicFriction = 0.9f, frictionCombine = PhysicMaterialCombine.Maximum, bounceCombine = PhysicMaterialCombine.Minimum };
        Target = Make("Grip rig wrist", at, rot, 1); Target.isKinematic = true;
        Palm = Make("Grip rig palm", at, rot, 0.6f);
        Palm.inertiaTensor = Vector3.one * 0.002f; Palm.inertiaTensorRotation = Quaternion.identity;
        var wrist = Palm.gameObject.AddComponent<ConfigurableJoint>();
        wrist.connectedBody = Target;
        wrist.rotationDriveMode = RotationDriveMode.Slerp;
        wrist.xDrive = wrist.yDrive = wrist.zDrive = new JointDrive { positionSpring = WristK, positionDamper = WristC, maximumForce = MaxForce };
        wrist.slerpDrive = new JointDrive { positionSpring = WristKr, positionDamper = WristCr, maximumForce = MaxTorque };
        halfGap = openGap / 2;
        var rubber = PropJoints.Mat(null, new Color(0.12f, 0.35f, 0.75f), 0, 0.25f);
        for (int i = 0; i < 2; i++)
        {
            float s = i == 0 ? -1 : 1;
            var pad = Make("Grip rig pad", at + rot * new Vector3(s * (halfGap + PadT / 2), 0, 0), rot, 0.15f);
            PropJoints.Piece(pad.transform, "pad", KeyboardMeshes.Box(new Vector3(PadT, PadW, PadL)), rubber);
            var c = pad.gameObject.AddComponent<BoxCollider>(); c.size = new Vector3(PadT, PadW, PadL); c.sharedMaterial = PadMaterial; c.contactOffset = 0.002f;
            var j = pad.gameObject.AddComponent<ConfigurableJoint>();
            j.autoConfigureConnectedAnchor = false;
            j.connectedBody = Palm; j.axis = Vector3.right; j.secondaryAxis = Vector3.up;
            j.anchor = Vector3.zero; j.connectedAnchor = new Vector3(s * (halfGap + PadT / 2), 0, 0);
            j.yMotion = j.zMotion = ConfigurableJointMotion.Locked;
            j.angularXMotion = j.angularYMotion = j.angularZMotion = ConfigurableJointMotion.Locked;
            // the finger's flex: how far the pad is held off where the motor wants it gives the squeeze
            j.xDrive = new JointDrive { positionSpring = Flex, positionDamper = 150, maximumForce = 400 };
            pads[i] = pad; slides[i] = j;
        }
        Physics.IgnoreCollision(pads[0].GetComponent<Collider>(), pads[1].GetComponent<Collider>());
    }

    static Rigidbody Make(string n, Vector3 at, Quaternion rot, float mass)
    {
        var go = new GameObject(n);
        go.transform.SetPositionAndRotation(at, rot);
        var b = go.AddComponent<Rigidbody>();
        b.mass = mass; b.useGravity = false; b.solverIterations = 20; b.solverVelocityIterations = 4; b.sleepThreshold = 0;
        return b;
    }

    public void Destroy()
    {
        foreach (var b in new[] { pads[0], pads[1], Palm, Target }) if (b != null) UnityEngine.Object.Destroy(b.gameObject);
    }

    public void ResetPeaks() { PeakForce = PeakTorque = 0; }

    IEnumerator Step()
    {
        yield return new WaitForFixedUpdate();
        float f = 0;
        for (int i = 0; i < 2; i++) f += Mathf.Abs(Palm.transform.InverseTransformPoint(pads[i].position).x - slides[i].connectedAnchor.x) * Flex / 2;
        Squeeze = f;
        // what the wrist's springs carry (its damping left out: the spring's share is the load once moving steadily)
        PeakForce = Mathf.Max(PeakForce, Mathf.Min(MaxForce, WristK * (Target.position - Palm.position).magnitude));
        PeakTorque = Mathf.Max(PeakTorque, Mathf.Min(MaxTorque, WristKr * Turn(Target.rotation, Palm.rotation)));
        OnStep?.Invoke();
    }

    /// <summary>Angle between two rotations, rad (Quaternion.Angle reads 0 below ~0.2 deg).</summary>
    static float Turn(Quaternion a, Quaternion b) { var q = Quaternion.Inverse(a) * b; return 2 * Mathf.Asin(Mathf.Min(1, new Vector3(q.x, q.y, q.z).magnitude)); }

    void SetGap(float h)
    {
        halfGap = h;
        for (int i = 0; i < 2; i++) slides[i].connectedAnchor = new Vector3((i == 0 ? -1 : 1) * (h + PadT / 2), 0, 0);
    }

    public IEnumerator Wait(float seconds) { for (int i = 0; i < Mathf.CeilToInt(seconds / Time.fixedDeltaTime); i++) yield return Step(); }

    /// <summary>Close until the motor stalls at <paramref name="squeezeN"/> a finger (then its field stays put and the flex keeps squeezing).</summary>
    public IEnumerator Close(float squeezeN = StallN)
    {
        int still = 0;
        for (int i = 0; i < 2000 && halfGap > -0.004f && still < 3; i++)
        {
            SetGap(halfGap - CloseSpeed * Time.fixedDeltaTime * Mathf.Clamp(1.1f - Squeeze / squeezeN, 0.05f, 1));
            yield return Step();
            still = Squeeze >= squeezeN ? still + 1 : 0;
        }
        yield return Wait(0.15f);
        ResetPeaks();
    }

    public IEnumerator OpenBy(float eachSide)
    {
        float to = halfGap + eachSide;
        while (halfGap < to) { SetGap(Mathf.Min(to, halfGap + CloseSpeed * 2 * Time.fixedDeltaTime)); yield return Step(); }
        yield return Wait(0.1f);
    }

    /// <summary>Straight to a pose at up to <paramref name="speed"/> m/s (and 90 deg/s).</summary>
    public IEnumerator MoveTo(Vector3 to, Quaternion rot, float speed = 0.1f, Func<bool> stop = null)
    {
        Vector3 p0 = Target.position; Quaternion r0 = Target.rotation;
        float s = Mathf.Max(Vector3.Distance(p0, to) / speed, Quaternion.Angle(r0, rot) / 90f, 0.02f) * 1.5f;   // 1.5: eased ends
        int n = Mathf.CeilToInt(s / Time.fixedDeltaTime);
        for (int i = 1; i <= n && (stop == null || !stop()); i++)
        {
            float u = Mathf.SmoothStep(0, 1, (float)i / n);
            Target.MovePosition(Vector3.Lerp(p0, to, u)); Target.MoveRotation(Quaternion.Slerp(r0, rot, u));
            yield return Step();
        }
        yield return Wait(0.1f);
    }

    public IEnumerator MoveBy(Vector3 d, float speed = 0.1f, Func<bool> stop = null) => MoveTo(Target.position + d, Target.rotation, speed, stop);

    /// <summary>Carry the grip round an axis (a lid's, door's or lever's) by <paramref name="deg"/>.</summary>
    public IEnumerator Swing(Vector3 point, Vector3 axis, float deg, float degPerS = 40f)
    {
        Vector3 p0 = Target.position; Quaternion r0 = Target.rotation;
        int n = Mathf.CeilToInt(Mathf.Abs(deg) / degPerS * 1.5f / Time.fixedDeltaTime);
        for (int i = 1; i <= n; i++)
        {
            var q = Quaternion.AngleAxis(deg * Mathf.SmoothStep(0, 1, (float)i / n), axis);
            Target.MovePosition(point + q * (p0 - point)); Target.MoveRotation(q * r0);
            yield return Step();
        }
        yield return Wait(0.1f);
    }

    /// <summary>Where a world point of a held prop sits in the palm: compare before and after for slip.</summary>
    public Vector3 InPalm(Vector3 world) => Quaternion.Inverse(Palm.rotation) * (world - Palm.position);
}
