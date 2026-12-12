using UnityEngine;

/// <summary>
/// A hinge between two bodies (or a body and the world) whose friction is solved by PhysX: a lid, a door, a latch handle, a lock's
/// wing. The part turns about its own local +z through its origin; <see cref="Angle"/> is 0 where it was built, + in Unity's
/// positive sense about +z.
/// Friction is the joint's own drive (no spring, a stiff damper, its torque capped at the friction): true Coulomb friction, solved
/// together with the contacts. Friction added as a force every step (<see cref="PropJoints.Coulomb"/>) can't see what a gripper's
/// contact will push with this step, so the part creeps under a load below breakaway; this one holds still. It also lets the part sleep.
/// </summary>
public sealed class PropHinge
{
    public readonly Rigidbody Part, To;
    public readonly ConfigurableJoint Joint;
    readonly Quaternion rest;      // the part's rotation in To's frame (or the world) at 0
    float lo = float.NaN, hi = float.NaN, friction = -1;

    public PropHinge(Rigidbody part, Rigidbody to, float loDeg, float hiDeg, float frictionNm)
    {
        Part = part; To = to;
        rest = Quaternion.Inverse(Frame) * part.transform.rotation;
        Joint = PropJoints.Hinge(part, to, loDeg, hiDeg);
        Joint.rotationDriveMode = RotationDriveMode.XYAndZ;
        lo = loDeg; hi = hiDeg;
        Friction = frictionNm;
    }

    Quaternion Frame => To != null ? To.transform.rotation : Quaternion.identity;

    /// <summary>Friction torque, N m.</summary>
    public float Friction
    {
        get => friction;
        set
        {
            if (Mathf.Approximately(friction, value)) return;
            friction = value;
            Joint.angularXDrive = new JointDrive { positionSpring = 0, positionDamper = 1000f, maximumForce = value };
        }
    }

    public float Angle
    {
        get
        {
            var q = Quaternion.Inverse(rest) * Quaternion.Inverse(Frame) * Part.transform.rotation;
            float a = 2f * Mathf.Atan2(q.z, q.w) * Mathf.Rad2Deg;
            return Mathf.DeltaAngle(0, a);
        }
    }

    /// <summary>Limits from now on (deg). Equal limits at 0 lock it shut.</summary>
    public void SetLimits(float loDeg, float hiDeg)
    {
        if (Mathf.Approximately(lo, loDeg) && Mathf.Approximately(hi, hiDeg)) return;
        lo = loDeg; hi = hiDeg;
        if (hi - lo < 0.01f && Mathf.Abs(lo) < 0.01f) Joint.angularXMotion = ConfigurableJointMotion.Locked;
        else PropJoints.SetHingeLimits(Joint, lo, hi);
        Part.WakeUp();
    }

    /// <summary>Put the part at an angle (setting up, not during play).</summary>
    public void Pose(float deg)
    {
        var r = Frame * rest * Quaternion.AngleAxis(deg, Vector3.forward);
        Part.transform.rotation = r; Part.rotation = r;
    }

    /// <summary>A hand's torque about the axis, reacting on what it's mounted to.</summary>
    public void AddTorque(float nm)
    {
        Vector3 t = Part.transform.forward * nm;
        Part.AddTorque(t);
    }
}

/// <summary>A cam latch holding a lid or door: when its handle is turned to "latched" with the door shut the door can't open; turned
/// with the door open, the cam sticks out and keeps the door from shutting.</summary>
public static class CamLatch
{
    public static void Apply(PropHinge door, bool latched, float maxOpen, float blockDeg, ref bool holding)
    {
        float a = door.Angle;
        if (!latched) { holding = false; door.SetLimits(0, maxOpen); return; }
        if (holding) return;
        if (a < 0.8f) { holding = true; door.SetLimits(0, 0); }
        else door.SetLimits(Mathf.Min(blockDeg, Mathf.Max(0.8f, Mathf.Floor(a))), maxOpen);
    }
}

/// <summary>A prop that takes more than a fingertip's force (a drawer, a door): what <see cref="PropPoke"/> pushes and pulls it with.</summary>
public interface IHandForce { float HandForce { get; } }
