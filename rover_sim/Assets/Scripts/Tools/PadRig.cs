using System;
using System.Collections;
using UnityEngine;

/// <summary>
/// Something with two finger pads that does jobs on props in tests: the stand-in <see cref="GripRig"/> or the arm itself
/// (<see cref="ArmRig"/>). It is told where the pads should go; what comes of that goes through contact and friction.
/// Grip frame: +z = the way the fingers point, x = the way they close, y = across the pads; its origin in the middle of what grips.
/// </summary>
public abstract class PadRig
{
    /// <summary>Where the pads are wanted, and where they are.</summary>
    public abstract Vector3 TargetPos { get; }
    public abstract Quaternion TargetRot { get; }
    public abstract Vector3 PalmPos { get; }
    public abstract Quaternion PalmRot { get; }
    public abstract float Gap { get; }
    /// <summary>N a finger.</summary>
    public float Squeeze { get; protected set; }
    /// <summary>The load the job puts on the pads since the last <see cref="ResetPeaks"/>, N and N m.</summary>
    public float PeakForce { get; protected set; }
    public float PeakTorque { get; protected set; }
    /// <summary>The load on the pads now (smoothed over ~50 ms), N, world: what pushes on them. Zero for a rig that can't feel it.</summary>
    public virtual Vector3 Force => Vector3.zero;
    /// <summary>Called after every physics step while the rig moves or waits (traces, pictures).</summary>
    public Action OnStep;
    public virtual void ResetPeaks() { PeakForce = PeakTorque = 0; }

    public abstract void Destroy();
    protected abstract void Aim(Vector3 p, Quaternion r);
    protected abstract IEnumerator Step();
    /// <summary>A move starts: <paramref name="far"/> = too far for the wrist alone.</summary>
    protected virtual void Moving(bool far) { }
    /// <summary>After a move: let it settle.</summary>
    protected virtual IEnumerator Settle() => Wait(0.1f);
    /// <summary>Close until the motor stalls (then its field stays put and the fingers' flex keeps squeezing).</summary>
    public abstract IEnumerator Close();
    public abstract IEnumerator OpenBy(float eachSide);

    public IEnumerator Wait(float seconds) { for (int i = 0; i < Mathf.CeilToInt(seconds / Time.fixedDeltaTime); i++) yield return Step(); }

    /// <summary>Straight to a pose at up to <paramref name="speed"/> m/s (and 90 deg/s).</summary>
    public IEnumerator MoveTo(Vector3 to, Quaternion rot, float speed = 0.1f, Func<bool> stop = null)
    {
        Vector3 p0 = TargetPos; Quaternion r0 = TargetRot;
        float s = Mathf.Max(Vector3.Distance(p0, to) / speed, Quaternion.Angle(r0, rot) / 90f, 0.02f) * 1.5f;   // 1.5: eased ends
        int n = Mathf.CeilToInt(s / Time.fixedDeltaTime);
        Moving(Vector3.Distance(p0, to) > 0.25f || Quaternion.Angle(r0, rot) > 30f);
        for (int i = 1; i <= n && (stop == null || !stop()); i++)
        {
            float u = Mathf.SmoothStep(0, 1, (float)i / n);
            Aim(Vector3.Lerp(p0, to, u), Quaternion.Slerp(r0, rot, u));
            yield return Step();
        }
        Moving(false);
        yield return Settle();
    }

    public IEnumerator MoveBy(Vector3 d, float speed = 0.1f, Func<bool> stop = null) => MoveTo(TargetPos + d, TargetRot, speed, stop);

    /// <summary>Carry the grip round an axis (a lid's, door's or lever's) by <paramref name="deg"/>.</summary>
    public IEnumerator Swing(Vector3 point, Vector3 axis, float deg, float degPerS = 40f)
    {
        Vector3 p0 = TargetPos; Quaternion r0 = TargetRot;
        int n = Mathf.CeilToInt(Mathf.Abs(deg) / degPerS * 1.5f / Time.fixedDeltaTime);
        Moving(Mathf.Abs(axis.normalized.y) > 0.7f);
        for (int i = 1; i <= n; i++)
        {
            var q = Quaternion.AngleAxis(deg * Mathf.SmoothStep(0, 1, (float)i / n), axis);
            Aim(point + q * (p0 - point), q * r0);
            yield return Step();
        }
        Moving(false);
        yield return Settle();
    }

    /// <summary>Where a world point of a held prop sits between the pads: compare before and after for slip.</summary>
    public Vector3 InPalm(Vector3 world) => Quaternion.Inverse(PalmRot) * (world - PalmPos);
}
