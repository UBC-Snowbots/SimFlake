using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// A pose or gesture the astronaut does with its own arms (pose wheel, hold T; SimMenuActors). Like an item it only says where
/// the hands go now (<see cref="ActorItem.HandTarget"/>), here as a function of the time since it began
/// (<see cref="AstronautController.PoseTime"/>); the body's arms do it by IK, so the rover's cameras and other players see it exactly as the
/// player does. Legs keep walking, so it can be done on the move. What is in the hand is put away first and comes back after.
/// Getting into it, from one <see cref="ActorItem.HandTarget.phase"/> to the next and out again is the hands' own business
/// (AstronautHands.cs: smooth from wherever they are). Most poses are given as arm angles (<see cref="AstronautController.ArmPose"/>:
/// x out to the side, y up, z forward), so they fit every body.
/// URC rule 1.e.vi gives most points for a silent beckoning gesture the rover recognises: these are sized to read from its camera at 5-10 m.
/// Add a pose: subclass, add it to <see cref="All"/> (the wheel has 8 places, clockwise from the top).
/// </summary>
public abstract class ActorPose
{
    public abstract string Name { get; }
    /// <summary>What it says, for the wheel's middle.</summary>
    public virtual string Hint => "";
    /// <summary>Ends by itself after this many seconds (0 = goes on until stopped).</summary>
    public virtual float Length => 0f;
    public abstract void Targets(AstronautController body, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left);
    /// <summary>What the rest of the body does with it.</summary>
    public virtual void Body(AstronautController body, ref AstronautController.Bearing b) { }

    public static readonly List<ActorPose> All = new List<ActorPose>
        { new BeckonPose(), new StopPose(), new PointPose(), new ThumbsUpPose(), new WavePose(), new SalutePose(), new CheerPose(), new RoverArmPose() };

    protected static Vector3 V(float x, float y, float z) => new Vector3(x, y, z);
    /// <summary>Smooth 0..1 between two times.</summary>
    protected static float Ease(float t, float from, float to) => AstronautController.MinJerk(Mathf.InverseLerp(from, to, t));
    /// <summary>Hands are never quite still: a slow small wander (about 1 at most), different for each seed.</summary>
    protected static float Wander(float t, float seed) => 0.6f * Mathf.Sin(t * 1.3f + seed) + 0.4f * Mathf.Sin(t * 2.17f + seed * 2.3f);
    protected static void Digits(ref ActorItem.HandTarget h, float index, float middle, float ring, float little, float thumb)
    { h.hasDigits = true; h.digits = new Vector4(index, middle, ring, little); h.thumbCurl = thumb; }
}

/// <summary>"Come here" (rule 1.e.vi): the arm held out, palm up, and the whole forearm swept back to the shoulder, quick in and slower out,
/// the wrist and then the fingers following; three and a breath, until stopped.</summary>
public class BeckonPose : ActorPose
{
    public override string Name => "COME HERE";
    public override string Hint => "FOLLOW ME";
    const float Cycle = 0.92f, Rest = 0.55f; const int Times = 3;

    /// <summary>0 = arm out .. 1 = hand at the shoulder.</summary>
    public static float Pull(float t)
    {
        if (t < 0) return 0;
        t = Mathf.Repeat(t, Times * Cycle + Rest);
        if (t > Times * Cycle) return 0;
        t = Mathf.Repeat(t, Cycle) / Cycle;
        return t < 0.42f ? AstronautController.MinJerk(t / 0.42f) : 1f - AstronautController.MinJerk((t - 0.42f) / 0.58f);
    }

    /// <summary>One arm beckoning; 'size' 1 = the whole arm, less = more from the elbow (the device hand's helper).</summary>
    public static ActorItem.HandTarget Arm(AstronautController b, bool right, float t, float size)
    {
        float k = Pull(t), kh = Pull(t - 0.06f), kf = Pull(t - 0.1f);
        Vector3 upper = Vector3.Slerp(V(0.42f, Mathf.Lerp(-1.4f, -0.12f, size), 0.9f).normalized, V(0.5f, Mathf.Lerp(-1.5f, -0.42f, size), 0.8f).normalized, k);
        Vector3 fore = Vector3.Slerp(V(0.12f, 0.12f, 1f).normalized, V(-0.05f, 1f, -0.12f).normalized, k);
        Vector3 hand = Vector3.Slerp(V(0.1f, -0.12f, 1f).normalized, V(-0.12f, 0.75f, -0.65f).normalized, kh);
        var h = b.ArmPose(right, upper, fore, hand, V(1f, 0.1f, 0.05f), 0);
        Digits(ref h, 0.04f + 0.55f * kf, 0.05f + 0.68f * kf, 0.08f + 0.74f * kf, 0.1f + 0.76f * kf, 0.05f + 0.2f * kf);
        return h;
    }

    public override void Targets(AstronautController b, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left)
    {
        right = Arm(b, true, b.PoseTime - 0.42f, 1f);
        right.phase = 1; right.blendTime = 0.45f;
    }
    public override void Body(AstronautController b, ref AstronautController.Bearing g)
    {
        float k = Pull(b.PoseTime - 0.47f);
        g.lean = 3f - 6f * k; g.twist = -5f + 9f * k; g.nod = 6f * k; g.rate = 16f;
    }
}

/// <summary>"Stop": the hand is drawn back to the chest and thrust out flat, palm to the rover, and stays there; pushed out again now and then.</summary>
public class StopPose : ActorPose
{
    public override string Name => "STOP";
    public override string Hint => "STAY WHERE YOU ARE";
    const float Load = 0.2f;

    public static ActorItem.HandTarget Arm(AstronautController b, bool right, float t, float size)
    {
        ActorItem.HandTarget h;
        if (t < Load) { h = b.ArmPose(right, V(0.35f, -0.85f, 0.1f), V(-0.12f, 0.8f, 0.6f), V(-0.05f, 1f, 0.1f), V(-1f, 0, 0.1f), 0.12f); h.phase = 1; h.blendTime = 0.24f; return h; }
        // the push: 7 cm back and out again every 2.4 s
        float c = Mathf.Repeat(t - Load, 2.4f), back = Ease(c, 1.75f, 2.05f) * (1f - Ease(c, 2.08f, 2.3f));
        float w = Wander(t, 1f) * 0.012f;
        h = b.ArmPose(right, V(0.12f + w, Mathf.Lerp(-0.85f, 0.02f, size) - 0.45f * back, 1f), V(0.02f, 0.14f + 0.4f * back + w, 1f), V(0.03f, 1f, 0.02f - 0.12f * back), V(-1f, 0.05f, 0.1f), 0f);
        h.phase = 2; h.blendTime = 0.27f;
        return h;
    }
    public override void Targets(AstronautController b, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left) => right = Arm(b, true, b.PoseTime, 1f);
    public override void Body(AstronautController b, ref AstronautController.Bearing g)
    {
        bool load = b.PoseTime < Load;
        g.lean = load ? -5f : 5f; g.twist = load ? 9f : -11f; g.drop = load ? 0.01f : 0.03f; g.rate = 18f;
    }
}

/// <summary>Points where the astronaut looks (the crosshair), index finger out, and follows the look; jabs at it now and then.</summary>
public class PointPose : ActorPose
{
    public override string Name => "POINT";
    public override string Hint => "OVER THERE";

    public static ActorItem.HandTarget Arm(AstronautController b, bool right, float t, float size)
    {
        Vector3 at = b.Look.position + b.Look.forward * 12f;
        Vector3 d = b.transform.InverseTransformDirection((at - b.ShoulderPosition(right)).normalized);
        if (!right) d.x = -d.x;
        d.y = Mathf.Clamp(d.y, -0.75f, 0.8f);
        float c = Mathf.Repeat(t, 2.7f), jab = Ease(c, 1.9f, 2.15f) * (1f - Ease(c, 2.17f, 2.36f));
        float w = Wander(t, 3f) * 0.01f;
        var h = b.ArmPose(right, d + V(0.1f, -0.1f - 0.45f * jab - (1f - size) * 0.9f, 0), d + V(-0.02f + w, 0.03f + 0.25f * jab + w, 0), d + V(0, w, 0), V(-0.55f, 0.85f, 0.1f), 0);
        Digits(ref h, 0f, 0.92f, 0.98f, 1f, 0.8f);
        h.phase = 1; h.blendTime = 0.42f;
        return h;
    }
    public override void Targets(AstronautController b, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left) => right = Arm(b, true, b.PoseTime, 1f);
    public override void Body(AstronautController b, ref AstronautController.Bearing g) { g.twist = -9f; g.lean = 3f; g.rate = 10f; }
}

/// <summary>Thumbs up, held out to the side where it can be seen, with a nod.</summary>
public class ThumbsUpPose : ActorPose
{
    public override string Name => "THUMBS UP";
    public override string Hint => "GOOD";

    public override void Targets(AstronautController b, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left)
    {
        float t = b.PoseTime;
        // up past its place and back (a little shake of the fist), again every 2.5 s
        float c = Mathf.Repeat(t - 0.35f, 2.5f), beat = t > 0.35f ? Mathf.Exp(-5f * c) * Mathf.Sin(c * 17f) : 0f;
        float w = Wander(t, 5f) * 0.015f;
        right = b.ArmPose(true, V(0.62f, -0.42f + 0.1f * beat, 0.66f), V(0.2f + w, 0.62f + 0.22f * beat, 0.75f), V(-0.55f, 0.02f, 0.83f), V(0.05f, 1f, -0.12f - 0.2f * beat), 1f);
        Digits(ref right, 1f, 1f, 1f, 1f, -0.55f);
        right.phase = 1; right.blendTime = 0.4f;
    }
    public override void Body(AstronautController b, ref AstronautController.Bearing g)
    {
        float t = b.PoseTime, c = Mathf.Repeat(t - 0.4f, 2.5f);
        g.nod = t > 0.4f ? 13f * Mathf.Sin(Mathf.PI * Mathf.Clamp01(c / 0.42f)) : 0f;
        g.side = -2f; g.twist = -4f; g.rate = 20f;
    }
}

/// <summary>A big wave: the elbow out, the forearm sweeping over, the hand trailing it.</summary>
public class WavePose : ActorPose
{
    public override string Name => "WAVE";
    public override string Hint => "HELLO";
    const float Hz = 1.35f;
    static float Side(float t) => Mathf.Sin(2f * Mathf.PI * Hz * Mathf.Max(0, t)) * Ease(t, 0f, 0.35f);

    public override void Targets(AstronautController b, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left)
    {
        float t = b.PoseTime - 0.36f;
        float a = (12f + 33f * Side(t)) * Mathf.Deg2Rad, ah = (12f + 47f * Side(t - 0.075f)) * Mathf.Deg2Rad;
        right = b.ArmPose(true, V(0.88f, 0.22f + 0.07f * Side(t + 0.05f), 0.3f), V(Mathf.Sin(a), Mathf.Cos(a), 0.16f), V(Mathf.Sin(ah), Mathf.Cos(ah), 0.02f), V(-Mathf.Cos(ah), Mathf.Sin(ah), 0.05f), 0);
        float f = 0.06f - 0.05f * Side(t - 0.12f);
        Digits(ref right, f, f, f + 0.03f, f + 0.06f, 0f);
        right.phase = 1; right.blendTime = 0.45f;
    }
    public override void Body(AstronautController b, ref AstronautController.Bearing g) { g.side = -4f + 2.5f * Side(b.PoseTime - 0.3f); g.twist = -3f; g.rate = 12f; }
}

/// <summary>A salute: the flat hand to the helmet's brow, straight up, held, and cut away.</summary>
public class SalutePose : ActorPose
{
    public override string Name => "SALUTE";
    public override string Hint => "YES SIR";
    public override float Length => 2.4f;

    public override void Targets(AstronautController b, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left)
    {
        // the fingertips at the rim of the fishbowl, right above the eye; hand and forearm in one line, palm down and a little out
        var T = b.transform; float t = b.PoseTime;
        Vector3 head = b.HeadBone != null ? b.HeadBone.position + T.up * 0.1f : b.Look.position;
        Vector3 tip = head + T.TransformDirection(V(0.145f, 0.075f, 0.135f));
        Vector3 fingers = T.TransformDirection(V(-0.78f, 0.5f, 0.22f)).normalized;
        float cut = Ease(t, 2.12f, 2.4f);          // away and down, forward
        right = new ActorItem.HandTarget
        {
            active = true, ik = true, position = tip - fingers * b.HandLength(true) + T.TransformDirection(V(0.16f, -0.05f, 0.2f)) * cut,
            fingers = fingers, thumb = T.TransformDirection(V(-0.35f, -0.62f, 0.55f)), hasPole = true,
            pole = b.ShoulderPosition(true) + T.TransformDirection(V(0.5f, 0.06f, 0.12f)),
            phase = 1, blendTime = 0.34f,
        };
        Digits(ref right, 0, 0, 0, 0, 0.45f);
        // the left arm straight down by the seam
        left = b.ArmPose(false, V(0.08f, -1f, 0.02f), V(0.0f, -1f, 0.06f), V(-0.02f, -1f, 0.05f), V(0, 0.05f, 1f), 0.15f);
        left.phase = 1; left.blendTime = 0.3f;
    }
    public override void Body(AstronautController b, ref AstronautController.Bearing g) { g.lean = -5f; g.nod = 2f; g.rate = 16f; }
}

/// <summary>YES! Down with both fists, then up with them, three pumps and a V.</summary>
public class CheerPose : ActorPose
{
    public override string Name => "CELEBRATE";
    public override string Hint => "MISSION SUCCESS";
    public override float Length => 3.6f;
    const float Load = 0.3f, Beat = 0.46f;

    static float Pump(float t)
    {
        t -= Load + 0.3f;
        if (t < 0 || t > 3 * Beat) return 0;
        t = Mathf.Repeat(t, Beat) / Beat;
        return Mathf.Pow(Mathf.Sin(Mathf.PI * t), 1.5f);
    }
    public override void Targets(AstronautController b, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left)
    {
        float t = b.PoseTime;
        for (int i = 0; i < 2; i++)
        {
            bool r = i == 0; float tt = t - (r ? 0f : 0.035f);      // never both at exactly the same time
            ActorItem.HandTarget h;
            if (tt < Load) { h = b.ArmPose(r, V(0.4f, -0.8f, -0.1f), V(-0.1f, 0.55f, 0.8f), V(-0.2f, 0.8f, 0.5f), V(0.6f, 0.3f, -0.5f), 1f); h.phase = 1; h.blendTime = 0.28f; }
            else
            {
                float p = Pump(tt), w = Wander(t, i * 2f) * 0.03f;
                h = b.ArmPose(r, V(0.5f + 0.2f * p + w, 0.95f - 0.62f * p, 0.18f + 0.12f * p), V(0.24f - 0.12f * p + w, 1f, 0.1f + 0.1f * p), V(0.1f, 1f, 0.14f), V(-0.5f, 0.05f, -0.85f), 1f);
                h.phase = 2; h.blendTime = 0.3f;
            }
            if (r) right = h; else left = h;
        }
    }
    public override void Body(AstronautController b, ref AstronautController.Bearing g)
    {
        float t = b.PoseTime, p = Pump(t);
        if (t < Load) { g.lean = 14f; g.nod = 8f; g.drop = 0.13f; }
        else { g.lean = -7f + 8f * p; g.nod = -10f + 8f * p; g.drop = 0.075f * p; }
        g.rate = 17f;
    }
}

/// <summary>
/// The UBC Rover team pose: the right forearm stands up in front of the chest with the fist bent down like the arm's
/// gripper, the left forearm lies flat across the body under the right elbow like the chassis. Now and then the "arm"
/// works: it turns at the base, the wrist dips and the gripper opens and closes, each joint at an even speed like the steppers.
/// </summary>
public class RoverArmPose : ActorPose
{
    public override string Name => "ROVER ARM";
    public override string Hint => "UBC ROVER";

    // a joint's move: out during [a, b], back during [c, d], at an even speed with short ramps
    static float Joint(float t, float a, float b, float c, float d) => Ramp(Mathf.InverseLerp(a, b, t)) - Ramp(Mathf.InverseLerp(c, d, t));
    static float Ramp(float x) { const float r = 0.2f; float v = 1f / (1f - r); return x < r ? v * x * x / (2f * r) : x > 1f - r ? 1f - v * (1f - x) * (1f - x) / (2f * r) : v * (x - r * 0.5f); }

    public override void Targets(AstronautController b, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left)
    {
        float t = Mathf.Repeat(b.PoseTime - 0.9f, 5.2f); if (b.PoseTime < 0.9f) t = 0;
        float turn = 16f * Joint(t, 0.9f, 1.5f, 3.1f, 3.7f), dip = Joint(t, 1.6f, 2.0f, 2.7f, 3.0f), open = Joint(t, 1.9f, 2.15f, 2.4f, 2.65f);
        var y = Quaternion.AngleAxis(-turn, Vector3.up);
        right = b.ArmPose(true, y * V(-0.05f, -0.42f - 0.08f * dip, 0.9f), y * V(-0.12f, 1f, 0.42f + 0.2f * dip), y * V(-0.05f, -0.85f - 0.3f * dip, 0.75f), y * V(-1f, 0f, 0f), 1f);
        float g = 1f - 0.62f * open;
        Digits(ref right, g, g, g, g, 0.8f - 0.9f * open);
        right.phase = 1; right.blendTime = 0.45f;
        // under the right elbow: forearm level across the body, the hand flat, palm down
        left = b.ArmPose(false, V(0.22f, -0.8f, 0.5f), V(-1f, 0.02f, 0.4f), V(-1f, 0f, 0.12f), V(0f, 0f, -1f), 0.06f);
        left.phase = 1; left.blendTime = 0.5f;
    }
    public override void Body(AstronautController b, ref AstronautController.Bearing g) { g.lean = -2f; g.rate = 9f; }
}
