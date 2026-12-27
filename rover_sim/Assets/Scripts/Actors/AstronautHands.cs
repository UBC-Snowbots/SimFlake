using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The hands (part of <see cref="AstronautController"/>): how they get from one place to the next, and what is in them.
///
/// Items and poses only say where a hand should be now (<see cref="ActorItem.HandTarget"/>). While that is one steady source (the
/// device's hold, a gun's work) the hand is exactly there. When the source changes (another item, a pose, a hand let go, a new
/// <see cref="ActorItem.HandTarget.phase"/>) the hand carries on from where it is and how fast it moves, and the difference to
/// the new target dies out along a minimum-jerk curve (a quintic with zero speed and acceleration at the end: how people's
/// hands move point to point, Flash and Hogan 1985). The difference is kept as a turn about the shoulder plus a change of
/// reach, so the hand goes round on an arc instead of cutting straight through; the wrist's turn settles a little later than the hand's place.
/// The elbow's swivel is a critically damped spring (it can't flip), each finger has its own spring, half of the hand's twist goes into the
/// forearm, and the collarbone follows reaches the arm alone can't make.
///
/// What is in the right hand (<see cref="ItemInHand"/>) follows the hotbar's choice: the hand takes the old thing to
/// where it lives on the body (<see cref="ActorItem.StowPlace"/>: the pocket, behind the back, the belt), lets go of it there, takes the new
/// one from its place and brings it up. The thing is with the hand all the way and is worn on the body when it isn't in the hand.
/// Every step starts from wherever the hand is, so scrolling fast just turns it round. A thing picked up from the world is
/// reached for in the same way, the body bending down as far as the arm needs (<see cref="PickUpFrom"/>).
/// </summary>
public partial class AstronautController
{
    /// <summary>What a pose or an item in use adds to the body itself: degrees (lean forward, twist to the right, side to the right, nod down,
    /// head turn right) and how far the hips sink (m). <c>rate</c>: how fast the body follows (rad/s of a critically damped spring).</summary>
    public struct Bearing { public float lean, twist, side, nod, headTurn, drop, rate; }

    enum Job { Hold, Stow, Reach }

    // ---------------------------------------------------------------- one hand's motion

    sealed class HandMotion
    {
        public bool init;
        public int source;
        public Vector3 pos, vel; public Quaternion rot = Quaternion.identity; public Vector3 spin;      // shown last frame, body frame; deg/s
        public float t = 1f, T = 1f, Tr = 1f;                    // into the transition, its length (place, turn)
        public Vector3 swing0, swingV, off0, offV, turn0, turnV; // what is left of the old place: turn about the shoulder (deg), or a plain offset; the wrist's turn (deg)
        public float reach0, reachV; public Vector3 bulge;       // a plain offset on a curve: how far out half way
        public Vector3 bend = Vector3.down, line = Vector3.down; public float bendV;  // elbow direction shown last frame (body frame), swivel speed
        public float forearm;                                    // the hand's twist against the forearm last frame (deg, unwrapped)
        public float collar;                                     // collarbone angle now (deg)
        public readonly float[] curl = new float[5], curlV = new float[5];     // index .. pinky, thumb
        public float thumbW;
        public bool Moving => t < Tr;
        // the hand's grip frame where the target is and where the hand was put (for things that place themselves)
        public Vector3 wantPos, gotPos; public Quaternion wantRot = Quaternion.identity, gotRot = Quaternion.identity;
    }
    readonly HandMotion moveR = new HandMotion(), moveL = new HandMotion();

    /// <summary>Minimum-jerk 0..1.</summary>
    public static float MinJerk(float x) { x = Mathf.Clamp01(x); return x * x * x * (10f + x * (-15f + 6f * x)); }

    /// <summary>What is left at time t of an offset x0 moving at v0, brought to rest at zero at time T: quintic, starts with no
    /// jump in place or speed.</summary>
    static float Quintic(float x0, float v0, float t, float T)
    {
        if (t >= T) return 0f;
        float T2 = T * T, T3 = T2 * T;
        float a = -(6f * v0 * T + 12f * x0) / (2f * T3 * T2), b = (16f * v0 * T + 30f * x0) / (2f * T2 * T2), c = -(12f * v0 * T + 20f * x0) / (2f * T3);
        return ((((a * t + b) * t + c) * t) * t + v0) * t + x0;
    }
    static Vector3 Quintic(Vector3 x, Vector3 v, float t, float T) => new Vector3(Quintic(x.x, v.x, t, T), Quintic(x.y, v.y, t, T), Quintic(x.z, v.z, t, T));

    static Vector3 RotVec(Quaternion q)
    {
        if (q.w < 0) q = new Quaternion(-q.x, -q.y, -q.z, -q.w);
        q.ToAngleAxis(out float ang, out var ax);
        return float.IsInfinity(ax.x) || float.IsNaN(ax.x) || ang < 1e-4f ? Vector3.zero : ax * ang;
    }
    // over the shoulder: up and behind it
    static bool Over(Vector3 v) => v.y > 0.3f * v.magnitude && v.z < -0.2f * v.magnitude;

    /// <summary>The turn round the shoulder from b to a. Nearly opposite places (over the shoulder to in front of the chest): round the front,
    /// a little to the outside; straight across would go through the shoulder joint.</summary>
    static Vector3 SwingTurn(Vector3 b, Vector3 a, float side)
    {
        float turn = Vector3.Angle(a, b);      // (from over the shoulder the shortest way can lead sideways behind the neck)
        if (turn < 140f && (turn < 60f || Over(a) == Over(b))) return RotVec(Quaternion.FromToRotation(b, a));
        Vector3 o = Vector3.ProjectOnPlane(new Vector3(0.4f * side, 0.1f, 0.9f), a.normalized - b.normalized);
        if (o.sqrMagnitude < 0.01f) o = Vector3.ProjectOnPlane(new Vector3(side, 0, 0), a.normalized - b.normalized);
        Vector3 v = RotVec(Quaternion.FromToRotation(o, a) * Quaternion.FromToRotation(b, o));
        return Vector3.Dot(v, Vector3.Cross(b, o)) < 0 ? v - v.normalized * 360f : v;      // the long way when the short one is behind the shoulder
    }
    static Quaternion FromRotVec(Vector3 v) { float a = v.magnitude; return a < 1e-5f ? Quaternion.identity : Quaternion.AngleAxis(a, v / a); }

    const float MaxSwing = 760f;     // deg/s, the fastest a hand is carried round the shoulder on its way to something (minimum jerk: 1.875 x the mean)

    /// <summary>Everything one arm does this frame. <paramref name="source"/> says who the target is from: when it changes the hand
    /// travels to the new target in <paramref name="T"/> s (0 = by distance).</summary>
    void MoveArm(Arm arm, HandMotion m, float side, in ActorItem.HandTarget t, int source, float T, bool fixedT)
    {
        if (arm.upper == null || arm.lower == null || arm.wrist == null) return;
        bool right = side > 0;
        var B = transform; float dt = Time.deltaTime;
        Quaternion iB = Quaternion.Inverse(B.rotation);

        // where it should be: the animation's own arm, the target, or in between (animBlend)
        Vector3 animWrist = arm.wrist.position, animElbow = arm.lower.position;
        Quaternion animLocal = arm.wrist.localRotation;
        HandFrame(right, out _, out var animRot);
        float w = t.active && t.ik ? 1f - Mathf.Clamp01(t.animBlend) : 0f;
        Vector3 want = animWrist, pole = animElbow; Quaternion wantRot = animRot;
        if (w > 0)
        {
            Vector3 tp = t.hasPole ? t.pole : animElbow - B.up * 0.3f + B.right * side * 0.25f - B.forward * 0.1f;
            Quaternion tr = t.fingers.sqrMagnitude > 1e-6f ? Quaternion.LookRotation(t.fingers, Vector3.ProjectOnPlane(t.thumb, t.fingers)) : animRot;
            want = Vector3.Lerp(animWrist, t.position, w);
            wantRot = w >= 1f ? tr : Quaternion.Slerp(animRot, tr, w);
            pole = w >= 1f ? tp : Vector3.Lerp(animElbow, tp, w);
        }
        Vector3 shoulder = arm.upper.position;
        Vector3 s = B.InverseTransformPoint(shoulder), q = B.InverseTransformPoint(want);
        Quaternion qr = iB * wantRot;

        bool starting = !m.init && right && job != Job.Hold;
        if (!m.init) { m.init = true; m.source = source; m.pos = q; m.rot = qr; m.vel = m.spin = Vector3.zero; m.t = m.T = m.Tr = 1f; m.bend = B.InverseTransformDirection(Vector3.ProjectOnPlane(pole - shoulder, want - shoulder)).normalized; m.line = B.InverseTransformDirection((want - shoulder).normalized); }
        if (starting)
        {
            // up again after lying about limp, and the hand has something to fetch: it starts where the animation has it
            m.pos = B.InverseTransformPoint(animWrist); m.rot = iB * animRot; m.source = source - 1;
        }
        if (source != m.source)
        {
            m.source = source;
            float dist = Vector3.Distance(m.pos, q);
            m.T = T > 0 ? T : Mathf.Clamp(0.25f + 0.42f * dist, 0.25f, 0.55f);
            m.Tr = m.T * 1.15f; m.t = 0f;
            Vector3 a = m.pos - s, b = q - s, v = Vector3.ClampMagnitude(m.vel, 5f);
            m.swing0 = m.swingV = m.off0 = m.offV = Vector3.zero; m.reach0 = m.reachV = 0;
            bool low = reachW > 0.15f || job == Job.Reach && reaching != null && fromWorld == reaching;       // the shoulder itself is on its way: straight there
            m.bulge = Vector3.zero;
            if (!low && !fixedT && Over(a) && !Over(b) && b.magnitude < 0.2f)
            {
                // over the shoulder to a hold right in front of it (a long gun): its direction from the shoulder means little, so not a turn
                // but a way of its own, up over the shoulder and down in front
                m.off0 = m.pos - q; m.offV = v; m.bulge = new Vector3(0.07f * side, 0.13f, 0.17f);
                m.T = Mathf.Max(m.T, 0.43f); m.Tr = m.T * 1.15f;
            }
            else if (!low && a.magnitude > 0.06f && b.magnitude > 0.06f)
            {
                m.swing0 = SwingTurn(b, a, side); m.reach0 = a.magnitude - b.magnitude;
                if (!fixedT)
                {
                    // an arm swings no faster than this, however short the way: behind the shoulder and back is half a turn
                    m.T = Mathf.Max(m.T, 1.875f * m.swing0.magnitude / MaxSwing);
                    m.Tr = m.T * 1.15f;
                }
                m.swingV = Vector3.Cross(a, v) / a.sqrMagnitude * Mathf.Rad2Deg; m.reachV = Vector3.Dot(a.normalized, v);
            }
            else { m.off0 = m.pos - q; m.offV = v; }
            m.turn0 = RotVec(m.rot * Quaternion.Inverse(qr)); m.turnV = Vector3.ClampMagnitude(m.spin, 900f);
        }
        bool moving = m.t < m.Tr;
        Vector3 p = q; Quaternion r = qr;
        if (moving)
        {
            m.t += dt;
            Vector3 b = q - s; float bl = b.magnitude;
            p = s + FromRotVec(Quintic(m.swing0, m.swingV, m.t, m.T)) * (b * (bl > 1e-4f ? Mathf.Max(0.05f, bl + Quintic(m.reach0, m.reachV, m.t, m.T)) / bl : 1f)) + Quintic(m.off0, m.offV, m.t, m.T);
            if (m.bulge != Vector3.zero && m.t < m.T) { float u = m.t / m.T, h = 4f * u * (1f - u); p += m.bulge * (h * h * h); }
            // on the way it goes round the trunk, not through it
            p = Vector3.Lerp(p, RoundTrunk(p, s), Mathf.Sin(Mathf.PI * Mathf.Clamp01(m.t / m.T)));
            r = FromRotVec(Quintic(m.turn0, m.turnV, m.t, m.Tr)) * qr;
        }
        if (w <= 0 && !moving && m.collar < 0.05f)
        {
            // the arm is the animation's: only remember where it is, and let the fingers relax
            m.vel = dt > 0 ? (p - m.pos) / dt : Vector3.zero; m.spin = Vector3.zero; m.pos = p; m.rot = r; m.bendV = 0; m.forearm = 0;
            HandFrame(right, out m.gotPos, out m.gotRot); m.wantPos = m.gotPos; m.wantRot = m.gotRot;
            m.bend = B.InverseTransformDirection(Vector3.ProjectOnPlane(animElbow - shoulder, animWrist - shoulder)).normalized; m.line = B.InverseTransformDirection((animWrist - shoulder).normalized);
            Fingers(arm, m, side, t, dt);
            return;
        }

        // the collarbone: lifts with the arm above the shoulder (about a third of the way: the scapula's rhythm) and comes forward when the arm is too short
        Vector3 target = B.TransformPoint(p);
        float reach = Vector3.Distance(arm.upper.position, arm.lower.position) + Vector3.Distance(arm.lower.position, arm.wrist.position);
        {
            Vector3 to = target - shoulder;
            float up = Mathf.Max(0, Vector3.Angle(-B.up, to) - 80f) * 0.22f, stretch = Mathf.Max(0, to.magnitude - reach * 0.97f) / reach * 120f;
            float c = w > 0 || moving ? Mathf.Clamp(up + stretch, 0, 24f) * Mathf.Max(w, 0.3f) : 0f;
            m.collar = Mathf.Lerp(m.collar, c, 1f - Mathf.Exp(-dt * 16f));
            var bone = arm.upper.parent;
            if (m.collar > 0.05f && bone != null)
            {
                Vector3 lever = shoulder - bone.position, axis = Vector3.Cross(lever, to);
                if (lever.sqrMagnitude > 1e-6f && axis.sqrMagnitude > 1e-8f) bone.rotation = Quaternion.AngleAxis(m.collar, axis.normalized) * bone.rotation;
                shoulder = arm.upper.position;
            }
        }
        // the elbow: its direction round the line from shoulder to wrist follows the pole through a critically damped spring
        {
            Vector3 dir = (target - shoulder).normalized;
            // (last frame's direction carried along with the arm as it swings, so an arm coming down past its own elbow doesn't turn it over)
            Vector3 d = Vector3.ProjectOnPlane(pole - shoulder, dir), was = B.TransformDirection(m.line), last = Vector3.ProjectOnPlane(Quaternion.FromToRotation(was, dir) * B.TransformDirection(m.bend), dir);
            if (d.sqrMagnitude < (w > 0 ? 0.0025f : 1e-5f)) d = last;                    // the pole is in line with the arm: which way it bends is noise
            if (last.sqrMagnitude < 1e-4f) last = d;
            float err = Vector3.SignedAngle(d, last, dir);
            err = Mathf.SmoothDamp(err, 0, ref m.bendV, moving ? Mathf.Clamp(0.24f * m.T, 0.07f, 0.13f) : 0.035f, moving ? 600f : 1100f, dt);
            d = (Quaternion.AngleAxis(err, dir) * d).normalized;
            m.bend = B.InverseTransformDirection(d); m.line = B.InverseTransformDirection(dir);
            TwoBoneIK(arm.upper, arm.lower, arm.wrist, target, shoulder + d * 0.5f + dir * 0.1f);
        }
        // the hand, and half of its twist against the forearm shared with the forearm
        Quaternion hand = B.rotation * r;
        AimHand(arm, hand * Vector3.forward, hand * Vector3.up, 1f);
        {
            Vector3 axis = (arm.wrist.position - arm.lower.position).normalized;
            Quaternion d = arm.wrist.rotation * Quaternion.Inverse(arm.lower.rotation * animLocal);
            float tw = 2f * Mathf.Atan2(Vector3.Dot(new Vector3(d.x, d.y, d.z), axis), d.w) * Mathf.Rad2Deg;
            tw = m.forearm + Mathf.DeltaAngle(m.forearm, tw);          // continuous past +-180
            if (tw > 270f) tw -= 360f; else if (tw < -270f) tw += 360f;
            m.forearm = tw;
            Quaternion keep = arm.wrist.rotation;
            arm.lower.rotation = Quaternion.AngleAxis(Mathf.Clamp(tw * 0.5f, -85f, 85f), axis) * arm.lower.rotation;
            arm.wrist.rotation = keep;
        }
        Fingers(arm, m, side, t, dt);

        m.vel = dt > 0 ? (p - m.pos) / dt : Vector3.zero;
        m.spin = dt > 0 ? RotVec(r * Quaternion.Inverse(m.rot)) / dt : Vector3.zero;
        m.pos = p; m.rot = r;
        // grip frames of the target (as far as the arm reaches) and of the hand, for things that place themselves
        Vector3 wantIn = shoulder + Vector3.ClampMagnitude(want - shoulder, reach);
        float len = arm.finger != null ? Vector3.Distance(arm.finger.position, arm.wrist.position) : 0.09f;
        Vector3 Grip(Vector3 wrist, Quaternion f) => wrist + f * Vector3.forward * (len * 0.6f) + Palm(right, f) * 0.02f;   // as HandFrame
        m.wantRot = wantRot; m.wantPos = Grip(wantIn, wantRot);
        m.gotRot = hand; m.gotPos = Grip(arm.wrist.position, hand);
    }

    static Vector3 Palm(bool right, Quaternion hand) => right ? Vector3.Cross(hand * Vector3.forward, hand * Vector3.up) : Vector3.Cross(hand * Vector3.up, hand * Vector3.forward);

    /// <summary>Pushes a place (body frame) out of the trunk (an ellipse 24 cm to the side, 19 cm deep, between the hips and the shoulders).</summary>
    Vector3 RoundTrunk(Vector3 p, Vector3 shoulder)
    {
        const float ax = 0.24f, az = 0.19f;
        float top = shoulder.y - 0.05f, bottom = shoulder.y - 0.62f;
        if (p.y > top || p.y < bottom) return p;
        float d = Mathf.Sqrt(p.x * p.x / (ax * ax) + p.z * p.z / (az * az));
        if (d >= 1f || d < 1e-3f) return p;
        // comes in over 12 cm at the top and the bottom: a hand coming down past the shoulder is led out, not pushed out in one frame
        float k = Mathf.SmoothStep(0, 1, Mathf.Min(top - p.y, p.y - bottom) / 0.12f);
        return new Vector3(Mathf.Lerp(p.x, p.x / d, k), p.y, Mathf.Lerp(p.z, p.z / d, k));
    }

    // relaxed fingers: each a little more bent than the one before it (index .. pinky), the thumb loose
    static readonly float[] relaxed = { 0.14f, 0.19f, 0.24f, 0.28f, 0.25f };

    // Each finger follows its target with its own spring (the little finger last), so a hand opens and closes like a wave
    // instead of like a claw; a hand with nothing to do hangs relaxed and is never quite still.
    void Fingers(Arm arm, HandMotion m, float side, in ActorItem.HandTarget t, float dt)
    {
        if (arm.finger == null || arm.thumb == null || arm.fingers == null) return;
        for (int i = 0; i < 5; i++)
        {
            float c;
            if (!t.active) c = Mathf.Max(Mathf.Lerp(relaxed[i], 0.5f, moveW * runG), 0.85f * sprintW) + 0.025f * Mathf.Sin(Time.time * (0.7f + 0.13f * i) + i * 1.7f + side);
            else if (t.hasDigits) c = i < 4 ? t.digits[i] : t.thumbCurl;
            else c = t.grip + (i < 4 ? (i - 1.2f) * 0.07f : 0f) * Mathf.Clamp01(1.6f * (1f - t.grip)) * Mathf.Clamp01(t.grip * 5f);
            m.curl[i] = Mathf.SmoothDamp(m.curl[i], c, ref m.curlV[i], 0.035f + 0.006f * (i < 4 ? i : 1), Mathf.Infinity, dt);
        }
        Curl(arm, side, m.curl);
        // the thumb's tip on a point of the thing in the hand (a button)
        m.thumbW = Mathf.MoveTowards(m.thumbW, t.active && t.thumbWeight > 0 ? t.thumbWeight : 0f, dt * 12f);
        if (m.thumbW > 1e-3f && t.active && t.thumbWeight > 0) ThumbTo(arm, m, t);
    }

    static void ThumbTo(Arm arm, HandMotion m, in ActorItem.HandTarget t)
    {
        var tip = arm.thumbs[2];
        if (tip == null || arm.thumbs[0] == null || arm.thumbs[1] == null) return;
        // given for the hand at its target: the same place on the hand as it is
        Quaternion planned = Quaternion.LookRotation(t.fingers, Vector3.ProjectOnPlane(t.thumb, t.fingers));
        Vector3 fc = arm.finger.position - arm.wrist.position;
        Quaternion now = Quaternion.LookRotation(fc, Vector3.ProjectOnPlane(arm.thumb.position - arm.wrist.position, fc));
        Vector3 goal = arm.wrist.position + now * (Quaternion.Inverse(planned) * (t.thumbTip - t.position));
        for (int it = 0; it < 3; it++)
            for (int k = 1; k >= 0; k--)
            {
                var b = arm.thumbs[k];
                Quaternion q = Quaternion.FromToRotation(tip.position - b.position, goal - b.position);
                q.ToAngleAxis(out float a, out var ax);
                if (a > 180f) a -= 360f;
                if (Mathf.Abs(a) < 0.05f || float.IsInfinity(ax.x)) continue;
                b.rotation = Quaternion.AngleAxis(Mathf.Clamp(a, -28f, 28f) * m.thumbW, ax) * b.rotation;
            }
    }

    static readonly float[] allFingers = new float[5];
    static void Curl(Arm arm, float side, float grip) { if (grip < 1e-3f || arm.finger == null || arm.thumb == null) return; for (int i = 0; i < 5; i++) allFingers[i] = grip; Curl(arm, side, allFingers); }

    // Close the fingers towards the palm, each by its own amount. Palm side from the hand's own finger and thumb directions, so it
    // works whatever the bones' axes are.
    static void Curl(Arm arm, float side, float[] curl)
    {
        Vector3 f = (arm.finger.position - arm.wrist.position).normalized, th = (arm.thumb.position - arm.wrist.position).normalized;
        Vector3 palm = side > 0 ? Vector3.Cross(f, th) : Vector3.Cross(th, f);
        if (palm.sqrMagnitude < 1e-6f) return;
        palm.Normalize();
        // flexion axis across the knuckles; signed so that a positive angle turns the fingers towards the palm. Every
        // joint turns about it (joints add up: a full grip ends with the fingertips back at the palm).
        Vector3 axis = Vector3.Cross(f, palm).normalized;
        if (Vector3.Dot(Quaternion.AngleAxis(10f, axis) * f, palm) < 0) axis = -axis;
        for (int i = 0; i < arm.fingers.Length; i++)
        {
            var chain = arm.fingers[i];
            for (int k = 0; k < 3; k++)
            {
                if (chain[k] == null) break;
                chain[k].rotation = Quaternion.AngleAxis(curlDeg[k] * curl[i], axis) * chain[k].rotation;
            }
        }
        // thumb: folds across the front of the fingers
        Vector3 taxis = Vector3.Cross(th, palm).normalized;
        if (Vector3.Dot(Quaternion.AngleAxis(10f, taxis) * th, palm) < 0) taxis = -taxis;
        for (int k = 0; k < 2; k++)
            if (arm.thumbs[k] != null) arm.thumbs[k].rotation = Quaternion.AngleAxis(20f * curl[4], taxis) * arm.thumbs[k].rotation;
    }

    // ---------------------------------------------------------------- places on the body

    /// <summary>A bone's frame at rest, to hang things on: places are given in the body's axes from the bone (x right, y up, z
    /// forward) as the body stands in its rest pose, and move with the bone.</summary>
    public struct WornFrame
    {
        public Transform bone; public Quaternion rest;
        public void Bind(Transform b, Transform root) { bone = b; rest = b != null ? Quaternion.Inverse(root.rotation) * b.rotation : Quaternion.identity; }
        public Quaternion Rot => bone.rotation * Quaternion.Inverse(rest);
        public void Pose(Vector3 at, Quaternion turn, out Vector3 p, out Quaternion r) { var q = Rot; p = bone.position + q * at; r = q * turn; }
    }
    WornFrame onChest, onHips;

    /// <summary>FindRig: the bones are still as the model came (standing straight).</summary>
    void BindWorn(Transform hips)
    {
        if (onChest.bone != chest) onChest.Bind(chest, transform);
        if (onHips.bone != hips) onHips.Bind(hips, transform);
    }

    /// <summary>A place on the back / chest (from the chest bone) or on the belt (from the hips), in the body's axes, as it is now.</summary>
    public void OnBody(bool belt, Vector3 at, Quaternion turn, out Vector3 pos, out Quaternion rot)
    {
        var f = belt ? onHips : onChest;
        if (f.bone == null) { pos = transform.TransformPoint(new Vector3(at.x, (belt ? 0.95f : 1.3f) + at.y, at.z)); rot = transform.rotation * turn; return; }
        f.Pose(at, turn, out pos, out rot);
    }

    // ---------------------------------------------------------------- what is in the hand

    Job job; float jobT, jobLen; int jobCount;
    ActorItem inHand, reaching;
    // the thing's place in the hand: from what it was when it was taken (or last changed) to what the item wants, over relT s
    Vector3 relPos, relPos0; Quaternion relRot = Quaternion.identity, relRot0 = Quaternion.identity, bodyRot0 = Quaternion.identity; float relAge = 1f, relT = 1f;
    bool relValid;
    // a thing being picked up from the world
    ActorItem fromWorld; Vector3 worldPos; Quaternion worldRot = Quaternion.identity;
    int handsFrame = -10; bool handsOnce;
    ActorPose lastPose; float poseSince; int poseCount;

    /// <summary>The thing in the right hand now: the hotbar's choice, or while switching still the old one / nothing yet.</summary>
    public ActorItem ItemInHand => inHand;
    /// <summary>Its hotbar slot (-1 = nothing in the hand).</summary>
    public int SlotInHand => inHand != null && Hotbar != null ? Hotbar.items.IndexOf(inHand) : -1;
    /// <summary>The chosen item is in the hand and (nearly) up: it can be used.</summary>
    public bool HandsReady => job == Job.Hold && inHand != null && Hotbar != null && inHand == Hotbar.Current && moveR.t >= moveR.T * 0.7f;
    /// <summary>s since the pose now held began.</summary>
    public float PoseTime => pose != null ? Time.time - poseSince : 0f;
    /// <summary>Switching items (or picking one up) right now.</summary>
    public bool HandsBusy => job != Job.Hold || moveR.Moving;
    /// <summary>Something was put away / taken out or picked up: (astronaut, item, true = taken). For sounds.</summary>
    public static event Action<AstronautController, ActorItem, bool> ItemHandled;

    ActorItem Wanted => pose != null ? null : Hotbar != null ? Hotbar.Current : null;

    void Begin(Job j, float len) { job = j; jobT = 0; jobLen = len; jobCount++; }

    /// <summary>Take <paramref name="item"/> (just added to the hotbar) from where it lies in the world: the hand reaches for it, the body bends
    /// down as far as it has to, and only then is it in the hand.</summary>
    public void PickUpFrom(ActorItem item, Vector3 pos, Quaternion rot) { fromWorld = item; worldPos = pos; worldRot = rot; }
    /// <summary>Not from the world after all (given by a menu): it comes from its place on the body.</summary>
    public void PickUpFromBody() { fromWorld = null; }

    void HandsFresh()
    {
        // first frame, or back from a ragdoll: nothing in the hands yet (a new astronaut comes with its item in hand)
        moveR.init = moveL.init = false;
        reaching = null; inHand = null; job = Job.Hold; relValid = false;
        if (!handsOnce) { inHand = Wanted; handsOnce = true; }
        reachW = reachT = 0; bodyAdd = bodyAddV = default;
    }

    bool drawing; float meetL = 1f;      // a thing is on its way from the body to its hold; how far the left hand goes with it
    /// <summary>LateUpdate, after the body's pose: what the hands do, the arms, and everything carried.</summary>
    void HandsUpdate()
    {
        float dt = Time.deltaTime;
        if (Time.frameCount - handsFrame > 2) HandsFresh();
        handsFrame = Time.frameCount;
        if (pose != null && pose == lastPose && pose.Length > 0 && Time.time - poseSince > pose.Length) pose = null;     // a gesture that ends by itself
        if (pose != lastPose) { lastPose = pose; poseSince = Time.time; poseCount++; }
        if (pose != null && (job != Job.Hold || inHand != null)) poseSince = Time.time;      // it begins once the hand is free
        if (inHand == null) inHand = null;          // destroyed (thrown, dropped): really nothing
        if (fromWorld == null) fromWorld = null;
        StepSwitch(dt);

        var item = inHand;
        var rt = new ActorItem.HandTarget(); var lt = new ActorItem.HandTarget();
        UpdateCarry(pose == null && job == Job.Hold ? item : null);
        var pr = new ActorItem.HandTarget(); var pl = new ActorItem.HandTarget();
        if (pose != null) pose.Targets(this, ref pr, ref pl);
        if (item != null) item.ArmTargets(this, ref rt, ref lt);
        else if (reaching != null) { reaching.ArmTargets(this, ref rt, ref lt); if (relValid = reaching.WorldModel != null) { reaching.PoseWorld(this); PlannedRel(reaching, rt); } }

        float T = 0;
        int mode = mantle.active ? 1 : sprintW > 0.3f && Parkour ? 2 : 0;
        if (job == Job.Hold)
        {
            if (item == null) { rt = pr; lt = pl; }
            ParkourHands(item, ref rt, ref lt);
            T = jobLen;
        }
        else
        {
            var thing = job == Job.Stow ? item : reaching;
            bool ok = PlaceOf(thing, out var place, out var placeRot, out var grip, out var hand);
            rt = new ActorItem.HandTarget
            {
                active = true, ik = true, position = WristForGrip(true, grip, hand * Vector3.forward, hand * Vector3.up),
                fingers = hand * Vector3.forward, thumb = hand * Vector3.up, hasPole = true,
                pole = ElbowFor(grip),
                // open on the way to it (widest about two thirds of the way), closing onto it at the end
                grip = job == Job.Stow ? thing.HoldGrip : Mathf.Lerp(0.03f, thing.HoldGrip, Mathf.InverseLerp(0.7f, 1f, jobT / jobLen)),
            };
            lt = pl;
            if (reachW > 0.02f && !lt.active) lt = HandOnKnee();
            if (mode == 1) { ParkourHands(item, ref rt, ref lt); jobT = jobLen; }
            T = jobLen;
            if (job == Job.Stow)
            {
                // it turns in the hand on the way so that it arrives as it is worn
                Quaternion iH = Quaternion.Inverse(hand);
                float k = MinJerk(jobT / jobLen);
                InHand(thing, iH * (place - grip), iH * placeRot, placeRot, k, false, out relPos, out relRot);
            }
        }
        if (mode != 0) T = 0.14f;

        int src = jobCount * 64 + poseCount * 7919 + mode * 16 + (rt.active ? 1 : 0) + rt.phase * 1048583;
        bool own = rt.blendTime > 0 && rt.phase != 0, fresh = src != moveR.source;
        MoveArm(armR, moveR, 1f, rt, src, own ? rt.blendTime : T, own || mode != 0);
        if (fresh && !own && mode == 0 && moveR.Moving && moveR.T > jobLen && T > 0) { jobLen = moveR.T; if (job == Job.Hold && relAge <= dt) relT = Mathf.Max(relT, jobLen * 0.8f); }     // a long way round: the job takes as long as the arm
        // the left hand on something the right one carries goes along with it
        bool both = item != null && item.PlacesItself && job == Job.Hold && mode == 0 && moveR.Moving && lt.active && lt.ik;
        if (fresh) drawing = job == Job.Hold && item != null && relAge <= dt;
        // while it is being drawn the left hand waits for it in front and meets it there, it doesn't follow it behind the back
        float meet = both && drawing ? Mathf.SmoothStep(0, 1, Mathf.InverseLerp(0.45f, 0.95f, moveR.t / moveR.T)) : 1f;
        meetL = both && drawing && moveR.t <= dt * 1.5f ? meet : Mathf.MoveTowards(meetL, meet, dt * 8f);
        if (both)
        {
            Vector3 lp = lt.position, lf = lt.fingers, lh = lt.thumb;
            Quaternion c = moveR.gotRot * Quaternion.Inverse(moveR.wantRot);
            lt.position = moveR.gotPos + c * (lt.position - moveR.wantPos); lt.fingers = c * lt.fingers; lt.thumb = c * lt.thumb;
            if (meetL < 1f) { lt.position = Vector3.Lerp(lp, lt.position, meetL); lt.fingers = Vector3.Slerp(lf, lt.fingers, meetL); lt.thumb = Vector3.Slerp(lh, lt.thumb, meetL); }
        }
        int srcL = (item != null && job == Job.Hold ? item.GetInstanceID() : 0) + poseCount * 7919 + mode * 16 + (lt.active ? 1 : 0) + lt.phase * 1048583;
        MoveArm(armL, moveL, -1f, lt, srcL, lt.blendTime > 0 ? lt.blendTime : mode != 0 ? 0.14f : both && drawing ? moveR.T : 0f, lt.blendTime > 0 || mode != 0);
        targetR = rt; targetL = lt;
        if (armR.upper != null) shoulderWas = transform.InverseTransformPoint(armR.upper.position);

        PlaceItem(item, dt);
        PlaceWorn(dt);
        KeepTurns();
    }

    // Which way the elbow goes for a hand at the belt, behind the back or on the ground: out and back, down when it is in front.
    Vector3 ElbowFor(Vector3 grip)
    {
        Vector3 l = transform.InverseTransformPoint(grip);
        float behind = Mathf.InverseLerp(0.15f, -0.15f, l.z), high = Mathf.InverseLerp(1.2f, 1.5f, l.y);
        Vector3 s = transform.InverseTransformPoint(armR.upper != null ? armR.upper.position : transform.position + Vector3.up * 1.4f);
        return transform.TransformPoint(s + new Vector3(0.45f, Mathf.Lerp(-0.25f, 0.35f, high), Mathf.Lerp(-0.25f, Mathf.Lerp(-0.5f, 0.1f, high), behind)));
    }

    void StepSwitch(float dt)
    {
        var want = Wanted;
        jobT += dt;
        if (mantle.active && job != Job.Hold) jobT = jobLen;
        switch (job)
        {
            case Job.Hold:
                if (inHand == null && want == null) return;
                if (inHand != null && (inHand != want || inHand.PutDownAt(out _, out _))) { StartStow(); return; }
                if (inHand == null) StartReach(want);
                return;
            case Job.Stow:
                if (inHand == null) { if (want != null) StartReach(want); else Begin(Job.Hold, 0.35f); return; }
                bool down = inHand.PutDownAt(out _, out _);
                if (inHand == want && !down) { relPos0 = relPos; relRot0 = relRot; bodyRot0 = Quaternion.Inverse(transform.rotation) * moveR.gotRot * relRot; relAge = 0; relT = 0.2f; Begin(Job.Hold, 0.24f); return; }   // changed their mind
                if (jobT < jobLen * 0.92f || down && reachMiss > 0.04f && jobT < jobLen + 0.3f) return;
                {
                    var it = inHand;
                    inHand = null; relValid = false;
                    it.WornFrom(moveR.gotPos + moveR.gotRot * relPos, moveR.gotRot * relRot);
                    ItemHandled?.Invoke(this, it, false);
                    it.OnStowed();
                    want = Wanted;
                    if (want != null) StartReach(want); else Begin(Job.Hold, 0.32f);
                }
                return;
            case Job.Reach:
                if (want == null) { reaching = null; Begin(Job.Hold, 0.3f); return; }
                if (reaching != want) { StartReach(want); return; }
                if (jobT < jobLen * 0.92f || fromWorld == reaching && reachMiss > 0.04f && jobT < jobLen + 0.35f) return;
                {
                    PlaceOf(reaching, out var place, out var placeRot, out _, out _);
                    inHand = reaching; reaching = null;
                    // it stays where it was in the hand's frame and is turned into its hold on the way up
                    Quaternion iH = Quaternion.Inverse(moveR.gotRot);
                    relPos = relPos0 = iH * (place - moveR.gotPos); relRot = relRot0 = iH * placeRot; bodyRot0 = Quaternion.Inverse(transform.rotation) * placeRot; relAge = 0; relValid = true;
                    bool low = fromWorld == inHand && reachW > 0.3f;
                    fromWorld = null;
                    float len = low ? 0.55f : inHand.DrawTime;
                    relT = len * 0.8f;
                    Begin(Job.Hold, len);
                    ItemHandled?.Invoke(this, inHand, true);
                }
                return;
        }
    }

    void StartStow()
    {
        relPos0 = relPos; relRot0 = relRot; bodyRot0 = Quaternion.Inverse(transform.rotation) * moveR.gotRot * relRot;
        PlaceOf(inHand, out _, out _, out var grip, out _);
        bool down = inHand.PutDownAt(out _, out _);
        Begin(Job.Stow, down ? 0.5f : Mathf.Clamp(0.13f + 0.28f * Vector3.Distance(grip, moveR.gotPos == Vector3.zero ? transform.TransformPoint(moveR.pos) : moveR.gotPos), 0.17f, 0.27f) * inHand.StowSlowness);
    }

    void StartReach(ActorItem want)
    {
        reaching = want; relValid = false;
        PlaceOf(want, out _, out _, out var grip, out _);
        float d = Vector3.Distance(grip, transform.TransformPoint(moveR.pos));
        bool world = fromWorld == want;
        Begin(Job.Reach, world ? 0.32f + 0.33f * BendFor(grip, out _) : Mathf.Clamp(0.1f + 0.3f * d, 0.13f, 0.24f));
    }

    // Where a thing is taken from / put back to, and how the hand takes it there: its place in the world (picking up, putting down) or on the body.
    bool PlaceOf(ActorItem it, out Vector3 pos, out Quaternion rot, out Vector3 grip, out Quaternion hand)
    {
        bool world = false;
        if (it == fromWorld && it != null) { pos = worldPos; rot = worldRot; world = true; }
        else if (it.PutDownAt(out pos, out rot)) world = true;
        else it.StowPlace(this, out pos, out rot);
        // the hand's hold of the thing: the item's own way of taking it, or simply as it is held in use
        Vector3 gl, fingers, thumb;
        if (!it.TakeHold(out gl, out fingers, out thumb))
        {
            var iR = Quaternion.Inverse(planRot);
            gl = iR * -planPos; fingers = iR * Vector3.forward; thumb = iR * Vector3.up;
        }
        grip = pos + rot * gl;
        if (!world) { hand = Quaternion.LookRotation(rot * fingers, Vector3.ProjectOnPlane(rot * thumb, rot * fingers)); return true; }
        // lying about: the hand comes from above, palm down (the thing is turned into its hold on the way up); the thumb goes along
        // the thing the way it is held, unless that would twist the arm round
        Vector3 along = Vector3.ProjectOnPlane(rot * thumb, Vector3.up), easy = -transform.right + transform.forward * 0.8f;
        if (along.sqrMagnitude < 0.05f) along = easy;
        if (Vector3.Angle(along, easy) > 115f) along = -along;
        along.Normalize();
        Vector3 palm = (Vector3.down + transform.forward * 0.25f).normalized;
        palm = Vector3.ProjectOnPlane(palm, along).normalized;
        hand = Quaternion.LookRotation(Vector3.Cross(along, palm), along);
        return false;
    }
    // the thing's pose in the hand as the item plans it (grip frame)
    Vector3 planPos; Quaternion planRot = Quaternion.identity;

    void PlannedRel(ActorItem it, in ActorItem.HandTarget rt)
    {
        var m = it.WorldModel.transform;
        Vector3 hp; Quaternion hr;
        if (it.PlacesItself && rt.active)
        {
            hr = Quaternion.LookRotation(rt.fingers, Vector3.ProjectOnPlane(rt.thumb, rt.fingers));
            float len = armR.finger != null ? Vector3.Distance(armR.finger.position, armR.wrist.position) : 0.09f;
            hp = rt.position + hr * Vector3.forward * len * 0.6f + Palm(true, hr) * 0.02f;
        }
        else HandFrame(true, out hp, out hr);
        planPos = Quaternion.Inverse(hr) * (m.position - hp); planRot = Quaternion.Inverse(hr) * m.rotation;
    }

    // A thing on its way from one place in the hand to another (k): the point of it that is held slides along it, and it turns about that point.
    // Things with a turn of their own (ActorItem.StowTurn) follow that, whatever the hand does.
    void InHand(ActorItem it, Vector3 p1, Quaternion r1, Quaternion world1, float k, bool draw, out Vector3 p, out Quaternion r)
    {
        Vector3 held = Vector3.Lerp(Quaternion.Inverse(relRot0) * -relPos0, Quaternion.Inverse(r1) * -p1, k);
        if (it.StowTurn(this, draw ? k : 1f - k, out var turn))
        {
            // what the start and the end differ from that path dies out on the way
            it.StowTurn(this, draw ? 0f : 1f, out var t0); it.StowTurn(this, draw ? 1f : 0f, out var t1);
            r = Quaternion.Inverse(moveR.gotRot) * turn * Quaternion.Slerp(Quaternion.Inverse(t0) * transform.rotation * bodyRot0, Quaternion.Inverse(t1) * world1, k);
        }
        else r = Quaternion.Slerp(relRot0, r1, k);
        p = -(r * held);
    }

    // The thing in the hand: where the item puts it, but never anywhere else than in the hand while the hand is on its way.
    void PlaceItem(ActorItem item, float dt)
    {
        if (item == null) return;
        var model = item.WorldModel;
        if (job == Job.Hold)
        {
            item.PoseWorld(this);
            if (item == null || inHand != item || item.WorldModel == null) { inHand = item != null && item.WorldModel != null ? inHand : null; return; }   // thrown just now
            model = item.WorldModel;
            if (!model.activeSelf) model.SetActive(true);
            var m = model.transform;
            Vector3 p = m.position; Quaternion r = m.rotation;
            if (item.PlacesItself && moveR.Moving)
            {
                Quaternion c = moveR.gotRot * Quaternion.Inverse(moveR.wantRot);
                p = moveR.gotPos + c * (p - moveR.wantPos); r = c * r;
            }
            Quaternion iH = Quaternion.Inverse(moveR.gotRot);
            Vector3 rp = iH * (p - moveR.gotPos); Quaternion rr = iH * r;
            relAge += dt;
            bool set = relValid && relAge < relT;
            if (set)
            {
                float k = MinJerk(relAge / relT);
                InHand(item, rp, rr, r, k, true, out rp, out rr);
            }
            relPos = rp; relRot = rr; relValid = true; planPos = rp; planRot = rr;
            if (set || item.PlacesItself && moveR.Moving) m.SetPositionAndRotation(moveR.gotPos + moveR.gotRot * rp, moveR.gotRot * rr);
        }
        else if (model != null)
        {
            if (!model.activeSelf) model.SetActive(true);
            model.transform.SetPositionAndRotation(moveR.gotPos + moveR.gotRot * relPos, moveR.gotRot * relRot);
        }
    }

    // Everything else that is carried hangs where it lives on the body (settling there from where the hand let go of it).
    void PlaceWorn(float dt)
    {
        if (Hotbar == null) return;
        for (int i = 0; i < Hotbar.items.Count; i++)
        {
            var it = Hotbar.items[i];
            if (it == null || it == inHand || it.WorldModel == null) continue;
            var g = it.WorldModel;
            if (it == fromWorld) { if (!g.activeSelf) g.SetActive(true); g.transform.SetPositionAndRotation(worldPos, worldRot); continue; }
            bool show = it.Worn(this, dt, out var p, out var r);
            if (g.activeSelf != show) g.SetActive(show);
            if (show) g.transform.SetPositionAndRotation(p, r);
        }
    }

    // ---------------------------------------------------------------- the body goes along

    float reachW, reachT, reachMiss, bendDeg, bendDrop, bendMore; Vector2 bendShift;
    Bearing bodyAdd, bodyAddV;

    // How far down (0 .. 1) the body has to go so that the right arm reaches a place: hips sink and the back bends together.
    // Farther away the hips go forward as well, one foot stepping out under them (HandsShift).
    const float MaxDrop = 0.58f, MaxBend = 76f, MaxShift = 0.5f;
    float BendFor(Vector3 place, out Vector2 shift)
    {
        Vector3 l = transform.InverseTransformPoint(place);
        Vector2 d = new Vector2(l.x - 0.16f, l.z);
        shift = d.normalized * Mathf.Clamp(d.magnitude - 0.5f, 0, MaxShift) * Mathf.InverseLerp(1.1f, 0.6f, l.y);
        shift.y = Mathf.Max(shift.y, 0);
        l.x -= shift.x; l.z -= shift.y;
        float reach = ArmReach(true, out _) * 0.96f + 0.06f, lo = 0, hi = 1;
        float Miss(float u)
        {
            float b = MaxBend * u * Mathf.Deg2Rad;
            return new Vector3(l.x - 0.18f, l.y - (0.95f - MaxDrop * u + 0.46f * Mathf.Cos(b)), l.z - 0.46f * Mathf.Sin(b)).magnitude - reach;
        }
        if (Miss(0) <= 0) return 0;
        for (int i = 0; i < 7; i++) { float c = (lo + hi) * 0.5f; if (Miss(c) > 0) lo = c; else hi = c; }
        return hi;
    }

    /// <summary>How far the hips sink for the hands' sake (reaching to the ground, a pose), m: added to the crouch before the legs' IK.</summary>
    float HandsDrop => Mathf.Max(0, bendDrop * reachW + bodyAdd.drop) * (1f - Crouch * 0.8f);

    /// <summary>Added to the hips / a foot (world, level): a step towards something out of reach; the left foot goes, a little farther than the hips.</summary>
    Vector3 HandsShift => reachW > 0 ? transform.TransformDirection(new Vector3(bendShift.x, 0, bendShift.y)) * (reachW * (1f - MoveBlend)) : Vector3.zero;
    // (the whole way at once, so that the foot makes one step of it)
    Vector3 HandsStep => reachLow ? transform.TransformDirection(new Vector3(bendShift.x, 0, bendShift.y)) * (1.45f * (1f - MoveBlend)) : Vector3.zero;
    bool reachLow; Vector3 shoulderWas = new Vector3(0.18f, 1.41f, 0);

    // Not every body's clips move every bone (the feminine ones leave the spine alone): a bone the Animator didn't write is still as we left
    // it last frame, and turning it again would add up. Those go back to what they were before we turned them.
    readonly Transform[] turned = new Transform[5]; readonly Quaternion[] turnedFrom = new Quaternion[5], turnedTo = new Quaternion[5]; bool turnedInit;
    void UndoTurns()
    {
        Transform torso = chest != null ? chest.parent : null;
        for (int i = 0; i < turned.Length; i++)
        {
            var b = i == 0 ? chest : i == 1 ? torso : i == 2 ? (torso != null ? torso.parent : null) : i == 3 ? (armL?.upper != null ? armL.upper.parent : null) : armR?.upper != null ? armR.upper.parent : null;
            if (b != null && b == turned[i] && turnedInit && Same(b.localRotation, turnedTo[i])) b.localRotation = turnedFrom[i];
            turned[i] = b;
            if (b != null) turnedFrom[i] = b.localRotation;
        }
    }
    void KeepTurns() { for (int i = 0; i < turned.Length; i++) if (turned[i] != null) turnedTo[i] = turned[i].localRotation; turnedInit = true; }
    static bool Same(Quaternion a, Quaternion b) => a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;

    /// <summary>LateUpdate before the legs: what the body adds for the hands.</summary>
    void HandsBody()
    {
        float dt = Time.deltaTime;
        UndoTurns();
        bool low = job == Job.Reach && fromWorld == reaching && reaching != null || job == Job.Stow && inHand != null && inHand.PutDownAt(out _, out _);
        reachLow = low;
        if (low)
        {
            PlaceOf(job == Job.Reach ? reaching : inHand, out _, out _, out var grip, out _);
            float u = BendFor(grip, out var shift);
            bendShift = Vector2.Lerp(bendShift, shift, reachW < 0.02f ? 1f : 1f - Mathf.Exp(-dt * 10f));
            // still too far for the arm (the ground falls away, a short body): farther down. (From where the shoulder was drawn last: here, before the
            // gait, the bones are still as the Animator left them, standing.)
            if (jobT > jobLen * 0.5f) bendMore = Mathf.Clamp(bendMore + (Vector3.Distance(transform.TransformPoint(shoulderWas), targetR.position) - ArmReach(true, out _) * 0.97f) * dt * 10f * Mathf.InverseLerp(0.75f, 1f, reachW), 0, 0.35f);
            u = Mathf.Min(u + bendMore, 1.25f);
            bendDeg = MaxBend * u; bendDrop = MaxDrop * u;
            reachMiss = Vector3.Distance(moveR.gotPos, grip);
        }
        // no faster down or up than a body falls (a minimum-jerk move over d in T peaks at 5.8 d / T^2: here ~8 m/s2)
        reachT = Mathf.MoveTowards(reachT, low ? 1f : 0f, dt / Mathf.Clamp(Mathf.Sqrt(bendDrop * 0.72f), 0.3f, 0.65f));
        reachW = MinJerk(reachT);
        if (reachW < 1e-3f && !low) { reachW = reachT = 0; bendMore = 0; }
        var b = new Bearing { rate = 11f };
        if (pose != null) pose.Body(this, ref b);
        else if (inHand != null && job == Job.Hold) inHand.Body(this, ref b);
        float ts = 2f / Mathf.Max(b.rate, 1f);
        void S(ref float x, ref float v, float to) => x = Mathf.SmoothDamp(x, to, ref v, ts, Mathf.Infinity, dt);
        S(ref bodyAdd.lean, ref bodyAddV.lean, b.lean); S(ref bodyAdd.twist, ref bodyAddV.twist, b.twist); S(ref bodyAdd.side, ref bodyAddV.side, b.side);
        S(ref bodyAdd.nod, ref bodyAddV.nod, b.nod); S(ref bodyAdd.headTurn, ref bodyAddV.headTurn, b.headTurn); S(ref bodyAdd.drop, ref bodyAddV.drop, b.drop);
    }

    /// <summary>How far the hands' body language moves the eye now (body frame): taken out where an aim is worked out from the eye and must not depend on it.</summary>
    public Vector3 EyeSway { get; private set; }

    /// <summary>LateUpdate after the hips and legs, before the eye follows the head: the back bends, the shoulders turn, the head goes along.</summary>
    void HandsLean()
    {
        if (chest == null) return;
        Vector3 R = transform.right, U = transform.up, F = transform.forward, eye0 = head != null ? head.position : Vector3.zero;
        float bend = bendDeg * reachW + bodyAdd.lean;
        if (Mathf.Abs(bend) > 0.05f)
        {
            // over the whole spine (chest, torso, abdomen), the head stays up to look at the thing
            Transform torso = chest.parent, abdomen = torso != null ? torso.parent : null;
            var q = Quaternion.AngleAxis(bend / 3f, R);
            if (abdomen != null) abdomen.rotation = q * abdomen.rotation;
            if (torso != null) torso.rotation = q * torso.rotation;
            chest.rotation = q * chest.rotation;
            if (neck != null) neck.rotation = Quaternion.AngleAxis(-bend * 0.55f, R) * neck.rotation;
        }
        if (Mathf.Abs(bodyAdd.twist) > 0.05f || Mathf.Abs(bodyAdd.side) > 0.05f)
        {
            var q = Quaternion.AngleAxis(bodyAdd.twist, U) * Quaternion.AngleAxis(-bodyAdd.side, F);
            chest.rotation = q * chest.rotation;
            if (neck != null) neck.rotation = Quaternion.Slerp(Quaternion.identity, Quaternion.Inverse(q), 0.8f) * neck.rotation;
        }
        if (head != null && (Mathf.Abs(bodyAdd.nod) > 0.05f || Mathf.Abs(bodyAdd.headTurn) > 0.05f))
            head.rotation = Quaternion.AngleAxis(bodyAdd.headTurn, U) * Quaternion.AngleAxis(bodyAdd.nod, R) * head.rotation;
        if (head != null) EyeSway = Vector3.Lerp(EyeSway, transform.InverseTransformDirection(head.position - eye0 - U * bodyAdd.drop), 1 - Mathf.Exp(-Time.deltaTime * 14f));   // as FollowHead
    }

    // Bent down to the ground: the left hand on the left knee.
    Vector3 kneeAt, kneeAtV; int kneeFrame = -10;
    ActorItem.HandTarget HandOnKnee()
    {
        if (legL.lower == null) return default;
        // the knee comes up fast as the leg bends: the hand goes for it as if it started from rest, and has caught up when it gets there
        Vector3 F = transform.forward, at = transform.InverseTransformPoint(legL.lower.position);
        if (Time.frameCount - kneeFrame > 2) { kneeAt = at; kneeAtV = Vector3.zero; }
        kneeFrame = Time.frameCount;
        kneeAt = Vector3.SmoothDamp(kneeAt, at, ref kneeAtV, 0.09f, Mathf.Infinity, Time.deltaTime);
        Vector3 knee = transform.TransformPoint(kneeAt) + transform.up * 0.05f + F * 0.02f;
        return new ActorItem.HandTarget
        {
            active = true, ik = true, position = knee + transform.up * 0.03f - F * 0.07f, fingers = (F - transform.up * 0.35f).normalized, thumb = transform.right, grip = 0.3f,
            animBlend = 1f - Mathf.Clamp01(bendDrop / 0.3f), blendTime = 0.45f,       // (the move there does the easing; a weight growing with the bend threw the hand at it)
            hasPole = true, pole = armL.upper.position - transform.right * 0.4f - transform.up * 0.2f - F * 0.1f,
        };
    }

    // ---------------------------------------------------------------- helpers for poses and items

    /// <summary>A hand target from the arm's own angles: directions of the upper arm, the forearm, the fingers and the thumb in the body's
    /// frame with x pointing outwards on that arm's side (so one pose does for either arm and every body size).</summary>
    public ActorItem.HandTarget ArmPose(bool right, Vector3 upper, Vector3 fore, Vector3 fingers, Vector3 thumb, float grip)
    {
        var arm = right ? armR : armL;
        float sx = right ? 1f : -1f;
        Vector3 W(Vector3 d) => transform.TransformDirection(new Vector3(d.x * sx, d.y, d.z)).normalized;
        Vector3 s = arm.upper != null ? arm.upper.position : transform.position + Vector3.up * 1.4f;
        float l1 = arm.upper != null && arm.lower != null ? Vector3.Distance(arm.upper.position, arm.lower.position) : 0.2f, l2 = arm.lower != null && arm.wrist != null ? Vector3.Distance(arm.lower.position, arm.wrist.position) : 0.24f;
        Vector3 e = s + W(upper) * l1, w = e + W(fore) * l2, mid = Vector3.Project(e - s, w - s) + s;
        Vector3 off = e - mid;
        return new ActorItem.HandTarget
        {
            active = true, ik = true, position = w, fingers = W(fingers), thumb = W(thumb), grip = grip,
            hasPole = true, pole = off.sqrMagnitude > 1e-6f ? mid + off.normalized * 0.4f : e + W(new Vector3(0.5f, -1, 0)) * 0.3f,
        };
    }

    /// <summary>Shoulder joint of an arm, world.</summary>
    public Vector3 ShoulderPosition(bool right) { var arm = right ? armR : armL; return arm.upper != null ? arm.upper.position : transform.position + Vector3.up * 1.4f; }
    /// <summary>Tip of the middle finger (straight hand) from the wrist, m.</summary>
    public float HandLength(bool right)
    {
        var arm = right ? armR : armL;
        if (arm.wrist == null || arm.fingers == null || arm.fingers[1][3] == null) return 0.15f;
        float l = Vector3.Distance(arm.wrist.position, arm.fingers[1][0].position);
        for (int k = 0; k < 3; k++) l += Vector3.Distance(arm.fingers[1][k].position, arm.fingers[1][k + 1].position);
        return l;
    }
}
