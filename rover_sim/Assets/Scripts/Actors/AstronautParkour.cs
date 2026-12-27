using UnityEngine;

/// <summary>
/// Parkour mode of the astronaut (part of <see cref="AstronautController"/>).
///
/// Turned on (and off again) by a gesture: jump, look down (pitch past <see cref="parkourLookDown"/>) and tap Ctrl
/// three times before landing. While it is on:
///   - faster walking, much faster sprinting, higher jumps, more air control;
///   - sprinting (above ~half the sprint speed, forwards): the run grows into a cartoon sprint: the same gait
///     (AstronautGait.cs) with a longer flight, heel kick up behind, high knee drive; pelvis and chest lean into it and
///     twist against each other; fists pump from behind the hip to chin height (<see cref="SprintArm"/>);
///   - mantling: in the air, moving forward into a wall whose top is within <see cref="mantleReach"/> of the feet
///     (and there is room to stand on it), the astronaut climbs on top: CharacterController off, the body follows
///     keyframes (reach, pull up hugging the wall, chest over the edge with straight arms, lead knee up onto the top,
///     step through and stand) on a spline; hands planted on the edge until they can't reach, lead foot pushes on the
///     wall face then steps onto the top, the trail leg hangs, then follows.
/// </summary>
public partial class AstronautController
{
    [Header("Parkour (jump, look down, Ctrl x3 in the air)")]
    public float parkourWalkSpeed = 2.0f;
    public float parkourRunSpeed = 7.0f;
    public float parkourJumpHeight = 1.1f;
    public float parkourAcceleration = 14f;
    [Tooltip("Share of the ground acceleration available in the air")]
    public float parkourAirControl = 0.35f;
    [Tooltip("Look this far down (deg) for the Ctrl taps to count")]
    public float parkourLookDown = 50f;
    [Tooltip("Highest ledge above the feet that can be mantled (m)")]
    public float mantleReach = 2.0f;
    [Tooltip("Lowest ledge above the feet worth mantling (lower ones are stepped or jumped onto)")]
    public float mantleMin = 0.3f;

    /// <summary>Parkour mode is on.</summary>
    public bool Parkour { get; private set; }
    public event System.Action<bool> ParkourChanged;
    /// <summary>True while climbing onto a ledge.</summary>
    public bool Mantling => mantle.active;
    /// <summary>Number of mantles finished, and the height of the last one (tests).</summary>
    public int MantleCount { get; private set; }
    public float LastMantleHeight { get; private set; }
    /// <summary>0 walking .. 1 running (this frame's blend).</summary>
    public float RunBlend { get; private set; }

    float WalkSpeed => Parkour ? parkourWalkSpeed : walkSpeed;
    float RunSpeed => Parkour ? parkourRunSpeed : runSpeed;
    float JumpHeight => Parkour ? parkourJumpHeight : jumpHeight;
    float Acceleration => Parkour ? parkourAcceleration : acceleration;
    float AirControl => Parkour ? parkourAirControl : 0.15f;

    public void SetParkour(bool on)
    {
        if (Parkour == on) return;
        Parkour = on;
        ParkourChanged?.Invoke(on);
        if (IsControlled) SimMenu.Notify(on ? "PARKOUR MODE ON" : "PARKOUR MODE OFF");
        Debug.Log($"[{name}] parkour mode {(on ? "on" : "off")}");
    }

    // ---------------------------------------------------------------- gesture

    bool crouchWas; int gestureTaps;

    // Called every frame after the keys are read; Grounded is still last frame's.
    void ParkourGesture()
    {
        bool tap = crouchHeld && !crouchWas;
        crouchWas = crouchHeld;
        if (Grounded || mantle.active) { gestureTaps = 0; return; }
        if (!tap || pitch < parkourLookDown) return;
        if (++gestureTaps >= 3) { gestureTaps = 0; SetParkour(!Parkour); }
    }

    // ---------------------------------------------------------------- mantle

    struct MantleState
    {
        public bool active, handsOff;
        public float t, duration, height, exitSpeed;
        public Vector3 start, target, fwd, right, edge;
        // keyframes of the root (feet point): u, height above the edge, distance past the wall face, body lean (deg)
        public float[] kU, kH, kD, kLean;
        // feet: lead (right) foot on the wall face, then on the top; trail (left) foot on the top
        public Vector3 leadWall, leadTop, trailTop, standR, standL;
    }
    MantleState mantle;
    float mantleCooldown;
    readonly RaycastHit[] mantleHits = new RaycastHit[16];
    readonly Collider[] mantleOverlaps = new Collider[16];

    // Something to climb on: not us, not a trigger, not moving (rigid bodies, the rovers).
    bool Climbable(Collider c) =>
        c != null && c != cc && !c.isTrigger && !c.transform.IsChildOf(transform)
        && (c.attachedRigidbody == null || c.attachedRigidbody.isKinematic) && c.attachedArticulationBody == null;

    bool RoomFor(Vector3 feet)
    {
        float r = cc.radius * 0.95f;
        int n = Physics.OverlapCapsuleNonAlloc(feet + Vector3.up * (r + 0.06f), feet + Vector3.up * (standHeight - r), r, mantleOverlaps, ~0, QueryTriggerInteraction.Ignore);
        for (int i = 0; i < n; i++) if (Climbable(mantleOverlaps[i])) return false;
        return true;
    }

    // Highest walkable surface under the vertical line at p between yLow and yHigh, or NaN.
    float TopAt(Vector3 p, float yLow, float yHigh)
    {
        Vector3 o = new Vector3(p.x, yHigh, p.z);
        int n = Physics.RaycastNonAlloc(o, Vector3.down, mantleHits, yHigh - yLow, ~0, QueryTriggerInteraction.Ignore);
        float best = float.NaN;
        for (int i = 0; i < n; i++)
        {
            var h = mantleHits[i];
            if (!Climbable(h.collider) || h.normal.y < 0.7f) continue;
            if (float.IsNaN(best) || h.point.y > best) best = h.point.y;
        }
        return best;
    }

    static readonly float[] WallProbeHeights = { 1.5f, 1.0f, 0.5f };

    void TryStartMantle()
    {
        if (mantle.active || Time.time < mantleCooldown) return;
        Vector3 feet = transform.position, fwd = transform.forward, up = Vector3.up;
        float r = cc.radius;

        // a wall in front, at knee, chest or head height
        bool found = false; RaycastHit wall = default;
        foreach (float hgt in WallProbeHeights)
        {
            int n = Physics.SphereCastNonAlloc(feet + up * hgt, r * 0.5f, fwd, mantleHits, r + 0.45f, ~0, QueryTriggerInteraction.Ignore);
            for (int i = 0; i < n; i++)
            {
                var h = mantleHits[i];
                if (!Climbable(h.collider) || h.distance <= 0 || Mathf.Abs(h.normal.y) > 0.5f) continue;
                Vector3 nh = Vector3.ProjectOnPlane(h.normal, up).normalized;
                if (Vector3.Dot(-nh, fwd) < 0.5f) continue;   // facing it
                if (!found || h.distance < wall.distance) { wall = h; found = true; }
            }
            if (found) break;
        }
        if (!found) return;

        // its top: just behind the face, within reach, nothing above the reach (too tall)
        Vector3 into = -Vector3.ProjectOnPlane(wall.normal, up).normalized;
        Vector3 probe = wall.point + into * 0.2f;
        float yHigh = feet.y + mantleReach + 0.1f;
        if (Physics.CheckSphere(new Vector3(probe.x, yHigh, probe.z), 0.05f, ~0, QueryTriggerInteraction.Ignore)) return;
        float top = TopAt(probe, feet.y + mantleMin * 0.5f, yHigh);
        if (float.IsNaN(top)) return;
        float height = top - feet.y;
        if (height < mantleMin || height > mantleReach) return;

        // where the feet end up: on the top, a body width past the edge, standing room (edge in line with the body)
        Vector3 edge = feet + into * Vector3.Dot(wall.point - feet, into);
        edge.y = top;
        Vector3 target = edge + into * (r + 0.12f);
        float t2 = TopAt(target, top - 0.25f, top + 0.4f);
        if (float.IsNaN(t2)) return;                // a thin wall or a gap: nothing to stand on
        target.y = t2 + 0.02f;
        if (!RoomFor(target)) return;
        // and room to come up in front of the wall (head clearance over the edge)
        Vector3 rise = new Vector3(feet.x, top + 0.05f, feet.z);
        if (!RoomFor(rise)) return;

        mantle = PlanMantle(feet, edge, into, target, height);
        cc.enabled = false;
        Grounded = false;
        fallSpeed = 0;
    }

    // The keyframes of one mantle, from where it starts and the body's own proportions.
    MantleState PlanMantle(Vector3 feet, Vector3 edge, Vector3 into, Vector3 target, float height)
    {
        Vector3 up = Vector3.up, right = Vector3.Cross(up, into).normalized;
        float legLen = LegLength > 0.3f ? LegLength : 0.85f;
        float armLen = ArmLength(armR) > 0.2f ? ArmLength(armR) : 0.55f;
        float torso = armR.upper != null && legL.upper != null ? Vector3.Distance((armR.upper.position + armL.upper.position) * 0.5f, HipCenter) : 0.5f;
        float hipH = legLen + ankleH;

        float h0 = feet.y - edge.y, d0 = Vector3.Dot(feet - edge, into);
        // pulled up hugging the wall until the arms are straight under the shoulders, chest leaning over the edge
        float h1 = h0 < -0.6f ? -0.6f : h0 - 0.08f;
        float lean1 = Mathf.Acos(Mathf.Clamp((armLen * 0.97f - (h1 + hipH)) / Mathf.Max(torso, 0.2f), -1f, 1f)) * Mathf.Rad2Deg;
        lean1 = Mathf.Clamp(lean1, 15f, 65f);
        float d1 = Mathf.Max(d0, -0.17f);
        // hips over the edge, lead knee up on the top
        float h2 = Mathf.Max(-0.28f, h1 + 0.12f), d2 = 0.12f;
        float h3 = target.y - edge.y, d3 = Vector3.Dot(target - edge, into);

        Vector3 P(float d, float y, float lat) => edge + into * d + up * y + right * lat;
        var m = new MantleState
        {
            active = true, t = 0,
            duration = Mathf.Lerp(0.5f, 0.85f, Mathf.InverseLerp(0.2f, 1.8f, -h0)),
            height = height,
            exitSpeed = Mathf.Min(Vector3.ProjectOnPlane(planarVel, up).magnitude, RunSpeed * 0.5f),
            start = feet, target = target, fwd = into, right = right, edge = edge,
            kU = new[] { 0f, 0.4f, 0.72f, 1f },
            kH = new[] { h0, h1, h2, h3 },
            kD = new[] { d0, d1, d2, d3 },
            kLean = new[] { 8f, lean1, 32f, 3f },
            leadWall = P(-0.07f, Mathf.Clamp(h1 + 0.4f, h0 + 0.15f, -0.15f), 0.11f),
            leadTop = P(0.22f, ankleH, 0.11f),
            trailTop = P(0.08f, ankleH, -0.11f),
            standR = target + right * 0.11f - into * 0.05f + up * ankleH,
            standL = target - right * 0.11f + into * 0.05f + up * ankleH,
        };
        Debug.Log($"[{name}] mantle {height:0.00} m: start {h0:0.00} below the edge, {-d0:0.00} in front; pull to {h1:0.00} leaning {lean1:0} deg; {m.duration:0.00} s");
        return m;
    }

    void UpdateMantle()
    {
        var m = mantle;
        m.t += Time.deltaTime / m.duration;
        float u = Mathf.Clamp01(m.t);
        float h = Spline(u, m.kU, m.kH, 0f);
        float d = Spline(u, m.kU, m.kD, m.exitSpeed * m.duration * 0.5f);
        Vector3 p = m.edge + m.fwd * d + Vector3.up * h;
        Vector3 before = transform.position;
        transform.position = p;
        Velocity = Time.deltaTime > 0 ? (p - before) / Time.deltaTime : Vector3.zero;
        Grounded = false;
        if (u >= 1f)
        {
            m.active = false;
            cc.enabled = true;
            planarVel = m.fwd * m.exitSpeed;
            fallSpeed = -2f;
            Grounded = true; wasGrounded = true; airTime = 0;
            MantleCount++; LastMantleHeight = m.height;
            mantleCooldown = Time.time + 0.25f;
        }
        mantle = m;
    }

    /// <summary>How far through the mantle (0..1; tests).</summary>
    public float MantleProgress => mantle.active ? Mathf.Clamp01(mantle.t) : 0f;
    float MantleT => Mathf.Clamp01(mantle.t);
    float MantleLean => mantle.active ? Spline(MantleT, mantle.kU, mantle.kLean, 0f) : 0f;

    // Hermite spline through keys (v at times t), Catmull-Rom tangents, given slope at the end.
    static float Spline(float u, float[] t, float[] v, float endSlope)
    {
        int n = t.Length, i = 0;
        while (i < n - 2 && u > t[i + 1]) i++;
        float t0 = t[i], t1 = t[i + 1], dt = t1 - t0;
        float s = Mathf.Clamp01((u - t0) / dt);
        float m0 = i > 0 ? (v[i + 1] - v[i - 1]) / (t[i + 1] - t[i - 1]) : (v[1] - v[0]) / (t[1] - t[0]) * 0.5f;
        float m1 = i + 2 < n ? (v[i + 2] - v[i]) / (t[i + 2] - t[i]) : endSlope;
        float s2 = s * s, s3 = s2 * s;
        return (2 * s3 - 3 * s2 + 1) * v[i] + (s3 - 2 * s2 + s) * dt * m0 + (-2 * s3 + 3 * s2) * v[i + 1] + (s3 - s2) * dt * m1;
    }

    static Vector3 Bezier(Vector3 a, Vector3 b, Vector3 c, Vector3 d, float s)
    {
        float r = 1 - s;
        return r * r * r * a + 3 * r * r * s * b + 3 * r * s * s * c + s * s * s * d;
    }

    static float Smooth(float x) { x = Mathf.Clamp01(x); return x * x * (3 - 2 * x); }

    // Where a foot goes during the mantle (side +1 = right = lead leg). 'clip' = the animation's foot, blended out first.
    Vector3 MantleFoot(float side, Vector3 clip)
    {
        var m = mantle;
        float u = MantleT;
        Vector3 up = Vector3.up;
        if (side > 0)
        {
            if (u < 0.15f) return Vector3.Lerp(clip, m.leadWall, Smooth(u / 0.15f));                      // foot finds the wall
            if (u < 0.4f) return m.leadWall;                                                                 // pushes on it
            if (u < 0.64f)                                                                                   // knee up onto the top
                return Bezier(m.leadWall, m.leadWall + up * 0.45f - m.fwd * 0.05f, m.leadTop + up * 0.35f - m.fwd * 0.1f, m.leadTop, Smooth((u - 0.4f) / 0.24f));
            if (u < 0.86f) return m.leadTop;
            return Vector3.Lerp(m.leadTop, m.standR, Smooth((u - 0.86f) / 0.14f));
        }
        Vector3 hang = transform.position + up * (ankleH + 0.18f) - m.fwd * 0.12f - m.right * 0.1f;   // dangles, knee bent
        if (u < 0.5f) return Vector3.Lerp(clip, hang, Smooth(u / 0.15f));
        if (u < 0.78f)
            return Bezier(hang, hang + up * 0.3f, m.trailTop + up * 0.4f - m.fwd * 0.15f, m.trailTop, Smooth((u - 0.5f) / 0.28f));
        return Vector3.Lerp(m.trailTop, m.standL, Smooth((u - 0.78f) / 0.22f));
    }

    // Both hands on the edge, palms down, fingers over the top, elbows out; let go once the shoulders are too far above.
    void MantleHands(ref ActorItem.HandTarget rt, ref ActorItem.HandTarget lt)
    {
        var m = mantle;
        float u = MantleT, armLen = ArmLength(armR) > 0.2f ? ArmLength(armR) : 0.55f;
        ActorItem.HandTarget Hand(Arm arm, float side)
        {
            Vector3 pos = m.edge + m.fwd * 0.05f + Vector3.up * 0.05f + m.right * side * 0.2f;
            Vector3 shoulder = arm.upper != null ? arm.upper.position : transform.position + Vector3.up * 1.45f;
            return new ActorItem.HandTarget
            {
                active = true, ik = true, grip = 0.35f,
                position = pos,
                fingers = (m.fwd - Vector3.up * 0.2f).normalized, thumb = -m.right * side,
                hasPole = true,
                pole = shoulder + m.right * side * 0.5f - m.fwd * 0.2f,
            };
        }
        if (!m.handsOff && (u > 0.8f || u > 0.35f && armR.upper != null &&
            Vector3.Distance(armR.upper.position, m.edge + Vector3.up * 0.05f) > armLen * 1.12f))
            mantle.handsOff = true;
        if (mantle.handsOff) { rt.active = false; lt.active = false; return; }   // the arms swing back with the animation
        rt = Hand(armR, 1f); lt = Hand(armL, -1f);
    }

    // ---------------------------------------------------------------- sprint (procedural cartoon run)

    [Header("Parkour sprint (procedural)")]
    [Tooltip("Forward lean at full sprint, deg (40 % pelvis, 60 % chest)")]
    public float sprintLean = 30f;
    [Tooltip("Hips up in the flight phase / down in stance, m")]
    public float sprintBounce = 0.06f;
    [Tooltip("Height of the knee-drive control point of the swing foot, m")]
    public float sprintKnee = 0.62f;
    [Tooltip("Height of the heel-kick control point of the swing foot, m")]
    public float sprintKick = 0.7f;
    [Tooltip("Seconds per stride (both legs) at full sprint speed")]
    public float sprintPeriod = 0.5f;

    float sprintW;
    const float ankleH = 0.03f;
    /// <summary>0 = the ordinary run .. 1 = the sprint (tests).</summary>
    public float SprintBlend => sprintW;
    /// <summary>Stride cycle, 0 = left foot strikes (tests).</summary>
    public float SprintPhase => Mathf.Repeat(gaitPhase - swingShare, 1f);
    float ArmBlendRate => mantle.active ? 8f : 6f;

    static float Len(Transform a, Transform b) => a != null && b != null ? Vector3.Distance(a.position, b.position) : 0f;
    float LegLength => Len(legL.upper, legL.lower) + Len(legL.lower, legL.end);
    static float ArmLength(Arm a) => Len(a.upper, a.lower) + Len(a.lower, a.wrist);
    Vector3 HipCenter => (legL.upper.position + legR.upper.position) * 0.5f;
    /// <summary>Foot (ankle) of the body model, world (tests).</summary>
    public Vector3 FootPosition(bool right) { var l = right ? legR : legL; return l.foot != null ? l.foot.position : transform.position; }

    // Sprint arm: the fist pumps from behind the hip (elbow open) to chin height (elbow tight, crossing towards the middle),
    // against the legs: right fist forward as the left foot strikes. Turned bone by bone from the shoulder, in the chest's frame.
    void SprintArm(Arm arm, float side, float w, Quaternion chestW)
    {
        if (arm.upper == null || arm.lower == null || arm.wrist == null) return;
        Vector3 R = chestW * Vector3.right, U = chestW * Vector3.up, F = chestW * Vector3.forward;
        float ph = SprintPhase + phaseOff;
        float Pump(float turns) { float x = Mathf.Cos(2f * Mathf.PI * turns) * side; return x * (1.35f - 0.35f * x * x); }   // punchier than a sine, no kink
        float c = Pump(ph - 0.02f), k = (Pump(ph - 0.07f) + 1f) * 0.5f;       // the forearm comes a little after the upper arm
        // upper arm -70 (behind) .. 80 deg (in front). Seen from inside the head the front fist stops at chest height,
        // peeking in at the bottom instead of punching through the middle of the view
        float fp = IsControlled && view == ViewMode.FirstPerson ? 1f : 0f;
        float a = 4f + (c > 0 ? Mathf.Lerp(74f, 50f, fp) : 72f) * c, phi = Mathf.Lerp(100f, Mathf.Lerp(66f, 82f, fp), Mathf.Clamp01(k));
        Vector3 Dir(float deg) => F * Mathf.Sin(deg * Mathf.Deg2Rad) - U * Mathf.Cos(deg * Mathf.Deg2Rad);
        AimBone(arm.upper, arm.lower, (Dir(a) + R * side * 0.14f).normalized, w);
        AimBone(arm.lower, arm.wrist, (Dir(a + phi) + R * side * Mathf.Lerp(0.05f, -0.28f, Mathf.Clamp01(k))).normalized, w);
    }

    // Mantling: hands on the edge. Sprinting or jogging in parkour mode: the hands run (an item placed from the hand rides along
    // in it) unless aiming or the item keeps its hands (ActorItem.HandsStayRunning).
    void ParkourHands(ActorItem item, ref ActorItem.HandTarget rt, ref ActorItem.HandTarget lt)
    {
        if (mantle.active) { MantleHands(ref rt, ref lt); return; }
        if (!Parkour || Pose != null || item != null && item.Zoom > 1.001f) return;
        // a hand on a gun (or the hammer) stays on it: the item is placed by itself, it would hang in the air
        bool keepR = item != null && item.HandsStayRunning && rt.active, keepL = item != null && item.HandsStayRunning && lt.active;
        if (moveW * RunBlend > 0.4f || sprintW > 0.3f) { if (!keepR) rt.active = false; if (!keepL) lt.active = false; }
    }
}
