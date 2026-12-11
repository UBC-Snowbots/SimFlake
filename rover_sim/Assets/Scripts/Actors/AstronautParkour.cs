using UnityEngine;

/// <summary>
/// Parkour mode of the astronaut (part of <see cref="AstronautController"/>).
///
/// Turned on (and off again) by a gesture: jump, look down (pitch past <see cref="parkourLookDown"/>) and tap Ctrl
/// three times before landing. While it is on:
///   - faster walking, much faster sprinting, higher jumps, more air control;
///   - jogging: the clip's arm swing is exaggerated (<see cref="ExaggerateArms"/>);
///   - sprinting (above ~half the sprint speed, forwards): a procedural cartoon sprint replaces the clip's legs and
///     arms. Own stride cycle (left strike = phase 0): stance feet planted on the ground (stride from leg reach,
///     no sliding), heel kick up behind, high knee drive, a flight phase with the hips bouncing up; pelvis and chest
///     lean into it and twist against each other; fists pump from behind the hip to chin height (elbows open
///     behind, tight in front, crossing towards the middle). The clip's phase is followed while it has the legs, so
///     the hand-over doesn't skip a step. First person steadies most of the bounce;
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
    [Tooltip("Run clips play with strides this much longer (cadence = speed / (clip speed x stride))")]
    public float parkourStride = 1.3f;
    [Tooltip("How far the run's arm swing is scaled up at full sprint (1 = twice the clip's swing)")]
    public float parkourArmSwing = 2.0f;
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
            standR = target + right * 0.1f + up * ankleH,
            standL = target - right * 0.1f + up * ankleH,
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

    float sprintW, sprintPhase, sprintXmax = 0.3f, sprintSpeed = 1f, ankleH = 0.09f, bounceNow, prevDL, prevSlope;
    /// <summary>0 = the clip's run .. 1 = the procedural sprint (tests).</summary>
    public float SprintBlend => sprintW;
    /// <summary>Stride cycle, 0 = left foot strikes (tests).</summary>
    public float SprintPhase => sprintPhase;
    float EyeBob => IsControlled && view == ViewMode.FirstPerson ? bounceNow * 0.75f : 0f;
    float ArmBlendRate => mantle.active || sprintW > 0.3f ? 14f : 6f;

    static float Len(Transform a, Transform b) => a != null && b != null ? Vector3.Distance(a.position, b.position) : 0f;
    float LegLength => Len(legL.upper, legL.lower) + Len(legL.lower, legL.end);
    static float ArmLength(Arm a) => Len(a.upper, a.lower) + Len(a.lower, a.wrist);
    Vector3 HipCenter => (legL.upper.position + legR.upper.position) * 0.5f;
    /// <summary>Foot (ankle) of the body model, world (tests).</summary>
    public Vector3 FootPosition(bool right) { var l = right ? legR : legL; return l.foot != null ? l.foot.position : transform.position; }

    float SprintPeriodAt(float v) => sprintPeriod * Mathf.Lerp(1.3f, 1f, Mathf.InverseLerp(RunSpeed * 0.5f, RunSpeed, v));
    // share of the stride a foot is on the ground: what keeps it planted (the root moves v x stance time while it
    // sweeps from +xmax to -xmax)
    float SprintStance(float period) => Mathf.Clamp(2f * sprintXmax / Mathf.Max(sprintSpeed * period, 0.1f), 0.15f, 0.45f);

    // After the hip drop, before the feet: sprint state, then hips bounce / lean / twist; mantle lean.
    void ParkourPelvis()
    {
        float dt = Time.deltaTime;
        Vector3 U = transform.up, F = transform.forward, R = transform.right;
        float rootY = transform.position.y;
        bounceNow = 0;

        // the ankle's height over the ground while standing (the clip's lower foot)
        if (Grounded && !mantle.active && sprintW < 0.05f)
            ankleH = Mathf.Lerp(ankleH, Mathf.Clamp(Mathf.Min(legL.animFoot.y, legR.animFoot.y) - rootY, 0.03f, 0.2f), 1 - Mathf.Exp(-dt * 3f));

        // how much of the procedural sprint: forwards, fast, on the ground
        Vector3 v = Grounded ? Velocity : planarVel;
        float fwd = Vector3.Dot(v, F), sideways = Mathf.Abs(Vector3.Dot(v, R));
        bool can = Parkour && !mantle.active && Crouch < 0.5f && airTime < 0.12f && sideways < fwd * 0.5f;
        float want = can ? Smooth(Mathf.InverseLerp(RunSpeed * 0.5f, RunSpeed * 0.8f, fwd)) : 0f;
        sprintW = Mathf.MoveTowards(sprintW, want, dt * 5f);
        sprintSpeed = Mathf.Lerp(sprintSpeed, Mathf.Max(fwd, 0.5f), 1 - Mathf.Exp(-dt * 6f));

        float period = SprintPeriodAt(sprintSpeed);
        sprintPhase = Mathf.Repeat(sprintPhase + dt / period, 1f);
        if (sprintW < 0.05f)
        {
            // follow the clip while it has the legs: its left foot furthest forward = left strike = phase 0
            float dL = Vector3.Dot(legL.animFoot - legR.animFoot, F), slope = dL - prevDL;
            if (prevSlope > 0 && slope <= 0 && dL > 0.1f && RunBlend > 0.5f) sprintPhase = 0;
            prevDL = dL; prevSlope = slope;
        }

        if (sprintW > 1e-3f)
        {
            // stride: as long as the leg reaches from the hip (no sliding feet)
            float hipH = HipCenter.y - rootY;
            float reach = Mathf.Sqrt(Mathf.Max(0f, LegLength * LegLength * 0.94f - (hipH - ankleH) * (hipH - ankleH)));
            sprintXmax = Mathf.Lerp(sprintXmax, Mathf.Clamp(reach, 0.15f, 0.5f), 1 - Mathf.Exp(-dt * 2f));
            float beta = SprintStance(period);
            // lowest at mid-stance of each foot, highest in the flight between
            bounceNow = -sprintBounce * Mathf.Cos(4f * Mathf.PI * (sprintPhase - beta * 0.5f)) * sprintW;
            float c = Mathf.Cos(2f * Mathf.PI * sprintPhase);
            Vector3 hip = HipCenter + U * bounceNow;
            bodyBone.position += U * bounceNow;
            bodyBone.RotateAround(hip, R, sprintLean * 0.4f * sprintW);
            bodyBone.RotateAround(hip, U, 7f * c * sprintW);   // left hip forward as the left foot strikes
        }
        if (mantle.active) bodyBone.RotateAround(HipCenter, mantle.right, MantleLean * 0.6f);
    }

    // The foot target of one leg (side -1 left, +1 right), replacing (sprint: blending) the clip's.
    void ParkourFoot(Leg leg, float side, ref Vector3 f, ref Vector3 pole)
    {
        if (mantle.active)
        {
            f = MantleFoot(side, f);
            pole = leg.lower.position + mantle.fwd * 0.6f + Vector3.up * 0.3f;
            return;
        }
        if (sprintW < 1e-3f) return;
        Vector3 U = transform.up, F = transform.forward, R = transform.right;
        float period = SprintPeriodAt(sprintSpeed), beta = SprintStance(period), xm = sprintXmax;
        float ph = Mathf.Repeat(sprintPhase + (side > 0 ? 0.5f : 0f), 1f);
        float x, y;
        if (ph < beta) { x = xm - 2f * xm * ph / beta; y = 0f; }   // stance: planted while the body passes over
        else
        {
            // swing: toe-off behind, heel kicks up, knee drives high, the foot reaches forward and pulls back into the strike
            Vector3 b = Bezier(new Vector3(-xm, 0), new Vector3(-xm - 0.12f, sprintKick), new Vector3(xm + 0.25f, sprintKnee), new Vector3(xm, 0),
                               (ph - beta) / (1f - beta));
            x = b.x; y = b.y;
        }
        Vector3 p = transform.position + F * x + R * side * 0.085f + U * (y + ankleH);
        leg.pkGround = Mathf.Lerp(leg.pkGround, GroundOffset(p, transform.position.y), 1 - Mathf.Exp(-Time.deltaTime * 25f));
        p += U * leg.pkGround;
        f = Vector3.Lerp(f, p, sprintW);
        pole = Vector3.Lerp(pole, leg.lower.position + F * 0.6f + U * 0.25f, sprintW);
    }

    // ---------------------------------------------------------------- upper body: lean, twist, arms, hands

    float armBoost;   // 0 .. 1, how much the clip's run is exaggerated (jogging)

    void ParkourLean()
    {
        float target = Parkour && !mantle.active ? MoveBlend * Mathf.Lerp(0.35f, 1f, RunBlend) * (Grounded ? 1f : 0.6f) : 0f;
        armBoost = Mathf.MoveTowards(armBoost, target, Time.deltaTime * 4f);
        if (chest == null) return;
        Vector3 R = transform.right, U = transform.up;
        float jog = 12f * armBoost * RunBlend * (1f - sprintW);
        float lean = jog + sprintLean * 0.6f * sprintW + MantleLean * 0.4f;
        float c = Mathf.Cos(2f * Mathf.PI * sprintPhase) * sprintW;
        float twist = -15f * c;   // shoulders against the hips: right shoulder forward with the right fist (-8 deg after the hips' +7)
        if (lean < 0.01f && Mathf.Abs(twist) < 0.01f) return;
        chest.rotation = Quaternion.AngleAxis(lean, R) * Quaternion.AngleAxis(twist, U) * chest.rotation;
        if (neck != null)
        {
            // eyes stay level and ahead (the mantle looks down at the edge a little)
            float all = lean + sprintLean * 0.4f * sprintW + MantleLean * 0.6f;
            neck.rotation = Quaternion.AngleAxis(-all * (mantle.active ? 0.5f : 0.8f), R) * Quaternion.AngleAxis(8f * c, U) * neck.rotation;
        }
    }

    // Jogging: scale the clip's arm swing about "hanging straight down" and close the elbows.
    void ExaggerateArms()
    {
        float k = armBoost * (1f - sprintW);
        if (k < 0.01f) return;
        ExaggerateArm(armL, k);
        ExaggerateArm(armR, k);
    }

    void ExaggerateArm(Arm arm, float k)
    {
        if (arm.upper == null || arm.lower == null || arm.wrist == null) return;
        Vector3 R = transform.right, F = transform.forward, U = transform.up;
        Vector3 d = arm.lower.position - arm.upper.position;
        if (d.sqrMagnitude < 1e-6f) return;
        d.Normalize();
        float lat = Vector3.Dot(d, R);
        Vector3 sag = d - R * lat;
        float sm = sag.magnitude;
        if (sm < 1e-3f) return;
        float th = Mathf.Atan2(Vector3.Dot(sag, F), -Vector3.Dot(sag, U)) * Mathf.Rad2Deg;   // 0 = down, + = forward
        float th2 = th * (1 + parkourArmSwing * k) + 10f * k;
        th2 = Mathf.Clamp(th2, Mathf.Min(th, -70f), Mathf.Max(th, 105f));
        Vector3 d2 = R * lat + (F * Mathf.Sin(th2 * Mathf.Deg2Rad) - U * Mathf.Cos(th2 * Mathf.Deg2Rad)) * sm;
        arm.upper.rotation = Quaternion.FromToRotation(d, d2) * arm.upper.rotation;

        // elbow towards ~100 deg
        d = (arm.lower.position - arm.upper.position).normalized;
        Vector3 e = arm.wrist.position - arm.lower.position;
        float phi = Vector3.Angle(d, e);
        float phi2 = Mathf.Lerp(phi, Mathf.Max(phi, 100f), k);
        Vector3 axis = Vector3.Cross(d, e);
        if (axis.sqrMagnitude < 1e-6f) axis = Vector3.Cross(d, F);   // straight arm: the forearm comes forward
        if (axis.sqrMagnitude < 1e-6f) return;
        arm.lower.rotation = Quaternion.AngleAxis(phi2 - phi, axis.normalized) * arm.lower.rotation;
    }

    // Sprint arm: fist pumps from behind the hip (elbow open) to chin height (elbow tight, crossing towards the middle),
    // against the legs: right fist forward as the left foot strikes. Built by forward kinematics from the shoulder, so
    // the IK always reaches it.
    ActorItem.HandTarget SprintArm(Arm arm, float side)
    {
        if (arm.upper == null || arm.lower == null || arm.wrist == null) return default;
        Vector3 R = transform.right;
        var tilt = Quaternion.AngleAxis(sprintLean * sprintW, R);
        Vector3 Ul = tilt * transform.up, Fl = tilt * transform.forward;
        float c = Mathf.Cos(2f * Mathf.PI * (sprintPhase - 0.02f)) * side;
        c = Mathf.Sign(c) * Mathf.Pow(Mathf.Abs(c), 0.7f);   // punchier than a sine
        float k = (c + 1f) * 0.5f;                           // 0 behind .. 1 in front
        // upper arm -75 (behind) .. 85 deg (in front). Seen from inside the head the front fist stops at chest height,
        // peeking in at the bottom instead of punching through the middle of the view
        float fp = IsControlled && view == ViewMode.FirstPerson ? 1f : 0f;
        float a = 5f + (c > 0 ? Mathf.Lerp(80f, 55f, fp) : 80f) * c, phi = Mathf.Lerp(105f, Mathf.Lerp(62f, 80f, fp), k);
        Vector3 Dir(float deg) => Fl * Mathf.Sin(deg * Mathf.Deg2Rad) - Ul * Mathf.Cos(deg * Mathf.Deg2Rad);
        Vector3 S = arm.upper.position;
        float l1 = Len(arm.upper, arm.lower), l2 = Len(arm.lower, arm.wrist);
        Vector3 u = (Dir(a) + R * side * 0.12f).normalized;
        Vector3 E = S + u * l1;
        Vector3 f = (Dir(a + phi) + R * side * Mathf.Lerp(0.05f, -0.25f, k)).normalized;
        Vector3 W = E + f * l2;
        return new ActorItem.HandTarget
        {
            active = true, ik = true, grip = 1f,
            position = W, fingers = f, thumb = Vector3.Cross(f, R).normalized,
            hasPole = true, pole = E + (E - (S + W) * 0.5f).normalized * 0.4f + R * side * 0.1f,
        };
    }

    // Mantling: hands on the edge. Sprinting: the fists pump (an item placed from the hand rides along in it) unless aiming
    // or the item keeps its hands (ActorItem.HandsStayRunning); jogging in parkour mode: hands free for the exaggerated swing.
    void ParkourHands(ActorItem item, ref ActorItem.HandTarget rt, ref ActorItem.HandTarget lt)
    {
        if (mantle.active) { MantleHands(ref rt, ref lt); return; }
        if (!Parkour || Pose != null || item != null && item.Zoom > 1.001f) return;
        // a hand on a gun (or the hammer) stays on it: the item is placed by itself, it would hang in the air
        bool keepR = item != null && item.HandsStayRunning && rt.active, keepL = item != null && item.HandsStayRunning && lt.active;
        if (sprintW > 0.3f) { if (!keepR) rt = SprintArm(armR, 1f); if (!keepL) lt = SprintArm(armL, -1f); }
        else if (armBoost > 0.5f && RunBlend > 0.4f) { if (!keepR) rt.active = false; if (!keepL) lt.active = false; }
    }
}
