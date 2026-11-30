using UnityEngine;

/// <summary>
/// Parkour mode of the astronaut (part of <see cref="AstronautController"/>).
///
/// Turned on (and off again) by a gesture: jump, look down (pitch past <see cref="parkourLookDown"/>) and tap Ctrl
/// three times before landing. While it is on:
///   - faster walking, much faster sprinting, higher jumps, more air control;
///   - the run's arm swing is exaggerated (bigger swing, tighter elbows, chest leans into the sprint) and sprinting
///     drops whatever the hands held for an item, so both arms pump;
///   - mantling: in the air, moving forward into a wall whose top is within <see cref="mantleReach"/> of the feet
///     (and there is room to stand on it), the astronaut grabs the edge and climbs on top. The motion is scripted
///     (CharacterController off, a fixed curve: up, then forward over the edge), the hands are planted on the edge by
///     the arm IK until the shoulders pass over them, the legs tuck.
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
        public bool active;
        public float t, duration, height, exitSpeed;
        public Vector3 start, target, fwd, right, edge;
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

        // where the feet end up: on the top, a body width past the edge, standing room
        Vector3 edge = new Vector3(wall.point.x, top, wall.point.z);
        Vector3 target = edge + into * (r + 0.12f);
        float t2 = TopAt(target, top - 0.25f, top + 0.4f);
        if (float.IsNaN(t2)) return;                // a thin wall or a gap: nothing to stand on
        target.y = t2 + 0.02f;
        if (!RoomFor(target)) return;
        // and room to come up in front of the wall (head clearance over the edge)
        Vector3 rise = new Vector3(feet.x, top + 0.05f, feet.z);
        if (!RoomFor(rise)) return;

        mantle = new MantleState
        {
            active = true, t = 0,
            duration = Mathf.Lerp(0.42f, 0.7f, Mathf.InverseLerp(mantleMin, mantleReach, height)),
            height = height,
            exitSpeed = Mathf.Min(Vector3.ProjectOnPlane(planarVel, up).magnitude, RunSpeed * 0.5f),
            start = feet, target = target, fwd = into, right = Vector3.Cross(up, into).normalized, edge = edge,
        };
        cc.enabled = false;
        Grounded = false;
        fallSpeed = 0;
    }

    void UpdateMantle()
    {
        var m = mantle;
        m.t += Time.deltaTime / m.duration;
        float u = Mathf.Clamp01(m.t);
        float a = Mathf.Clamp01(u / 0.6f);
        float upT = 1 - (1 - a) * (1 - a);                                 // up first, easing out
        float fwT = Mathf.SmoothStep(0, 1, Mathf.Clamp01((u - 0.35f) / 0.65f));   // then over the edge
        Vector3 p = Vector3.Lerp(m.start, m.target, fwT);
        p.y = Mathf.Lerp(m.start.y, m.target.y, upT) + Mathf.Sin(u * Mathf.PI) * 0.04f;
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

    float MantleT => Mathf.Clamp01(mantle.t);
    float MantleTuck => 0.45f * Mathf.Sin(Mathf.PI * Mathf.Clamp01(MantleT / 0.9f));

    // ---------------------------------------------------------------- body: lean, arms, hands

    float armBoost;   // 0 .. 1, how much the run is exaggerated

    void ParkourLean()
    {
        float target = Parkour && !mantle.active ? MoveBlend * Mathf.Lerp(0.35f, 1f, RunBlend) * (Grounded ? 1f : 0.6f) : 0f;
        armBoost = Mathf.MoveTowards(armBoost, target, Time.deltaTime * 4f);
        if (chest == null) return;
        float lean = 12f * armBoost * RunBlend + (mantle.active ? 28f * Mathf.Sin(Mathf.PI * MantleT) : 0f);
        if (lean < 0.01f) return;
        chest.rotation = Quaternion.AngleAxis(lean, transform.right) * chest.rotation;
        if (neck != null) neck.rotation = Quaternion.AngleAxis(-lean * 0.7f, transform.right) * neck.rotation;   // eyes stay up
    }

    // Scale the clip's arm swing about "hanging straight down" and close the elbows: a cartoon sprint.
    void ExaggerateArms()
    {
        if (armBoost < 0.01f) return;
        ExaggerateArm(armL, armBoost);
        ExaggerateArm(armR, armBoost);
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

    // Mantling: both hands on the edge (pushing down on low ones, the arm reaches as far as it can) for most of the climb. Sprinting in parkour mode: hands free to pump
    // (the item rides along in the hand), unless aiming.
    void ParkourHands(ActorItem item, ref ActorItem.HandTarget rt, ref ActorItem.HandTarget lt)
    {
        if (mantle.active)
        {
            var m = mantle;
            bool planted = MantleT < 0.72f;
            Vector3 fingers = (m.fwd - Vector3.up * 0.35f).normalized;
            ActorItem.HandTarget Hand(float side) => new ActorItem.HandTarget
            {
                active = planted, ik = true, grip = 0.3f,
                position = m.edge + m.right * side * 0.2f - m.fwd * 0.03f + Vector3.up * 0.06f,
                fingers = fingers, thumb = -m.right * side,
                hasPole = true,
                pole = transform.position + Vector3.up * 1.2f - m.fwd * 0.5f + m.right * side * 0.45f,
            };
            rt = Hand(1f); lt = Hand(-1f);
            return;
        }
        if (Parkour && Pose == null && armBoost > 0.5f && RunBlend > 0.4f && (item == null || item.Zoom <= 1.001f))
        {
            rt.active = false; lt.active = false;
        }
    }
}
