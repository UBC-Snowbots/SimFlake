using UnityEngine;

/// <summary>
/// What a held thing does while the body moves (part of <see cref="AstronautController"/>). Items work out their ready
/// pose from the eye (<see cref="Look"/>), which is steadied (smoothed, the sprint bounce taken out in first person); left
/// at that, a gun held at the hip stays dead still while the chest bounces and twists under it at a run, and looks as if it
/// floats. <see cref="Carried"/> moves such a pose with the chest instead:
///  - the chest's quick motion (its pose in the body frame against a 0.3 s low-pass of it: the stride's bounce, twist and
///    roll, not slow changes like a crouch) is applied to the pose, as if the gun were braced on the torso;
///  - the thing's own inertia against the hands: a mass on two springs (the arms, translation) and its turn about the hold
///    (pitch and yaw, the wrists and the span between the hands), driven by the chest's acceleration. The muzzle of a long gun
///    dips at each foot strike and lags a little sideways. Numbers from <see cref="ActorItem.HeldHeft"/>; stiffnesses below
///    are estimates (not measured).
/// <see cref="RunCarry"/> says how much an item should drop into its run carry (gun lowered, muzzle down) at this pace.
/// </summary>
public partial class AstronautController
{
    [Header("Carrying while moving (estimates)")]
    [Tooltip("Stiffness of one hand's hold on a thing, N/m (arm endpoint stiffness braced for a load: a few hundred N/m relaxed, a few thousand co-contracted)")]
    public float holdStiffness = 4000f;
    [Tooltip("Rotational stiffness of both wrists together about the hold, N m/rad (what keeps a one-grip thing like a pistol pointing)")]
    public float wristStiffness = 12f;
    [Tooltip("Mass of the forearms and hands that moves with the thing, kg (each ~1.6 kg on a 75 kg body; part of it pivots at the elbow)")]
    public float handsMass = 2.5f;
    [Tooltip("Damping ratio of the hold (muscle is well damped)")]
    public float holdDamping = 0.6f;
    [Tooltip("How much of the chest's quick bobbing and rolling (turns about level axes) the hold follows (the arms take up the rest)")]
    public float carryTurn = 0.8f;
    [Tooltip("How much of the chest's quick twist (about the vertical: the run's shoulders swinging against the hips) the hold follows: the arms keep a gun pointing ahead")]
    public float carryTwist = 0.2f;
    [Tooltip("How much of the chest's quick twist is taken out while a gun is held in both hands (square shoulders)")]
    public float squareShoulders = 0.7f;

    /// <summary>The player looks out of this body's eyes: poses that would leave the view (a gun lowered for running) go less far.</summary>
    public bool InFirstPerson => IsControlled && view == ViewMode.FirstPerson;

    /// <summary>0 .. 1: how far into its run carry (lowered, muzzle down) a held item should be (running, not crouched).</summary>
    public float RunCarry { get; private set; }

    // chest in the body frame now and low-passed (its slow part), the eye's low-passed place, the chest's quick turn
    Vector3 cChest, cChestS, cLookS;
    Quaternion cChestR = Quaternion.identity, cChestRS = Quaternion.identity, cTurn = Quaternion.identity;
    int cFrame = -10;
    float cSquare;
    Vector3 cRestChest, cRestEye; Quaternion cRestChestR = Quaternion.identity; bool cRestInit;
    // the held thing's inertia: offset from where the hands would put it (world, m) and its velocity; pitch / yaw (deg)
    Vector3 jOff, jVel, jAnchorPrev, jAnchorVel;
    float jPitch, jPitchV, jYaw, jYawV;
    bool jPrimed;

    // ------------------------------------------------------------------ standing behind a gun

    [Header("Behind a gun (estimates)")]
    [Tooltip("How fast the body takes up and leaves its stance behind a gun (1/s, critically damped: settled after ~5 / this)")]
    public float stanceRate = 15f;
    Spring1 hBlade, hLean, hTilt, hEye, hReachL, hTuckR, hPush;
    float holdEyeRight;
    Transform spineLow, spineMid; bool spineInit; Transform spineOf;
    // the chest as the body's own motion has it, before the stance turns it (what the carry follows)
    Vector3 ownChestPos; Quaternion ownChestRot = Quaternion.identity; int ownChestFrame = -10;

    /// <summary>Turn the body side-on behind a held gun (<see cref="BodyHold"/>), spread over the spine (30 / 30 / 40 % at
    /// abdomen, torso and chest), the neck and head turning back so the eyes stay on the target; the shoulder blades and the
    /// chest giving under recoil. After the body's own pose, before the head's pitch and the eye.</summary>
    void HoldStance(IHeldGun gun)
    {
        if (chest == null) { holdEyeRight = 0; return; }
        ownChestPos = chest.position; ownChestRot = chest.rotation; ownChestFrame = Time.frameCount;
        float dt = Time.deltaTime;
        var h = gun != null ? gun.Hold : default;
        float w = stanceRate;
        hBlade.Step(h.blade, w, 1f, dt); hLean.Step(h.lean, w, 1f, dt); hTilt.Step(h.headTilt, w, 1f, dt); hEye.Step(h.eyeRight, w * 1.4f, 1f, dt);
        hReachL.Step(h.reachLeft, w, 1f, dt); hTuckR.Step(h.tuckRight, w, 1f, dt);
        hPush.Step(h.push, 38f, 0.8f, dt);        // the shoulder follows the butt back ~20-30 ms later
        holdEyeRight = hEye.x;
        float kick = hPush.x, twist = hBlade.x + kick * 110f, lean = hLean.x - kick * 90f;
        if (Mathf.Abs(twist) + Mathf.Abs(lean) + Mathf.Abs(hTilt.x) + Mathf.Abs(hReachL.x) + Mathf.Abs(hTuckR.x) < 0.02f) return;
        if (!spineInit || spineOf != chest)
        {
            spineOf = chest; spineInit = true; spineMid = spineLow = null;
            if (chest.parent != null && chest.parent != bodyBone && chest.parent.name == "Torso") spineMid = chest.parent;
            if (spineMid != null && spineMid.parent != null && spineMid.parent.name == "Abdomen") spineLow = spineMid.parent;
        }
        Vector3 U = transform.up, R = transform.right, F = transform.forward;
        float done = 0;
        void Bend(Transform b, float share)
        {
            if (b == null) return;
            b.rotation = Quaternion.AngleAxis(twist * share, U) * Quaternion.AngleAxis(lean * share, R) * b.rotation; done += share;
        }
        Bend(spineLow, 0.3f); Bend(spineMid, 0.3f); Bend(chest, 1f - done);
        if (armL.upper != null && armL.upper.parent != null && armL.upper.parent.name.StartsWith("Shoulder"))
            armL.upper.parent.rotation = Quaternion.AngleAxis(hReachL.x, U) * armL.upper.parent.rotation;
        if (armR.upper != null && armR.upper.parent != null && armR.upper.parent.name.StartsWith("Shoulder"))
            armR.upper.parent.rotation = Quaternion.AngleAxis(hTuckR.x, U) * Quaternion.AngleAxis(hTuckR.x * 0.6f, F) * armR.upper.parent.rotation;
        if (neck != null && head != null)
        {
            // the kick isn't taken out of the head all the way: it nods with the shoulders
            float tw = hBlade.x + kick * 60f, ln = hLean.x - kick * 60f;
            neck.rotation = Quaternion.AngleAxis(-hTilt.x * 0.4f, F) * Quaternion.AngleAxis(-tw * 0.5f, U) * Quaternion.AngleAxis(-ln * 0.5f, R) * neck.rotation;
            head.rotation = Quaternion.AngleAxis(-hTilt.x * 0.6f, F) * Quaternion.AngleAxis(-tw * 0.5f, U) * Quaternion.AngleAxis(-ln * 0.5f, R) * head.rotation;
        }
    }

    /// <summary>Once per frame after the body's pose (the chest leaned and twisted, the eye placed), before the item's hands.</summary>
    void UpdateCarry(ActorItem item)
    {
        float dt = Time.deltaTime;
        bool fresh = Time.frameCount - cFrame > 2 || chest == null;   // first frame, or back from a ragdoll / limp
        cFrame = Time.frameCount;
        float run = MoveBlend * Mathf.SmoothStep(0, 1, Mathf.InverseLerp(0.35f, 0.9f, RunBlend)) * (1f - Crouch);
        RunCarry = fresh ? run : Mathf.MoveTowards(RunCarry, Mathf.Max(run, SprintBlend), dt * 3f);
        if (chest == null) { cTurn = Quaternion.identity; cChest = cChestS = Vector3.zero; return; }

        var T = transform;
        if (ownChestFrame != Time.frameCount) { ownChestPos = chest.position; ownChestRot = chest.rotation; }
        var heft = item != null ? item.HeldHeft : default;
        // a gun in both hands: the shoulders stay square (the hips still swing), as people run with a long gun; the run's
        // shoulder twist would carry the support hand off the forend
        cSquare = Mathf.MoveTowards(cSquare, heft.mass > 0 ? squareShoulders : 0f, dt * 3f);
        if (!fresh && cSquare > 1e-3f)
        {
            Quaternion d = Quaternion.Inverse(T.rotation) * ownChestRot * Quaternion.Inverse(cChestRS);
            float tw = 2f * Mathf.Atan2(d.y, d.w) * Mathf.Rad2Deg;   // twist about the body's vertical
            if (tw > 180f) tw -= 360f; else if (tw < -180f) tw += 360f;
            var sq = Quaternion.AngleAxis(-cSquare * tw, T.up);
            chest.rotation = sq * chest.rotation; ownChestRot = sq * ownChestRot;
        }
        cChest = T.InverseTransformPoint(ownChestPos);
        cChestR = Quaternion.Inverse(T.rotation) * ownChestRot;
        if (fresh) { cChestS = cChest; cChestRS = cChestR; cLookS = Look.localPosition; jPrimed = false; }
        else
        {
            float k = 1f - Mathf.Exp(-dt / 0.3f);
            cChestS = Vector3.Lerp(cChestS, cChest, k);
            cChestRS = Quaternion.Slerp(cChestRS, cChestR, k);
            cLookS = Vector3.Lerp(cLookS, Look.localPosition, k);
        }
        // the torso standing upright: chest and eye while standing still (the reference for TorsoPose)
        if (!cRestInit || (Grounded && MoveBlend < 0.05f && Crouch < 0.05f && SprintBlend < 0.01f))
        {
            float k = cRestInit ? 1f - Mathf.Exp(-dt / 0.5f) : 1f;
            cRestChest = Vector3.Lerp(cRestChest, cChestS, k);
            cRestChestR = Quaternion.Slerp(cRestChestR, cChestRS, k);
            cRestEye = Vector3.Lerp(cRestEye, cLookS, k);
            cRestInit = true;
        }
        {
            // swing-twist about the body's vertical: the twist is followed much less than the bob and roll
            Quaternion d = cChestR * Quaternion.Inverse(cChestRS);
            Quaternion twist = new Quaternion(0, d.y, 0, d.w);
            if (twist.w * twist.w + twist.y * twist.y < 1e-8f) twist = Quaternion.identity;
            else { float n = Mathf.Sqrt(twist.w * twist.w + twist.y * twist.y); twist = new Quaternion(0, twist.y / n, 0, twist.w / n); }
            Quaternion swing = d * Quaternion.Inverse(twist);
            cTurn = Quaternion.Slerp(Quaternion.identity, swing, carryTurn) * Quaternion.Slerp(Quaternion.identity, twist, carryTwist);
        }

        // inertia: base excitation by the chest's acceleration (relative coordinates: x'' + 2 zeta w x' + w^2 x = -a)
        Vector3 anchor = ownChestPos;
        if (heft.mass <= 0 || dt <= 0 || !jPrimed || (anchor - jAnchorPrev).sqrMagnitude > 1f)
        {
            jOff = jVel = Vector3.zero; jPitch = jPitchV = jYaw = jYawV = 0;
            jAnchorPrev = anchor; jAnchorVel = Grounded ? Velocity : planarVel; jPrimed = heft.mass > 0 && dt > 0;
            return;
        }
        Vector3 vel = (anchor - jAnchorPrev) / dt;
        Vector3 acc = Vector3.ClampMagnitude((vel - jAnchorVel) / dt, 80f);   // a frame's spike (a step up a block) is not a run
        jAnchorPrev = anchor; jAnchorVel = vel;

        // translation: the thing plus the hands on two arm springs
        float wt = Mathf.Sqrt(2f * holdStiffness / (heft.mass + handsMass));
        // turning about the hold: inertia of a rod of the thing's length with its centre of mass 'comAhead' out; stiffness
        // from the wrists and the two hands' springs across the span between them
        float I = heft.mass * (heft.length * heft.length / 12f + heft.comAhead * heft.comAhead);
        float kr = wristStiffness + holdStiffness * heft.handSpan * heft.handSpan * 0.5f;
        float wr = I > 1e-5f ? Mathf.Sqrt(kr / I) : 0f;
        float lever = I > 1e-5f ? heft.mass * heft.comAhead / I : 0f;     // rad/s^2 per m/s^2 of the hands' acceleration
        float aUp = Vector3.Dot(acc, T.up), aSide = Vector3.Dot(acc, T.right);
        float z = holdDamping;
        int steps = Mathf.Clamp(Mathf.CeilToInt(dt * Mathf.Max(wt, wr) * 4f), 1, 16);   // explicit steps well under 1/w
        float h = dt / steps;
        float p = jPitch * Mathf.Deg2Rad, pv = jPitchV, y = jYaw * Mathf.Deg2Rad, yv = jYawV;
        for (int i = 0; i < steps; i++)
        {
            jVel += (-wt * wt * jOff - 2f * z * wt * jVel - acc) * h;
            jOff += jVel * h;
            if (wr > 0)
            {
                pv += (-wr * wr * p - 2f * z * wr * pv + lever * aUp) * h;     // hands go up: the muzzle lags, dips (+ = down)
                p += pv * h;
                yv += (-wr * wr * y - 2f * z * wr * yv - lever * aSide) * h;   // hands go right: the muzzle lags left
                y += yv * h;
            }
        }
        // the state stays linear (a hard stop would make it jerk); what is shown saturates smoothly at what the hold allows
        jOff = Vector3.ClampMagnitude(jOff, 0.1f);
        jPitch = Mathf.Clamp(p * Mathf.Rad2Deg, -20f, 20f); jPitchV = pv;
        jYaw = Mathf.Clamp(y * Mathf.Rad2Deg, -20f, 20f); jYawV = yv;
    }

    static float Soft(float x, float limit) => limit * (float)System.Math.Tanh(x / limit);
    Vector3 SwingOffset { get { float m = jOff.magnitude; return m > 1e-6f ? jOff * (Soft(m, 0.03f) / m) : Vector3.zero; } }
    float SwingPitch => Soft(jPitch, 6f);
    float SwingYaw => Soft(jYaw, 5f);

    /// <summary>Move a held thing's pose (worked out from <see cref="Look"/>, or from the body's root when
    /// <paramref name="fromLook"/> is false) with the chest's quick motion, then add its own swing (the inertia of
    /// <see cref="ActorItem.HeldHeft"/>; turned about <paramref name="pos"/>). Call it from ArmTargets / ComputePose, before
    /// placing the hands, so they hold it where it ends up.</summary>
    public void Carried(ref Vector3 pos, ref Quaternion rot, bool fromLook = true, float weight = 1f)
    {
        if (cFrame != Time.frameCount || weight <= 0 || chest == null) return;
        var T = transform;
        Vector3 v = T.InverseTransformPoint(pos);
        if (fromLook) v -= Look.localPosition - cLookS;              // the eye's own quick motion is not the chest's
        v = cChest + cTurn * (v - cChestS);
        Quaternion turnW = T.rotation * cTurn * Quaternion.Inverse(T.rotation);
        Vector3 newPos = T.TransformPoint(v) + SwingOffset;
        Quaternion newRot = turnW * rot;
        newRot = Quaternion.AngleAxis(SwingYaw, T.up) * Quaternion.AngleAxis(SwingPitch, newRot * Vector3.right) * newRot;
        pos = weight >= 1f ? newPos : Vector3.Lerp(pos, newPos, weight);
        rot = weight >= 1f ? newRot : Quaternion.Slerp(rot, newRot, weight);
    }

    /// <summary>A pose held against the torso (port arms), given as if the body stood upright: <paramref name="eyeOffset"/>
    /// from the eye and <paramref name="localRot"/> in the body's frame (its yaw). It leans, bends and drops with the torso's
    /// slow pose (a sprint's lean, a crouch); <see cref="Carried"/> (fromLook false) adds the stride's quick motion.</summary>
    public void TorsoPose(Vector3 eyeOffset, Quaternion localRot, out Vector3 pos, out Quaternion rot)
    {
        var T = transform;
        if (cFrame != Time.frameCount || chest == null || !cRestInit)
        {
            pos = Look.position + T.rotation * eyeOffset; rot = T.rotation * localRot; return;
        }
        Quaternion lean = cChestRS * Quaternion.Inverse(cRestChestR);   // the torso's slow turn from upright, body frame
        pos = T.TransformPoint(cChestS + lean * (cRestEye - cRestChest + eyeOffset));
        rot = T.rotation * lean * localRot;
    }

    /// <summary>The held thing's swing now (tests): offset (m), pitch and yaw (deg).</summary>
    public Vector3 HeldSwing(out float pitchDeg, out float yawDeg) { pitchDeg = SwingPitch; yawDeg = SwingYaw; return SwingOffset; }
}
