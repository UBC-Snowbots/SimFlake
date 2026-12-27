using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Playables;

/// <summary>
/// How the astronaut's body walks, runs, stands, turns, crouches and jumps (part of <see cref="AstronautController"/>).
///
/// The pack's locomotion clips slide (feet up to 0.3 m a step), know four directions and nothing of starting, stopping,
/// turning or slopes, so they only give the posture: at start-up the walk and run clips are averaged over their cycle (upright
/// spine, how the arms hang) and everything that moves is worked out here, every frame, in LateUpdate before the items' arm IK:
///   - feet: planted in the world (heel strike, roll over the sole, heel rise, toe-off: the contact point never moves) or
///     swinging to where the body will be (its velocity and the acceleration still to come are known), with the speed they
///     left the ground with. Cadence and stride from the walk ratio of people (step length / cadence constant), walk and run
///     by their own share of the stride on the ground;
///   - standing: feet stay where they are and step only when the hips have wound up over them, or the body stopped somewhere
///     else (a step finishes; it doesn't slide home);
///   - pelvis: bob, sway, list and turn by the stride, height kept within the legs' reach (lower foot on a slope or a step),
///     weight shifts from leg to leg at rest, a spring that takes a landing's speed (the body goes on down as fast as it fell);
///   - spine and head: absolute angles for pelvis, chest and head, the vertebrae between share them: shoulders against the
///     hips, lean from the real acceleration, the look leading head, chest, hips in turn, breathing;
///   - arms: pendulums (swing against the legs, lag on starts and landings), poses for running, crouching, the air.
/// Root motion (CharacterController), speeds, jump height and the eye's height at rest are not touched: this is only the pose.
/// Biomechanics numbers are from gait literature for a 1.8 m adult where given, the rest are estimates by eye.
/// </summary>
public partial class AstronautController
{
    // ---------------------------------------------------------------- small tools

    /// <summary>A damped spring (sub-stepped, so it stays stable at any frame rate).</summary>
    struct Spring
    {
        public float x, v;
        public float Step(float target, float omega, float zeta, float dt)
        {
            int n = Mathf.Clamp(Mathf.CeilToInt(omega * dt / 0.15f), 1, 20);
            float h = dt / n;
            for (int i = 0; i < n; i++) { v += (omega * omega * (target - x) - 2f * zeta * omega * v) * h; x += v * h; }
            return x;
        }
        public void Set(float to) { x = to; v = 0; }
    }

    static float Sm(float a, float b, float x) { x = Mathf.Clamp01((x - a) / (b - a)); return x * x * (3f - 2f * x); }
    static float Cos01(float turns) => Mathf.Cos(2f * Mathf.PI * turns);
    // a smooth bump over 0..1 (0 with no slope at both ends, 1 at 'peak')
    static float Bump(float p, float peak)
    {
        float k = (0.5f - peak) / Mathf.Max(0.05f, peak * (1f - peak));
        float q = Mathf.Clamp01(p + Mathf.Clamp(k, -1f, 1f) * p * (1f - p));
        return 16f * q * q * (1f - q) * (1f - q);
    }
    static float Hermite(float a, float va, float b, float vb, float p)
    {
        float p2 = p * p, p3 = p2 * p;
        return (2 * p3 - 3 * p2 + 1) * a + (p3 - 2 * p2 + p) * va + (3 * p2 - 2 * p3) * b + (p3 - p2) * vb;
    }
    static Vector3 Hermite(Vector3 a, Vector3 va, Vector3 b, Vector3 vb, float p) =>
        new Vector3(Hermite(a.x, va.x, b.x, vb.x, p), Hermite(a.y, va.y, b.y, vb.y, p), Hermite(a.z, va.z, b.z, vb.z, p));
    static Vector3 Flat(Vector3 v) => new Vector3(v.x, 0, v.z);
    static Vector3 YawDir(float deg) => new Vector3(Mathf.Sin(deg * Mathf.Deg2Rad), 0, Mathf.Cos(deg * Mathf.Deg2Rad));
    // slow wandering, never the same twice (sines without a common period), about -1..1
    static float Drift(float t, float seed) =>
        0.5f * Mathf.Sin(t * 0.73f + seed) + 0.3f * Mathf.Sin(t * 1.27f + seed * 2.3f) + 0.2f * Mathf.Sin(t * 2.11f + seed * 4.1f);
    readonly System.Random gaitRandom = new System.Random(7);
    float Rnd(float a) => ((float)gaitRandom.NextDouble() * 2f - 1f) * a;

    // ---------------------------------------------------------------- the rig's posture, measured from the clips

    /// <summary>What the gait needs to know of a skeleton, in the root's frame: the upright posture (the walk clip averaged
    /// over its cycle), how the arms hang at rest, walking and running, leg bone axes, sole sizes, where the eye is at rest.</summary>
    class RigPose
    {
        public Quaternion body, hips, abdomen, torso, chest, neck, head;            // root frame, standing upright
        public readonly Quaternion[,] armShoulder = new Quaternion[3, 2], armUpper = new Quaternion[3, 2], armLower = new Quaternion[3, 2], armWrist = new Quaternion[3, 2];   // [idle, walk, run][L, R]
        public readonly Quaternion[] thighRef = new Quaternion[2], shinRef = new Quaternion[2], footRef = new Quaternion[2];
        public float leg, thigh, shin, ankle, hipHalf, hipZ;
        public Vector3 eyeRest, headFix; public bool headFixed;                                                     // the idle clip's head (root frame): the eye's rest height comes from it
    }
    static readonly Dictionary<AnimationClip, RigPose> rigPoses = new Dictionary<AnimationClip, RigPose>();
    RigPose rig;
    Transform gHips, gAbdomen, gTorso, shoulderL, shoulderR;
    const float HeelBack = 0.05f, BallAhead = 0.14f, ToeAhead = 0.205f;   // m from the ankle: the shoes of both packs are 0.28 m long, the ankle over the heel

    static void Accumulate(ref Vector4 sum, Quaternion q)
    {
        var v = new Vector4(q.x, q.y, q.z, q.w);
        sum += Vector4.Dot(sum, v) < 0 ? -v : v;
    }
    static Quaternion Mean(Vector4 s) { s.Normalize(); return new Quaternion(s.x, s.y, s.z, s.w); }

    // Called when the graph is (re)built: samples the clips through it, once per skeleton.
    void MeasureRig()
    {
        rig = null;
        Transform F(string n) { foreach (var t in animator.GetComponentsInChildren<Transform>(true)) if (t.name == n) return t; return null; }
        gHips = F("Hips"); gAbdomen = F("Abdomen"); gTorso = F("Torso"); shoulderL = F("Shoulder.L"); shoulderR = F("Shoulder.R");
        if (gHips == null || gAbdomen == null || gTorso == null || chest == null || neck == null || head == null || bodyBone == null || legL.end == null || armL.wrist == null
            || shoulderL == null || shoulderR == null) return;
        if (rigPoses.TryGetValue(idle, out rig)) return;
        rig = new RigPose();
        var T = transform;
        var inv = Quaternion.Inverse(T.rotation);
        var spine = new[] { bodyBone, gHips, gAbdomen, gTorso, chest, neck, head };
        var arms = new[] { (shoulderL, armL), (shoulderR, armR) };
        var legs = new[] { legL, legR };
        for (int clip = 0; clip < 3; clip++)    // idle, walk, run
        {
            const int N = 16;
            var s = new Vector4[7]; var a = new Vector4[2, 4]; Vector3 headSum = Vector3.zero, hipSum = Vector3.zero;
            for (int i = 0; i < N; i++)
            {
                for (int k = 0; k < clips.Count; k++) mixer.SetInputWeight(k, k == clip ? 1 : 0);
                clips[clip].SetTime((i + 0.5) / N * clipList[clip].length);
                graph.Evaluate(0);
                for (int k = 0; k < 7; k++) Accumulate(ref s[k], inv * spine[k].rotation);
                for (int k = 0; k < 2; k++)
                {
                    Accumulate(ref a[k, 0], arms[k].Item1.localRotation);
                    Accumulate(ref a[k, 1], arms[k].Item2.upper.localRotation);
                    Accumulate(ref a[k, 2], arms[k].Item2.lower.localRotation);
                    Accumulate(ref a[k, 3], arms[k].Item2.wrist.localRotation);
                }
                headSum += T.InverseTransformPoint(head.position); hipSum += T.InverseTransformPoint(HipCenter);
                if (clip == 0 && i == 0)
                {
                    // feet flat on the ground in the idle clip: the bone's axes against (toes, up)
                    for (int k = 0; k < 2; k++)
                    {
                        Vector3 toe = Vector3.ProjectOnPlane(legs[k].toe.position - legs[k].foot.position, T.up);
                        rig.footRef[k] = Quaternion.Inverse(Quaternion.LookRotation(toe, T.up)) * legs[k].foot.rotation;
                    }
                    rig.ankle = Mathf.Clamp((T.InverseTransformPoint(legL.foot.position).y + T.InverseTransformPoint(legR.foot.position).y) * 0.5f, 0.01f, 0.12f) + 0.004f;
                    rig.thigh = Len(legL.upper, legL.lower); rig.shin = Len(legL.lower, legL.end); rig.leg = rig.thigh + rig.shin;
                    rig.hipHalf = Vector3.Distance(legL.upper.position, legR.upper.position) * 0.5f;
                }
            }
            if (clip == 0) { rig.eyeRest = headSum / N; rig.hipZ = hipSum.z / N; }
            if (clip == 1)
            {
                rig.body = Mean(s[0]); rig.hips = Mean(s[1]); rig.abdomen = Mean(s[2]); rig.torso = Mean(s[3]); rig.chest = Mean(s[4]); rig.neck = Mean(s[5]); rig.head = Mean(s[6]);
            }
            for (int k = 0; k < 2; k++)
            {
                rig.armShoulder[clip, k] = Mean(a[k, 0]); rig.armUpper[clip, k] = Mean(a[k, 1]); rig.armLower[clip, k] = Mean(a[k, 2]); rig.armWrist[clip, k] = Mean(a[k, 3]);
            }
        }
        // the leg bones' axes against (along the bone, knee forward): from the walk clip where the knee is well bent
        float bentL = 180, bentR = 180;
        for (int i = 0; i < 24; i++)
        {
            for (int k = 0; k < clips.Count; k++) mixer.SetInputWeight(k, k == 1 ? 1 : 0);
            clips[1].SetTime(i / 24.0 * clipList[1].length);
            graph.Evaluate(0);
            for (int k = 0; k < 2; k++)
            {
                var l = legs[k];
                Vector3 up = l.lower.position - l.upper.position, lo = l.end.position - l.lower.position;
                float ang = 180f - Vector3.Angle(up, lo);
                if (ang >= (k == 0 ? bentL : bentR)) continue;
                if (k == 0) bentL = ang; else bentR = ang;
                Vector3 knee = up.normalized - lo.normalized;      // points where the knee points
                rig.thighRef[k] = Quaternion.Inverse(Quaternion.LookRotation(up, knee)) * l.upper.rotation;
                rig.shinRef[k] = Quaternion.Inverse(Quaternion.LookRotation(lo, knee)) * l.lower.rotation;
            }
        }
        for (int k = 0; k < clips.Count; k++) mixer.SetInputWeight(k, k == 0 ? 1 : 0);
        clips[0].SetTime(0); graph.Evaluate(0);
        rigPoses[idle] = rig;
        Debug.Log($"[{name}] gait rig: leg {rig.thigh:0.000} + {rig.shin:0.000} m, ankle {rig.ankle:0.000}, hips {rig.hipHalf * 2:0.000} apart, idle head {rig.eyeRest:F3}, " +
                  $"walk knees bend to {bentL:0} / {bentR:0} deg, upright pelvis {rig.body.eulerAngles:F0} chest {rig.chest.eulerAngles:F0}");
    }

    // ---------------------------------------------------------------- state

    class Step
    {
        public int side;                    // -1 left, +1 right
        public bool swing, air;
        public float prog, rate;            // swing: 0..1 and per second
        public Vector3 plant, n = Vector3.up; public float yaw;   // where the sole lies (the point under the ankle), ground normal, heading
        public Vector3 a0, v0; public float yaw0, pitch0, pitchV0; public Vector3 n0;    // the swing's start: ankle, its velocity
        public float clear, kick, len = 1f; // the swing's height, heel kick and length (varies a little per step)
        public float pitch, pitchPrev, pitchVel, drawYaw, stance;         // sole pitch now (deg, + = toes up), s on the ground
        public float landPitch, touchSpeed; // pitch it came down with; speed it came down at (m/s)
        public Vector3 ankle, prev, vel; public Quaternion rot = Quaternion.identity;    // as drawn
        public Vector3 off, offV;           // left over from the last way of placing it (fades: no jump at a hand-over)
        public Transform hip => leg.upper; public Leg leg;
        public float jitter, shift;         // m: a little to the side of the plan; on or back from a step's edge
    }
    readonly Step[] feet = { new Step { side = -1 }, new Step { side = 1 } };

    bool gaitOn, gaitMoving, turning, airborne, jumpedNow;
    float gaitPhase, phaseOff, hipYaw, hipYawV, turnWait, yawRate, yawPrev, firstStep = 1f;
    float runG, sprintG, moveW, blockR = 1f, swingShare = 0.38f, stridePeriod = 1.05f;
    Vector3 gv, gvPrev, gAcc, wishNow, rootPrev;
    Spring leanF, leanS, comp, crouchS, stepOff, headYawS, headPitchS, chestYawS, chestPitchS, sway, drop, pelvisX, pelvisZ, landFlex;
    Spring armFL, armSL, armFR, armSR;      // arm pendulums: forward and sideways, left and right (deg)
    float shiftSide = 1f, shiftNext, idleT, bodyDip, airW, tLand = 1f, vyPrev, gaitAnkleErr;
    Vector3 gaitBob; float idleAmp;

    /// <summary>Breathing: 0..1 through the breath, inhale 0..0.45, exhale 0.45..1 (the breathing sound follows it).</summary>
    public float BreathPhase { get; private set; }
    /// <summary>How out of breath (0 rested .. 1 after a long sprint): faster, deeper breathing; recovers slowly.</summary>
    public float Exertion { get; private set; }
    /// <summary>A breath turns: true = the inhale starts, false = the exhale starts.</summary>
    public event Action<bool> Breathed;
    /// <summary>A foot came down (after a swing, a turn's step or a jump): 0 left / 1 right, the ground under the ankle, heading (deg),
    /// the speed it came down at (m/s), landing from the air.</summary>
    public event Action<int, Vector3, float, float, bool> FootDown;
    /// <summary>What a foot is doing (tests).</summary>
    public string FootState(int i) => $"{(feet[i].air ? "air" : feet[i].swing ? "swing" : "down")} {feet[i].prog:0.00} pitch {feet[i].pitch:0} err {(feet[i].ankle - feet[i].leg.end.position).magnitude * 1000:0} drop {drop.x * 1000:0}";
    /// <summary>Left knee and foot (body frame), height of the hips, both feet's state: for a test's table.</summary>
    public string LegsNow()
    {
        string V(Transform b) { var p = transform.InverseTransformPoint(b.position); return FormattableString.Invariant($",{p.x:0.000},{p.y:0.000},{p.z:0.000}"); }
        return rig == null ? ",,,,,,," : V(legL.lower) + V(legL.foot) + FormattableString.Invariant($",{legL.upper.position.y - transform.position.y:0.000},") + FootState(0) + " | " + FootState(1);
    }
    /// <summary>0 = walking .. 1 = running gait (the legs', not the speed's).</summary>
    public float GaitRun => runG;
    /// <summary>Where the hips point (deg), lagging behind the look when standing.</summary>
    public float HipYaw => hipYaw;

    const float StandHalf = 0.135f;         // m: half the distance between the feet, standing

    // Feet under the body, standing (spawn, teleport, getting up): nothing moves.
    void GaitReset()
    {
        gaitOn = rig != null;
        if (!gaitOn) return;
        hipYaw = yaw; hipYawV = 0; yawPrev = yaw; yawRate = 0; turning = false; gaitMoving = false; airborne = false; turnWait = 0; firstStep = 1;
        gv = gvPrev = gAcc = Vector3.zero; rootPrev = transform.position; moveW = runG = sprintG = 0; airW = 0; blockR = 1;
        leanF.Set(0); leanS.Set(0); comp.Set(0); stepOff.Set(0); drop.Set(0); sway.Set(0); idleAmp = 0; landFlex.Set(0);
        crouchS.Set(Crouch); headYawS.Set(0); chestYawS.Set(0); headPitchS.Set(pitch); chestPitchS.Set(pitch); pelvisX.Set(0); pelvisZ.Set(0);
        armFL.Set(0); armFR.Set(0); armSL.Set(0); armSR.Set(0);
        feet[0].leg = legL; feet[1].leg = legR;
        foreach (var f in feet)
        {
            f.swing = f.air = false; f.stance = 1; f.pitch = 0; f.landPitch = 0; f.off = f.offV = f.vel = Vector3.zero;
            StandSpot(f, transform.position, out f.plant, out f.yaw);
            Ground(f.plant, transform.position.y, out float y, out f.n); f.plant.y = y;
            FootPose(f.plant, f.yaw, f.n, 0, out f.ankle, out f.rot); f.prev = f.ankle; f.drawYaw = f.yaw; f.pitchPrev = f.pitchVel = 0;
        }
    }

    // Where a foot stands at rest when the body is at 'root': hip width, one a little ahead, toes out; crouched: wider, one foot ahead.
    void StandSpot(Step f, Vector3 root, out Vector3 p, out float fyaw)
    {
        float c = crouchS.x;
        Vector3 F = YawDir(hipYaw), R = YawDir(hipYaw + 90f);
        float ahead = f.side < 0 ? Mathf.Lerp(0.05f, 0.21f, c) : Mathf.Lerp(-0.05f, -0.23f, c);
        p = root + R * f.side * Mathf.Lerp(StandHalf, 0.125f, c) + F * (ahead + rig.hipZ - 0.03f);
        if (f.side < 0 && !gaitStill) p += HandsStep;
        fyaw = hipYaw + f.side * Mathf.Lerp(9f, 12f, c);
    }

    // ---------------------------------------------------------------- ground and soles

    readonly RaycastHit[] groundHits = new RaycastHit[12];
    // The ground under p near the body's own height (what is drawn: the soil's surface where there is soil), or the root's
    // height where there is none within a leg's reach.
    bool Ground(Vector3 p, float rootY, out float y, out Vector3 n)
    {
        y = rootY; n = Vector3.up;
        int c = Physics.RaycastNonAlloc(new Vector3(p.x, rootY + 0.6f, p.z), Vector3.down, groundHits, 1.25f, ~0, QueryTriggerInteraction.Ignore);
        float best = float.NegativeInfinity; Collider bc = null;
        for (int i = 0; i < c; i++)
        {
            var h = groundHits[i];
            if (h.collider == cc || h.point.y <= best) continue;
            var rb = h.collider.attachedRigidbody;
            if (rb != null && (!rb.isKinematic && rb.mass < 60f || h.collider.transform.IsChildOf(transform))) continue;    // stones, props: stepped through as before
            best = h.point.y; bc = h.collider; n = h.normal;
        }
        if (bc == null) return false;
        y = best;
        if (n.y < 0.6f) n = Vector3.up;     // an edge or a wall: the sole stays level
        if (bc is TerrainCollider)
        {
            var w = SoilWorld.Instance;
            if (w != null && w.Active) { float s = w.SurfaceHeight(p); if (!float.IsNaN(s) && Mathf.Abs(s - y) < 0.4f) y = s; }
        }
        return true;
    }

    // The ankle and the foot's rotation for a sole on the ground at 'plant', pitched about its heel (+) or its toe (-).
    void FootPose(Vector3 plant, float fyaw, Vector3 n, float pitchDeg, out Vector3 ankle, out Quaternion rot)
    {
        Vector3 fwd = Vector3.ProjectOnPlane(YawDir(fyaw), n).normalized, right = Vector3.Cross(n, fwd);
        float lever = pitchDeg >= 0 ? -HeelBack : ToeAhead;
        Quaternion tip = Quaternion.AngleAxis(-pitchDeg, right);
        ankle = plant + fwd * lever + tip * (-fwd * lever + n * rig.ankle);
        rot = tip * Quaternion.LookRotation(fwd, n);
    }

    // How high the ankle is over the sole's lowest point at a pitch.
    float SoleBelow(float pitchDeg) => rig.ankle * Mathf.Cos(pitchDeg * Mathf.Deg2Rad) + Mathf.Sin(Mathf.Abs(pitchDeg) * Mathf.Deg2Rad) * (pitchDeg >= 0 ? HeelBack : ToeAhead);

    // Where the root will be in t seconds and how fast (the controller moves the velocity towards the wish at a fixed rate; a
    // turn goes on turning).
    void Predict(float t, out Vector3 pos, out Vector3 vel)
    {
        Vector3 v = planarVel * blockR, w = wishNow * blockR, d = w - v;
        float acc = Mathf.Max(1f, Grounded ? Acceleration : Acceleration * AirControl), t1 = d.magnitude / acc;
        if (t <= t1 || t1 < 1e-4f)
        {
            Vector3 a = t1 < 1e-4f ? Vector3.zero : d / t1;
            pos = v * t + a * (0.5f * t * t); vel = v + a * t;
        }
        else { pos = (v + w) * (0.5f * t1) + w * (t - t1); vel = w; }
        float turn = Mathf.Clamp(yawRate * t, -60f, 60f);
        if (gaitMoving && Mathf.Abs(turn) > 0.5f) { pos = Quaternion.Euler(0, turn * 0.5f, 0) * pos; vel = Quaternion.Euler(0, turn, 0) * vel; }
        pos += transform.position;
    }

    // ---------------------------------------------------------------- one frame

    // The whole body's pose without items (LateUpdate, after the Animator). 'still' = getting up: stand here, don't step.
    bool gaitStill;
    void GaitPose(bool still = false)
    {
        if (rig == null) return;
        gaitStill = still;
        if (!gaitOn) GaitReset();
        float dt = Time.deltaTime;
        if (still) { wishNow = Vector3.zero; gv = gAcc = Vector3.zero; }
        if ((transform.position - rootPrev).sqrMagnitude > 4f) GaitReset();     // moved by something else
        if (dt > 0) { phaseOff *= Mathf.Exp(-dt * 11f); GaitState(dt, still); PlanFeet(dt, still); }
        PoseBody(dt);
        PoseFeet(dt);
        PoseSpine(dt);
        PoseArms(dt);
        rootPrev = transform.position;
    }

    void GaitState(float dt, bool still)
    {
        // speed as it really is (a wall stops it), and the acceleration behind it
        Vector3 v = still ? Vector3.zero : Flat(Velocity);
        float pv = planarVel.magnitude;
        float rNow = pv > 0.3f ? Mathf.Clamp01(Vector3.Dot(v, planarVel) / (pv * pv)) : 1f;
        if (mantle.active || !Grounded && airTime > 0.1f) rNow = 1f;
        blockR = Mathf.Lerp(blockR, rNow, 1f - Mathf.Exp(-dt * 12f));
        gvPrev = gv;
        gv = Vector3.Lerp(gv, v, 1f - Mathf.Exp(-dt * 30f));
        gAcc = Vector3.Lerp(gAcc, Vector3.ClampMagnitude((gv - gvPrev) / dt, 14f), 1f - Mathf.Exp(-dt * 25f));
        yawRate = Mathf.Lerp(yawRate, Mathf.DeltaAngle(yawPrev, yaw) / dt, 1f - Mathf.Exp(-dt * 15f)); yawPrev = yaw;
        float speed = gv.magnitude, wish = still ? 0 : wishNow.magnitude * blockR;

        // on the ground as of this frame's move (Grounded is last frame's)
        bool down = Grounded || cc.enabled && cc.isGrounded && fallSpeed <= 0;
        crouchS.Step(Crouch, 15f, 0.72f, dt);
        // a step up or down (the controller climbs it in one frame): the body follows on its legs
        float dy = transform.position.y - rootPrev.y;
        if (Grounded && !mantle.active && airTime < 0.05f && !airborne)
        {
            float slope = speed * dt * 1.3f + 0.012f;
            if (Mathf.Abs(dy) > slope) stepOff.x = Mathf.Clamp(stepOff.x - (dy - Mathf.Sign(dy) * slope * 0.5f), -0.45f, 0.45f);
        }
        stepOff.Step(0, 13f, 1f, dt);

        // in the air: time to the ground
        bool airNow = !down && !mantle.active && !still && (jumpedNow || airTime > 0.12f);
        if (!Grounded && !mantle.active)
        {
            float hgt = 20f;
            int c = Physics.RaycastNonAlloc(transform.position + Vector3.up * 0.3f, Vector3.down, groundHits, 20f, ~0, QueryTriggerInteraction.Ignore);
            for (int i = 0; i < c; i++) if (groundHits[i].collider != cc) hgt = Mathf.Min(hgt, groundHits[i].distance - 0.3f);
            tLand = (fallSpeed + Mathf.Sqrt(Mathf.Max(0, fallSpeed * fallSpeed + 2f * 9.81f * Mathf.Max(hgt, 0)))) / 9.81f;
        }
        if (mantled && !mantle.active)
        {
            // up on the ledge: each foot stands where the climb put it, the usual steps bring them in
            airborne = false;
            foreach (var f in feet)
            {
                f.air = f.swing = false; f.stance = 0.02f; f.landPitch = f.pitch; f.plant = f.ankle; f.n = Vector3.up;
                Ground(f.plant, transform.position.y, out float gy, out f.n); f.plant.y = gy;
                FootPose(f.plant, f.yaw, f.n, f.pitch, out var fa, out _); f.off = Vector3.ClampMagnitude(f.ankle - fa, 0.3f); f.offV = Vector3.zero;
            }
        }
        if (mantle.active && !mantled) foreach (var f in feet) ToAir(f);       // the climb takes the feet from where they are now
        mantled = mantle.active;
        if (airNow && !airborne) TakeOff();
        else if (airborne && (down || mantle.active)) TouchDown(dt);
        airW = Mathf.MoveTowards(airW, airborne ? 1 : 0, dt * (airborne ? 7f : 5f));
        comp.Step(0, airborne ? 15f : 8.5f, airborne ? 0.9f : 0.62f, dt);
        comp.x = Mathf.Clamp(comp.x, -0.45f, 0.06f);
        landFlex.Step(Mathf.Max(0, -comp.x), 14f, 0.8f, dt);

        // which gait, how fast the legs go
        float moveTarget = gaitMoving || airborne ? 1 : 0;
        moveW = Mathf.MoveTowards(moveW, moveTarget, dt * 4.5f);
        float vG = Mathf.Max(speed, wish * 0.85f);
        runG = Mathf.MoveTowards(runG, Crouch > 0.5f ? 0 : Sm(2.05f, 2.7f, vG), dt * 5f);
        sprintG = Mathf.MoveTowards(sprintG, Parkour && Crouch < 0.5f ? Sm(3.6f, 5.4f, Vector3.Dot(gv, YawDir(yaw))) : 0, dt * 4f);
        sprintW = sprintG;

        // breath: rate and depth follow the work (time constants shorter than a real person's, so one notices)
        float work = airborne ? 0.5f : Mathf.Clamp01(speed * speed / 38f + (speed > 0.3f ? 0.07f : 0) + runG * 0.35f);
        Exertion = Mathf.Lerp(Exertion, work, 1f - Mathf.Exp(-dt / (work > Exertion ? 14f : 22f)));
        float perMin = Mathf.Lerp(13f, 44f, Mathf.Sqrt(Exertion) * Exertion + 0.25f * Exertion);
        float b0 = BreathPhase, b1 = b0 + dt * perMin / 60f;
        if (b0 < 0.45f && b1 >= 0.45f) Breathed?.Invoke(false);
        if (b1 >= 1f) { b1 -= 1f; Breathed?.Invoke(true); }
        BreathPhase = b1;
    }

    // ---------------------------------------------------------------- feet: when and where

    float StandStepTime => Mathf.Clamp(0.36f - Mathf.Abs(yawRate) * 0.0005f, 0.17f, 0.36f);

    void StartSwing(Step f, float duration, float clear, float kick)
    {
        f.swing = true; f.prog = 0; f.rate = 1f / Mathf.Max(duration, 0.08f);
        f.a0 = f.ankle; f.v0 = Vector3.ClampMagnitude(f.vel, 6f); f.yaw0 = f.yaw; f.pitch0 = f.pitch; f.n0 = f.n; f.pitchV0 = Mathf.Clamp(f.pitchVel, -500f, 300f); f.yaw0 = f.drawYaw;
        f.clear = clear * (1f + Rnd(0.12f)) + Mathf.Clamp(-comp.x * 0.3f, 0, 0.05f); f.kick = kick; f.len = 1f + Rnd(0.03f); f.jitter = Rnd(0.008f);
        f.off = f.offV = Vector3.zero; f.shift = 0;
        f.air = false;
    }

    // The stride starts somewhere else (a leg that couldn't wait): the feet do at once, the rest of the body eases over.
    void SetPhase(float to)
    {
        phaseOff = Mathf.Repeat(phaseOff + gaitPhase - to + 0.5f, 1f) - 0.5f;
        gaitPhase = to;
    }

    void PlanFeet(float dt, bool still)
    {
        float speed = gv.magnitude, wish = still ? 0 : wishNow.magnitude * blockR;
        Vector3 root = transform.position;

        // hips: towards the way it goes when moving, wound up under the look when standing
        bool wantMove = !still && wish > 0.2f;
        float offs = 0;
        if (wantMove || speed > 0.8f)
        {
            Vector3 d = wantMove ? wishNow : gv;
            float th = Mathf.DeltaAngle(yaw, Mathf.Atan2(d.x, d.z) * Mathf.Rad2Deg);      // the way it goes against the look
            // sideways: hips half way towards it, so the legs swing forwards rather than cross; backwards: the other end
            if (Mathf.Abs(th) > (backwards ? 80f : 100f)) backwards = true; else if (Mathf.Abs(th) < (backwards ? 80f : 100f)) backwards = false;
            float a = backwards ? Mathf.DeltaAngle(0, th + 180f) : th;
            offs = Mathf.Clamp(a * 0.45f, -42f, 42f) * (1f - 0.3f * crouchS.x);
            hipYaw = Mathf.SmoothDampAngle(hipYaw, yaw + offs, ref hipYawV, 0.11f, 900f, dt);
            turning = false; turnWait = 0;
        }
        else
        {
            float w = Mathf.DeltaAngle(hipYaw, yaw);
            turnWait = Mathf.Abs(w) > 9f && Mathf.Abs(yawRate) < 20f ? turnWait + dt : 0;
            if (!turning && (Mathf.Abs(w) > 38f || turnWait > 0.9f)) turning = true;
            if (turning)
            {
                hipYaw = Mathf.SmoothDampAngle(hipYaw, yaw, ref hipYawV, 0.13f, 700f, dt);
                if (Mathf.Abs(Mathf.DeltaAngle(hipYaw, yaw)) < 1.5f && Mathf.Abs(yawRate) < 10f) turning = false;
            }
            else hipYawV = Mathf.Lerp(hipYawV, 0, 1f - Mathf.Exp(-dt * 10f));
            float over = Mathf.DeltaAngle(hipYaw, yaw);
            if (Mathf.Abs(over) > 72f) hipYaw = yaw - Mathf.Sign(over) * 72f;      // no further than a spine twists
        }

        if (mantle.active) { gaitMoving = false; return; }
        if (airborne) { gaitMoving = false; return; }

        // the stride for this speed
        float vG = Mathf.Max(speed, wish * 0.9f), c = crouchS.x;
        Vector3 dir = vG > 0.05f ? (speed > 0.3f ? gv : wishNow).normalized : YawDir(hipYaw);
        float along = Vector3.Dot(dir, YawDir(hipYaw));
        Ground(root + dir * 0.4f, root.y, out float yA, out _); Ground(root - dir * 0.2f, root.y, out float yB, out _);
        float grade = Mathf.Clamp((yA - yB) / 0.6f, -0.6f, 0.6f); slopeNow = Mathf.Lerp(slopeNow, grade, 1f - Mathf.Exp(-dt * 8f));
        // walk: step length / cadence = 0.0065 m per step/min (constant over speed in people)
        float stepsMin = Mathf.Max(78f, Mathf.Sqrt(vG * 60f / 0.0065f)) * (1f + 0.45f * Sm(0f, 0.5f, 1f - Mathf.Abs(along)) + (along < 0 ? 0.12f : 0f));     // sideways and backwards: shorter, quicker steps
        stepsMin *= 1f + 0.45f * Mathf.Abs(slopeNow);
        float tWalk = 120f / stepsMin; tWalk = Mathf.Lerp(tWalk, Mathf.Min(tWalk, 1.12f), c);
        float tRun = Mathf.Lerp(0.76f, 0.68f, Mathf.InverseLerp(2.5f, 5f, vG)) * (along < 0.5f ? 0.88f : 1f) / (1f + 0.3f * Mathf.Abs(slopeNow));
        tRun = Mathf.Lerp(tRun, sprintPeriod, sprintG);
        stridePeriod = Mathf.Lerp(tWalk, tRun, runG);
        swingShare = Mathf.Lerp(Mathf.Lerp(0.35f, 0.39f, Mathf.InverseLerp(0.5f, 1.5f, vG)), Mathf.Lerp(0.66f, 0.75f, sprintG), runG);
        float clear = Mathf.Lerp(Mathf.Lerp(0.048f, 0.065f, c), Mathf.Lerp(0.16f, sprintKnee * 0.42f, sprintG), runG) + Mathf.Max(0, slopeNow) * 0.12f;
        float kick = Mathf.Lerp(0, Mathf.Lerp(38f, sprintKick * 68f, sprintG), runG) * Mathf.Clamp01(along + 0.3f);

        landT += dt;
        if (wantMove && !gaitMoving && landT > 0.1f)
        {
            // off: the foot that is further behind (or on the side it goes to) starts, quicker than a stride's step
            gaitMoving = true;
            Step a = feet[0], b = feet[1];
            Step first;
            if (a.swing != b.swing) first = a.swing ? a : b;
            else
            {
                float Score(Step f) => -Vector3.Dot(f.plant - root, dir) + 0.25f * f.side * Vector3.Dot(YawDir(hipYaw + 90f), dir);
                first = Score(a) > Score(b) + 0.01f ? a : b;
            }
            float u = first.swing ? first.prog * swingShare : 0;
            SetPhase(Mathf.Repeat(u + (first.side > 0 ? 0.5f : 0f), 1f)); if (moveW < 0.1f) phaseOff = 0;
            firstStep = first.swing ? 1f : Mathf.Lerp(1.35f, 1.7f, runG);
            if (!first.swing) StartSwing(first, stridePeriod * swingShare / firstStep, clear, kick);
        }
        else if (!wantMove && gaitMoving) gaitMoving = false;

        if (gaitMoving)
        {
            float rate = firstStep / stridePeriod, before = gaitPhase;
            gaitPhase = Mathf.Repeat(gaitPhase + rate * dt, 1f);
            for (int i = 0; i < 2; i++)
            {
                var f = feet[i]; float off = i == 1 ? 0.5f : 0f;
                float u = Mathf.Repeat(gaitPhase - off, 1f), u0 = Mathf.Repeat(before - off, 1f);
                if (f.swing) { f.rate = rate / swingShare; continue; }
                // lift: its turn in the stride, or the leg can't reach back any further
                float behind = Vector3.Dot(root - f.plant, dir);
                bool wrapped = u < u0;
                float reach = Mathf.Lerp(0.66f, 0.72f, runG) * rig.leg / 0.94f;
                bool far = behind > reach && (!feet[1 - i].swing || runG > 0.5f) || behind > reach + 0.12f || Flat(root - f.plant).magnitude > reach + 0.2f;
                if (!wrapped && !(far && f.stance > 0.08f)) continue;
                if (!wrapped) SetPhase(Mathf.Repeat(off, 1f));
                StartSwing(f, stridePeriod * swingShare / firstStep, clear, kick);
            }
        }
        else
        {
            // standing (or coming to a stop): a foot that isn't where it should stand steps there, one at a time
            Predict(2f, out Vector3 rest, out _);
            Step worst = null; float we = 0;
            foreach (var f in feet)
            {
                if (f.swing) { worst = null; we = float.MaxValue; break; }
            }
            if (we == 0)
                foreach (var f in feet)
                {
                    StandSpot(f, rest, out var p, out var fy);
                    float e = Flat(p - f.plant).magnitude / 0.11f, ey = Mathf.Abs(Mathf.DeltaAngle(fy, f.yaw)) / 22f;
                    float err = Mathf.Max(e, ey) + (Flat(root - f.plant).magnitude > 0.5f ? 3f : 0f);
                    if (f.stance > (landT < 0.4f ? 0.2f : 0.05f) && err > we) { we = err; worst = f; }
                }
            else if (Mathf.Abs(yawRate) > 200f || speed > 1.2f)
            {
                // turning fast or braking hard: the next foot goes before the last is quite down
                var sw = feet[0].swing ? feet[0] : feet[1]; var ot = feet[0].swing ? feet[1] : feet[0];
                if (sw.prog > 0.75f && !ot.swing && ot.stance > 0.05f)
                {
                    StandSpot(ot, rest, out var p, out var fy);
                    float e = Mathf.Max(Flat(p - ot.plant).magnitude / 0.11f, Mathf.Abs(Mathf.DeltaAngle(fy, ot.yaw)) / 22f);
                    if (e > 2f) { worst = ot; we = e; }
                }
            }
            if (worst != null && we > 1f)
                StartSwing(worst, StandStepTime * (speed > 1f ? 0.8f : 1f), Mathf.Lerp(0.035f, 0.055f, Mathf.Clamp01(we * 0.3f)), 0);
        }

        // swings on, landings
        foreach (var f in feet)
        {
            if (!f.swing) { f.stance += dt; SettleOnGround(f, dt); continue; }
            f.prog += f.rate * dt;
            float left = Mathf.Max(0, (1f - f.prog) / f.rate);
            // where it comes down
            Predict(left, out Vector3 rp, out Vector3 rv);
            Vector3 target; float ty;
            if (gaitMoving)
            {
                float lat = Mathf.Lerp(Mathf.Lerp(0.058f, 0.105f, c), Mathf.Lerp(0.04f, 0.03f, sprintG), runG) + f.jitter;
                float share = Mathf.Lerp(along > 0 ? 0.40f : 0.46f, 0.42f, runG);
                Vector3 stride = rv * (stridePeriod * (1f - swingShare) * share * f.len);
                stride = Vector3.ClampMagnitude(stride, Mathf.Lerp(0.40f, 0.44f, runG));
                float hy = hipYaw + yawRate * Mathf.Min(left, 0.25f);
                target = rp + stride + YawDir(hy + 90f) * f.side * lat + YawDir(hy) * (rig.hipZ - 0.03f);
                ty = hy + f.side * Mathf.Lerp(7f, 3f, runG);
            }
            else
            {
                Predict(2f, out Vector3 rest, out _);
                StandSpot(f, rest, out target, out ty);
                Vector3 far = Flat(target - rp);
                if (far.magnitude > 0.42f) target = rp + far.normalized * 0.42f;
            }
            // settle on the spot: it stops following the plan as it comes down
            float follow = f.prog < 0.05f ? 1f : 1f - Mathf.Exp(-dt * Mathf.Lerp(30f, 10f, f.prog));
            if (f.prog - f.rate * dt <= 1e-5f) follow = 1f;
            f.plant -= YawDir(f.yaw) * f.shift;
            f.plant = new Vector3(Mathf.Lerp(f.plant.x, target.x, follow), f.plant.y, Mathf.Lerp(f.plant.z, target.z, follow));
            f.yaw = Mathf.LerpAngle(f.yaw, ty, follow);
            LandingSpot(f, follow);
            if (f.prog >= 1f)
            {
                f.swing = false; f.stance = 0; f.prog = 1; f.landPitch = LandPitch(f, dir); f.pitch = f.landPitch + CrouchHeel(f);
                firstStep = 1f;
                FootDown?.Invoke(f.side < 0 ? 0 : 1, f.plant, f.yaw, f.touchSpeed, false);
            }
        }
    }
    float landT = 1f; bool backwards, mantled; float slopeNow;

    // Height and slope of the ground where the foot is going (heel, middle and ball: the highest carries it, a slope tilts it).
    void LandingSpot(Step f, float follow)
    {
        float ry = transform.position.y, y0 = 0; Vector3 F = YawDir(f.yaw), n0 = Vector3.up; float shift = 0;
        // no part of the sole under something higher (a step's face): a few cm on or back where there is room for the shoe
        for (int k = 0; k < Shifts.Length; k++)
        {
            Vector3 q = f.plant + F * Shifts[k];
            Ground(q, ry, out float y, out Vector3 n);
            if (k == 0) { y0 = y; n0 = n; }
            float plane = -(n.x * F.x + n.z * F.z) / Mathf.Max(n.y, 0.3f);
            bool Under(float d) { Ground(q + F * d, ry, out float yy, out _); return yy - (y + plane * d) > 0.05f; }
            if (Under(ToeAhead) || Under(BallAhead) || Under(-HeelBack)) continue;
            y0 = y; n0 = n; shift = Shifts[k]; break;
        }
        f.shift = Mathf.Lerp(f.shift, shift, f.prog < 0.1f ? 1f : 1f - Mathf.Exp(-Time.deltaTime * 16f));
        y0 = Mathf.Clamp(y0, ry - 0.5f, ry + 0.45f);
        float w = f.prog < 0.1f ? 1f : Mathf.Max(follow, 0.35f);
        f.plant.y = Mathf.Lerp(f.plant.y, y0, w);
        f.n = Vector3.Slerp(f.n, n0, w).normalized;
        f.plant += F * f.shift;
    }
    static readonly float[] Shifts = { 0f, 0.05f, -0.05f, 0.1f, -0.1f, 0.15f, -0.15f, 0.2f, -0.2f };

    // On the ground: the print sinks under it (soil), the hips turning further than an ankle lets them pivot it on its ball.
    void SettleOnGround(Step f, float dt)
    {
        if (f.stance < 0.35f)
        {
            Ground(f.plant + YawDir(f.yaw) * 0.05f, transform.position.y, out float y, out _);
            float plane = -(f.n.x * Mathf.Sin(f.yaw * Mathf.Deg2Rad) + f.n.z * Mathf.Cos(f.yaw * Mathf.Deg2Rad)) / Mathf.Max(f.n.y, 0.3f) * 0.05f;
            y -= plane;
            if (Mathf.Abs(y - f.plant.y) < 0.08f) f.plant.y = Mathf.MoveTowards(f.plant.y, y, dt * 0.4f);
        }
        float tw = Mathf.DeltaAngle(hipYaw, f.yaw), max = 52f;
        if (Mathf.Abs(tw) > max)
        {
            Vector3 ball = f.plant + YawDir(f.yaw) * BallAhead;
            f.yaw = hipYaw + Mathf.Sign(tw) * max;
            f.plant = ball - YawDir(f.yaw) * BallAhead;
        }
    }

    // Heel first walking and running forwards, toes first backwards and crouched, flat sideways.
    float LandPitch(Step f, Vector3 dir)
    {
        float cf = Vector3.Dot(dir, YawDir(f.yaw)), sp = Mathf.Clamp01(gv.magnitude / 1.2f);
        if (!gaitMoving) return 5f * sp * Mathf.Max(0, cf);
        float fwd = Mathf.Lerp(Mathf.Lerp(19f, 2f, crouchS.x), Mathf.Lerp(9f, -8f, sprintG), runG);
        return (cf > 0 ? fwd * cf : -13f * -cf) * sp - 9f * Mathf.Max(0, slopeNow) / 0.3f * sp;
    }

    // Crouched and still: the back foot on its ball.
    float CrouchHeel(Step f) => f.side > 0 ? -34f * Sm(0.35f, 1f, crouchS.x) * (1f - moveW) : 0f;

    void TakeOff()
    {
        airborne = true; gaitMoving = false;
        // the push: the hips give a little as the body goes up over feet still on the ground (pose only, the jump is immediate)
        if (jumpedNow) comp.v -= Mathf.Min(1.9f, Mathf.Max(0, fallSpeed) * 0.62f);
        // running: the leg that is ahead (or swinging there) leads
        Vector3 d = gv.sqrMagnitude > 0.2f ? gv.normalized : YawDir(hipYaw);
        float l = Vector3.Dot(feet[0].ankle, d) + (feet[0].swing ? 0.3f : 0), r = Vector3.Dot(feet[1].ankle, d) + (feet[1].swing ? 0.3f : 0);
        leadFoot = l > r ? 0 : 1;
        jumpedNow = false;
        bool fell = fallSpeed <= 0.5f;
        foreach (var f in feet) { f.air = false; if (f.swing || fell) ToAir(f); }
    }
    int leadFoot;

    void ToAir(Step f)
    {
        f.air = true; f.swing = false; f.prog = 0; f.rate = 1f / 0.24f;
        f.a0 = Quaternion.Inverse(Quaternion.Euler(0, hipYaw, 0)) * (f.ankle - transform.position);
        f.v0 = Quaternion.Inverse(Quaternion.Euler(0, hipYaw, 0)) * (f.vel - Flat(gv));
        f.v0.y = Mathf.Clamp(f.v0.y - (f.vel.sqrMagnitude < 0.01f ? 1.2f : 0f), -1.2f, 1.2f); f.v0 = Vector3.ClampMagnitude(f.v0, 4f);
        f.pitch0 = f.pitch; f.yaw0 = f.drawYaw; f.pitchV0 = Mathf.Clamp(f.pitchVel, -500f, 300f);
    }

    void TouchDown(float dt)
    {
        airborne = false; landT = 0;
        if (mantle.active) return;
        float hit = Mathf.Clamp(-fallSpeed, 0, 9f);
        float on = hit * Mathf.Lerp(0.85f, 0.45f, Mathf.InverseLerp(4f, 9f, hit));      // the body goes on down; hard ones are cushioned by what is left of the legs
        comp.v -= on;
        comp.x -= Mathf.Clamp((hit - on) * dt + Mathf.Min(0, Velocity.y) * dt, 0, 0.08f);         // what the ground stopped of this frame's fall
        bool run = wishNow.magnitude * blockR > 0.2f && gv.magnitude > 2.2f;
        for (int i = 0; i < 2; i++)
        {
            var f = feet[i];
            bool lead = i == leadFoot;
            f.air = false; f.swing = false;
            f.plant = Flat(f.ankle) + Vector3.up * transform.position.y; f.n = Vector3.up;
            f.yaw = hipYaw + f.side * 7f;
            if (Ground(f.plant, transform.position.y, out float y, out var n)) { f.plant.y = y; f.n = n; }
            if (run && !lead)
            {
                // goes straight on into the next step
                gaitMoving = true; landT = 1f; firstStep = 1f;
                float share = Mathf.Max(swingShare, 0.4f);
                float u = 0.12f; SetPhase(Mathf.Repeat(u + (f.side > 0 ? 0.5f : 0f), 1f));
                StartSwing(f, stridePeriod * share * (1f - u / share), 0.05f + 0.08f * runG, 25f * runG);
                f.v0.y = Mathf.Max(f.v0.y, -0.7f);         // pulled up as the other leg takes the weight
            }
            else
            {
                f.pitch = Mathf.Clamp(f.pitch, -35f, 15f); f.stance = 0; f.landPitch = f.pitch;
                FootPose(f.plant, f.yaw, f.n, f.pitch, out var a, out _);
                f.off = f.ankle - a; f.offV = Vector3.zero;
                FootDown?.Invoke(i, f.plant, f.yaw, Mathf.Max(hit, 0.4f), hit > 1f);
            }
        }
    }

    // ---------------------------------------------------------------- pelvis

    Vector3 hipNow; Quaternion pelvisQ, chestQ, headQ;      // root frame

    void PoseBody(float dt)
    {
        float t = Time.time, c = crouchS.x, speed = gv.magnitude;
        Quaternion root = transform.rotation, invRoot = Quaternion.Inverse(root);
        float hipRel = Mathf.DeltaAngle(yaw, hipYaw), ph = gaitPhase + phaseOff, s = swingShare;
        Vector3 localDir = speed > 0.1f ? Quaternion.Euler(0, -hipYaw, 0) * gv / speed : Vector3.forward;
        float along = localDir.z, w = moveW * Mathf.Clamp01(speed / 0.9f) * (1f - airW), walk = w * (1f - runG), run = w * runG;
        float idleW = (1f - moveW) * (1f - airW);

        // lean: the feet must push against the acceleration, so the body tips into it (a / g would be the whole body's; the
        // rest is in the legs), a little more into speed and hills; springy: it comes back past upright after a stop
        if (dt > 0)
        {
            Vector3 a = invRoot * gAcc;
            float g = 57.3f / 9.81f * 0.34f;
            leanF.Step(mantle.active ? 0 : Mathf.Clamp(a.z * g, -15f, 17f), 11f, 0.55f, dt);
            leanS.Step(mantle.active ? 0 : Mathf.Clamp(a.x * g, -13f, 13f), 11f, 0.55f, dt);
        }

        // weight shifts at rest: from one leg to the other every few seconds, more often when out of breath
        if (dt > 0)
        {
            idleAmp = Mathf.MoveTowards(idleAmp, 1f, dt * 0.8f);
            idleT += dt;
            if (idleT > shiftNext) { idleT = 0; shiftSide = -shiftSide * (0.75f + 0.25f * (float)gaitRandom.NextDouble()); shiftSide = Mathf.Clamp(Mathf.Sign(shiftSide) * Mathf.Max(0.55f, Mathf.Abs(shiftSide)), -1, 1); shiftNext = 3.5f + 5f * (float)gaitRandom.NextDouble(); }
            sway.Step(shiftSide, 2.6f, 0.95f, dt);
        }
        float aim = Hotbar != null && Hotbar.Current != null && Hotbar.Current.Zoom > 1.001f ? 0.25f : 1f; aim *= idleAmp;      // sights: keep still
        float shift = sway.x * idleW * aim * (1f - 0.6f * c);

        // stride: height (lowest in double support walking, in mid-stance running), sideways over the standing foot
        float bobW = Mathf.Lerp(0.012f, 0.021f, Mathf.InverseLerp(0.4f, 1.4f, speed)) * Mathf.Lerp(1f, 0.55f, c), bobR = Mathf.Lerp(0.040f, sprintBounce, sprintG);
        float up = walk * bobW * Cos01(2f * (ph - s * 0.5f + 0.015f)) - run * bobR * Cos01(2f * (ph - (s + 1f) * 0.5f));
        float side = -(walk * Mathf.Lerp(0.024f, 0.03f, c) + run * 0.012f) * Cos01(ph - (s + 1f) * 0.5f - 0.02f);

        float stand = StandHip;
        float h = stand - 0.018f * walk - Mathf.Lerp(0.05f, 0.075f, sprintG) * run - c * CrouchDrop - 0.006f * Mathf.Abs(shift);
        h += up + comp.x + stepOff.x - Mathf.Abs(slopeNow) * 0.08f * w - (gaitStill ? 0 : HandsDrop);
        // idle: the hips wander a few mm over the feet
        Vector3 hip = new Vector3(side + shift * 0.042f + idleW * aim * 0.005f * Drift(t, 1.3f), 0, rig.hipZ + idleW * aim * 0.006f * Drift(t * 0.8f, 5.1f));
        hip.z += -0.15f * c + 0.0035f * leanF.x - landFlex.x * 0.18f;
        hip.x += 0.0035f * leanS.x;
        gaitBob = new Vector3(hip.x, up, 0);        // what the eyes steady out (FollowHead)
        // standing: over the middle of the feet, wherever they are
        Vector3 reachTo = Quaternion.Inverse(root) * HandsShift;
        Vector3 mid = Quaternion.Euler(0, -yaw, 0) * Flat((feet[0].plant + feet[1].plant) * 0.5f - transform.position) - reachTo;
        float ov = mantle.active || airborne ? 0 : 1f - moveW;
        if (dt > 0) { pelvisX.Step(Mathf.Clamp(mid.x, -0.08f, 0.08f) * ov, 8f, 0.9f, dt); pelvisZ.Step(Mathf.Clamp(mid.z - rig.hipZ + 0.03f, -0.08f, 0.08f) * ov, 8f, 0.9f, dt); }
        hip.x += pelvisX.x * 0.8f; hip.z += pelvisZ.x * 0.8f;
        if (!gaitStill) hip += reachTo;       // towards something the hand can't reach (the left foot steps out under it: StandSpot)
        hip.y = h;
        if (mantle.active) hip = new Vector3(0, stand, rig.hipZ);

        // pelvis: turned with the leg that is ahead, dropped on the swinging side, tipped by lean and crouch
        float tw = Cos01(ph - s) * along;
        float pyaw = hipRel + tw * (5.5f * walk * Mathf.Lerp(1f, 0.6f, c) + Mathf.Lerp(9f, 10f, sprintG) * run) + idleW * aim * (-4f * shift + 1.2f * Drift(t * 0.7f, 2.2f));
        float list = -Cos01(ph - (s + 1f) * 0.5f + 0.06f) * (4.2f * walk + 5f * run);       // + = right side up
        float proll = list - 4.5f * shift - leanS.x * 0.45f;
        float ppitch = 1f * walk + 6f * run + sprintLean * 0.4f * sprintW + leanF.x * 0.45f + 24f * c + 60f * landFlex.x + 10f * Mathf.Clamp(slopeNow, -0.4f, 0.5f) * w
                       + airW * Mathf.Lerp(4f, 9f, runG) + MantleLean * 0.6f;
        pelvisQ = Quaternion.Euler(0, pyaw, 0) * Quaternion.Euler(ppitch, 0, proll);

        // chest: against the hips, towards the look; breathing
        float breath = BreathPhase < 0.45f ? Sm(0, 0.45f, BreathPhase) : 1f - Sm(0.45f, 0.95f, BreathPhase);
        breathNow = breath * Mathf.Lerp(1f, 2.6f, Exertion);
        float hold = Hotbar != null && Hotbar.Current != null && Hotbar.Current.Selected ? 1f : 0f;
        if (dt > 0)
        {
            float lagMax = Mathf.Lerp(24f, 9f, hold);
            chestYawS.x -= Mathf.DeltaAngle(yawPrevPose, yaw); headYawS.x -= Mathf.DeltaAngle(yawPrevPose, yaw); yawPrevPose = yaw;     // kept in the world, they catch up
            chestYawS.Step(hipRel * Mathf.Lerp(0.35f, 0.12f, hold), 13f, 0.85f, dt); chestYawS.x = Mathf.Clamp(chestYawS.x, -lagMax, lagMax);
            headYawS.Step(0, 26f, 0.85f, dt); headYawS.x = Mathf.Clamp(headYawS.x, -16f, 16f);
            headPitchS.Step(pitch, 26f, 0.85f, dt); chestPitchS.Step(pitch, 12f, 0.9f, dt);
        }
        float cpitch = 4f + 2f * walk + 10f * run + sprintLean * sprintW + leanF.x * 1.0f + 37f * c + 95f * landFlex.x + 16f * Mathf.Clamp(slopeNow, -0.3f, 0.5f) * w - 1.1f * breathNow
                       + 0.1f * chestPitchS.x + airW * 7f + MantleLean + 1.6f * (walk + run) * Cos01(2f * (ph - s) - 0.12f) + idleW * aim * 0.8f * Drift(t * 0.9f, 3.7f);
        float cyaw = chestYawS.x - tw * (6f * walk + Mathf.Lerp(13f, 15f, sprintG) * run) + idleW * aim * (2f * shift + 1.4f * Drift(t * 0.6f, 4.4f));
        float croll = -list * 0.45f + 2.6f * shift - leanS.x * 0.9f + idleW * aim * 0.5f * Drift(t * 0.7f, 6.6f);
        chestQ = Quaternion.Euler(0, cyaw, 0) * Quaternion.Euler(cpitch, 0, croll);

        // head: on the look, level, with a little life at rest
        float hpitch = headPitchS.x * 0.86f + 0.10f * cpitch + idleW * aim * 1.6f * Drift(t * 0.8f, 7.9f);
        float hyaw = headYawS.x - 0.12f * tw * 8f * run + idleW * aim * 3f * Drift(t * 0.55f, 9.2f);
        headQ = Quaternion.Euler(0, hyaw, 0) * Quaternion.Euler(hpitch, 0, croll * 0.25f - leanS.x * 0.15f);

        // set the pelvis: rotated about the hips
        bodyBone.rotation = root * pelvisQ * rig.body;
        hipNow = transform.TransformPoint(hip);
        bodyBone.position += hipNow - HipCenter;
    }
    float breathNow, yawPrevPose, armSign = 1f;
    /// <summary>Height of the hip joints over the ground standing: legs nearly straight.</summary>
    float StandHip => rig.ankle + Mathf.Sqrt(Mathf.Max(0.1f, 0.978f * 0.978f * rig.leg * rig.leg - 0.05f * 0.05f));
    float CrouchDrop => crouchHipDrop * 0.86f;

    // ---------------------------------------------------------------- feet and legs

    void PoseFeet(float dt)
    {
        Vector3 dir = gv.sqrMagnitude > 0.04f ? gv.normalized : YawDir(hipYaw);
        float speedK = Mathf.Clamp01(gv.magnitude / 1.1f), L = rig.leg;

        // where each ankle wants to be
        float needDrop = 0;
        for (int i = 0; i < 2; i++)
        {
            var f = feet[i];
            if (mantle.active) { MantleStep(f, dt); continue; }
            if (f.air || airborne && f.swing) { AirFoot(f, i, dt); continue; }
            float cf = Vector3.Dot(dir, YawDir(f.yaw));
            if (f.swing)
            {
                float p = Mathf.Clamp01(f.prog), dur = 1f / f.rate;
                float land = LandPitch(f, dir) + CrouchHeel(f);
                FootPose(f.plant, f.yaw, f.n, land, out Vector3 a1, out _);
                float down = gaitMoving ? Mathf.Lerp(0.30f, 0.85f, runG) : 0.22f;
                f.touchSpeed = down;
                Vector3 v1 = gv * 0.06f + Vector3.down * down;
                Vector3 a = Hermite(f.a0, f.v0 * dur, a1, v1 * dur, p);
                float rise = Mathf.Max(0, a1.y - f.a0.y - 0.02f), fall = Mathf.Max(0, f.a0.y - a1.y - 0.18f);
                if (rise > 0)
                {
                    // onto something higher: up first, then forward (the toe stays out of the step's face)
                    float pl = Sm(0.1f, 1f, p), rk = Mathf.Clamp01(rise / 0.12f);
                    a.x = Mathf.Lerp(a.x, Mathf.Lerp(f.a0.x, a1.x, pl), rk); a.z = Mathf.Lerp(a.z, Mathf.Lerp(f.a0.z, a1.z, pl), rk);
                    a.y += rise * rk * 0.32f * Bump(p, 0.3f);
                }
                a.y += (f.clear + rise * 0.25f + fall * 0.35f) * Bump(p, Mathf.Lerp(0.56f, 0.38f, runG));
                float off0 = p / 0.12f;             // the toe comes clear of the ground before it goes forward
                a.y += 0.017f * (1f - 0.5f * runG * Mathf.Clamp01(cf)) * off0 * Mathf.Exp(1f - off0) * (1f - p);
                f.pitch = Hermite(f.pitch0, f.pitchV0 * dur, land, 0, Mathf.Clamp01(p / 0.95f)) - f.kick * Bump(p, 0.27f);
                // never through the ground it passes over
                if (p > 0.08f && p < 0.97f)
                {
                    Ground(a + YawDir(f.yaw) * (f.pitch < 0 ? 0.1f : 0f), transform.position.y, out float gy, out _);
                    float min = gy + SoleBelow(f.pitch) + Mathf.Lerp(0.012f, 0.04f, runG) * Bump(p, 0.45f) - 0.002f;
                    if (a.y < min) a.y = min - f.a0.y < 0.06f ? min : Mathf.Lerp(a.y, min, Sm(0.02f, 0.36f, p));      // a step's face: up it over a few frames
                }
                f.ankle = a;
                float fy = Mathf.LerpAngle(f.yaw0, f.yaw, Sm(0.05f, 0.85f, p));
                f.drawYaw = fy;
                Vector3 n = Vector3.Slerp(f.n0, f.n, p);
                Vector3 fw = Vector3.ProjectOnPlane(YawDir(fy), n).normalized;
                f.rot = Quaternion.AngleAxis(-f.pitch, Vector3.Cross(n, fw)) * Quaternion.LookRotation(fw, n);
            }
            else
            {
                // down: the sole slaps flat, rolls, the heel comes up behind
                float flat = 1f - Sm(0f, Mathf.Lerp(0.11f, 0.06f, runG), f.stance);
                float q = gaitMoving ? Mathf.Clamp01((Mathf.Repeat(gaitPhase - (i == 1 ? 0.5f : 0f), 1f) - swingShare) / (1f - swingShare)) : 0;
                float off = cf > 0 ? -Mathf.Lerp(Mathf.Lerp(46f, 34f, crouchS.x), Mathf.Lerp(56f, 62f, sprintG), runG) * cf - 8f * (1f - cf) : -10f * (1f + cf) + 8f * -cf;
                float roll = q > 0 ? off * speedK * Sm(Mathf.Lerp(0.5f, 0.38f, runG), 1.04f, q) : 0;
                float want = f.landPitch * flat + roll;
                want += CrouchHeel(f);
                if (airborne) want = Mathf.Min(want, f.pitch);      // pushing off: the heel doesn't come down again (the reach below may not lift it on the last frame)
                f.pitch = dt > 0 ? Mathf.Lerp(f.pitch, want, 1f - Mathf.Exp(-dt * 40f)) : f.pitch;
                FootPose(f.plant, f.yaw, f.n, f.pitch, out f.ankle, out f.rot); f.drawYaw = f.yaw;
            }
            if (f.off.sqrMagnitude > 1e-8f && dt > 0)
            {
                f.off = Vector3.SmoothDamp(f.off, Vector3.zero, ref f.offV, 0.05f, 100f, dt);
                f.ankle += f.off;
            }
            // how far the pelvis has to come down for this leg to reach (a heel behind can come up instead)
            float weight = airborne ? 0 : f.swing ? Sm(0.35f, 0.95f, f.prog) : 1f;
            if (weight > 0)
            {
                Vector3 hp = f.hip.position, an = f.ankle;
                bool behind = Vector3.Dot(hp - an, YawDir(f.yaw)) > 0.05f;
                if (f.swing)
                {
                    // where it and the hips will be when it is down
                    FootPose(f.plant, f.yaw, f.n, LandPitch(f, dir), out an, out _);
                    hp += gv * ((1f - f.prog) / f.rate) + Vector3.up * (gv.magnitude * slopeNow * (1f - f.prog) / f.rate);
                }
                else if (behind)
                {
                    FootPose(f.plant, f.yaw, f.n, Mathf.Min(f.pitch, -52f), out an, out _);
                    weight *= 1f - 0.75f * runG;        // running it leaves the ground instead
                }
                float dh = Flat(hp - an).magnitude, max = 0.98f * L;
                float ok = an.y + Mathf.Sqrt(Mathf.Max(0.02f, max * max - dh * dh));
                needDrop = Mathf.Max(needDrop, (hp.y - ok) * weight);
            }
        }
        if (dt > 0)
        {
            // down as fast as it takes, up again gently
            if (needDrop > drop.x) { drop.Step(needDrop, 45f, 1f, dt); } else drop.Step(needDrop, 14f, 1f, dt);
        }
        if (!mantle.active) bodyBone.position -= Vector3.up * Mathf.Clamp(drop.x, 0, 0.45f);

        for (int i = 0; i < 2; i++)
        {
            var f = feet[i];
            if (!f.swing && !f.air && !mantle.active)
            {
                // still too far for the leg: up on the toes
                float max = 0.988f * L;
                if ((f.hip.position - f.ankle).sqrMagnitude > max * max && Vector3.Dot(f.hip.position - f.ankle, YawDir(f.yaw)) > -0.05f)
                {
                    float lo = f.pitch, hi = airborne ? -55f : -68f;
                    FootPose(f.plant, f.yaw, f.n, hi, out var ahi, out _);
                    if ((f.hip.position - ahi).sqrMagnitude < (f.hip.position - f.ankle).sqrMagnitude)
                    {
                        for (int k = 0; k < 9; k++)
                        {
                            float m = (lo + hi) * 0.5f;
                            FootPose(f.plant, f.yaw, f.n, m, out var am, out _);
                            if ((f.hip.position - am).sqrMagnitude > max * max) lo = m; else hi = m;
                        }
                        if (airborne && dt > 0) hi = Mathf.Max(hi, f.pitchPrev - 800f * dt);      // a push-off, not a flick
                        f.pitch = hi;
                        FootPose(f.plant, f.yaw, f.n, hi, out f.ankle, out f.rot);
                    }
                }
                if (airborne && (f.hip.position - f.ankle).magnitude > 1.0f * L) { f.vel = Vector3.zero; ToAir(f); }
            }
            SolveLeg(f, i);
            if (dt > 0) { f.vel = (f.ankle - f.prev) / dt; f.prev = f.ankle; f.pitchVel = Mathf.Lerp(f.pitchVel, (f.pitch - f.pitchPrev) / dt, 0.7f); f.pitchPrev = f.pitch; }
        }
    }

    // Two-bone leg with the knee between where the hips and the toes point; it never quite straightens.
    void SolveLeg(Step f, int i)
    {
        var leg = f.leg;
        Vector3 hp = leg.upper.position, to = f.ankle - hp;
        float L = rig.leg, d = to.magnitude, soft = 0.965f * L, most = 0.996f * L;
        float dd = d <= soft ? d : soft + (most - soft) * (1f - Mathf.Exp(-(d - soft) / (most - soft)));
        dd = Mathf.Max(dd, 0.28f * L);
        Vector3 dn = d > 1e-4f ? to / d : Vector3.down;
        Vector3 toe = f.rot * Vector3.forward, hipF = transform.rotation * (pelvisQ * Vector3.forward);
        Vector3 kneeDir = hipF * 0.55f + YawDir(f.drawYaw) * 0.45f + YawDir(hipYaw + 90f) * f.side * Mathf.Lerp(0.06f, 0.28f, crouchS.x);
        if (mantle.active) kneeDir = mantle.fwd + Vector3.up * 0.4f;
        Vector3 bend = Vector3.ProjectOnPlane(kneeDir, dn);
        // a foot in front at hip height: the knee goes up
        if (bend.sqrMagnitude < 0.02f) bend = Vector3.ProjectOnPlane(Vector3.up + kneeDir, dn);
        bend.Normalize();
        float a = rig.thigh, b = rig.shin;
        float cosA = Mathf.Clamp((a * a + dd * dd - b * b) / (2f * a * dd), -1f, 1f), sinA = Mathf.Sqrt(1f - cosA * cosA);
        Vector3 knee = hp + (dn * cosA + bend * sinA) * a, end = hp + dn * dd;
        Vector3 shin = end - knee;
        // where the knee points, square to each bone
        Vector3 kn = bend * cosA - dn * sinA;
        leg.upper.rotation = Quaternion.LookRotation(knee - hp, kn) * rig.thighRef[i];
        Vector3 sn = Vector3.ProjectOnPlane(bend, shin);
        leg.lower.rotation = Quaternion.LookRotation(shin, sn.sqrMagnitude > 1e-6f ? sn : kn) * rig.shinRef[i];
        gaitAnkleErr = (f.ankle - leg.end.position).magnitude;
        // the foot sits on the shin's end (the few mm the soft knee leaves are taken by a foot in the air, not by one that stands)
        bool stands = !f.swing && !f.air && !mantle.active;
        leg.foot.SetPositionAndRotation(stands ? leg.end.position + Vector3.ClampMagnitude(f.ankle - leg.end.position, 0.03f) : leg.end.position, f.rot * rig.footRef[i]);
    }

    // In the air: from where it left the ground into the jump's shape, reaching for the ground as it comes.
    void AirFoot(Step f, int i, float dt)
    {
        Quaternion hy = Quaternion.Euler(0, hipYaw, 0);
        Vector3 rel = Quaternion.Inverse(hy) * gv;
        float sp = Mathf.Clamp01(Vector3.Dot(rel, Vector3.forward) / 3f), L = rig.leg, hipY = StandHip;
        bool lead = i == leadFoot;
        float reach = 1f - Sm(0.06f, 0.34f, tLand), rise = 1f - Sm(0.08f, 0.30f, airTime);
        // standing jump: legs trail straight, then the knees come up a little, one more than the other, then down for the ground
        Vector3 st = new Vector3(f.side * 0.105f, hipY - L * Mathf.Lerp(0.80f + (lead ? -0.035f : 0.03f), 0.95f, Mathf.Max(rise, reach)), Mathf.Lerp(lead ? 0.12f : 0.0f, lead ? 0.09f : 0.02f, reach) - rise * 0.05f);
        float sPitch = Mathf.Lerp(-26f, -10f, reach) - 26f * rise;
        // running jump: one leg ahead with the knee up, the other trails
        Vector3 ru = lead ? new Vector3(f.side * 0.06f, hipY - L * Mathf.Lerp(0.70f, 0.90f, reach), Mathf.Lerp(0.36f, 0.30f, reach))
                          : new Vector3(f.side * 0.07f, hipY - L * Mathf.Lerp(0.66f, 0.72f, reach), Mathf.Lerp(-0.44f, -0.28f, reach));
        float rPitch = lead ? Mathf.Lerp(-8f, 8f, reach) : Mathf.Lerp(-62f, -48f, reach);
        Vector3 want = Vector3.Lerp(st, ru, sp); float wp = Mathf.Lerp(sPitch, rPitch, sp);
        want.y += comp.x * 0.5f;
        f.prog = Mathf.Min(1f, f.prog + f.rate * dt);
        float p = f.prog;
        Vector3 loc = Hermite(f.a0, f.v0 / f.rate, want, Vector3.zero, p);
        f.pitch = Hermite(f.pitch0, f.pitchV0 / f.rate, wp, 0, p);
        Vector3 a = transform.position + hy * loc;
        if (tLand < 0.3f)
        {
            Ground(a, transform.position.y, out float gy, out _);
            float min = gy + SoleBelow(f.pitch); if (a.y < min) a.y = min;
        }
        f.ankle = a; f.yaw = Mathf.LerpAngle(f.yaw0, hipYaw + f.side * 6f, Sm(0, 1, p));
        Vector3 fw = YawDir(f.yaw);
        f.rot = Quaternion.AngleAxis(-f.pitch, Vector3.Cross(Vector3.up, fw)) * Quaternion.LookRotation(fw, Vector3.up);
        f.plant = new Vector3(a.x, transform.position.y, a.z); f.drawYaw = f.yaw;
    }

    void MantleStep(Step f, float dt)
    {
        if (!f.air) { ToAir(f); f.prog = 1; }
        Vector3 start = transform.position + Quaternion.Euler(0, hipYaw, 0) * f.a0;
        f.ankle = MantleFoot(f.side, start);
        // toes on the wall face, flat on the top, pointing down while it hangs
        float want = f.side > 0 ? (MantleT < 0.42f ? 12f : MantleT < 0.62f ? -30f : 0f) : (MantleT < 0.5f ? -55f : MantleT < 0.75f ? -30f : 0f);
        if (dt > 0) f.pitch = Mathf.Lerp(f.pitch, want, 1f - Mathf.Exp(-dt * 14f));
        f.yaw = Mathf.LerpAngle(f.yaw, Mathf.Atan2(mantle.fwd.x, mantle.fwd.z) * Mathf.Rad2Deg + f.side * 6f, 1f - Mathf.Exp(-dt * 10f));
        Vector3 fw = YawDir(f.yaw);
        f.rot = Quaternion.AngleAxis(-f.pitch, Vector3.Cross(Vector3.up, fw)) * Quaternion.LookRotation(fw, Vector3.up);
        f.plant = f.ankle - Vector3.up * SoleBelow(f.pitch); f.n = Vector3.up; f.stance = 0; f.landPitch = f.pitch; f.drawYaw = f.yaw;
        hipYaw = Mathf.SmoothDampAngle(hipYaw, Mathf.Atan2(mantle.fwd.x, mantle.fwd.z) * Mathf.Rad2Deg, ref hipYawV, 0.1f, 900f, dt * 0.5f);
    }

    // ---------------------------------------------------------------- spine, head, arms

    void PoseSpine(float dt)
    {
        Quaternion root = transform.rotation;
        gHips.rotation = root * pelvisQ * rig.hips;
        gAbdomen.rotation = root * Quaternion.Slerp(pelvisQ, chestQ, 0.38f) * rig.abdomen;
        gTorso.rotation = root * Quaternion.Slerp(pelvisQ, chestQ, 0.75f) * rig.torso;
        chest.rotation = root * chestQ * rig.chest;
        neck.rotation = root * Quaternion.Slerp(chestQ, headQ, 0.5f) * rig.neck;
        head.rotation = root * headQ * rig.head;
    }

    void PoseArms(float dt)
    {
        float t = Time.time, c = crouchS.x, ph = gaitPhase + phaseOff, s = swingShare, speed = gv.magnitude;
        float w = moveW * Mathf.Clamp01(speed / 0.8f) * (1f - airW), walk = w * (1f - runG), run = w * runG;
        float along = speed > 0.1f ? Vector3.Dot(gv / speed, YawDir(hipYaw)) : 1f, idleW = (1f - moveW) * (1f - airW);
        Quaternion cw = transform.rotation * chestQ;
        Vector3 R = cw * Vector3.right, F = cw * Vector3.forward, U = cw * Vector3.up;

        // the arms hang from the shoulders: they lag behind what the chest does (0.6 m pendulums, held loosely)
        if (dt > 0)
        {
            Vector3 a = Quaternion.Inverse(transform.rotation) * gAcc;
            float dv = Grounded || !airborne ? 0 : (fallSpeed - vyPrev) / dt; vyPrev = fallSpeed;
            float f = Mathf.Clamp(-a.z * 2.6f, -26f, 26f), sd = Mathf.Clamp(-a.x * 2.2f, -18f, 18f);
            float lift = airborne ? Mathf.Clamp(-fallSpeed * 7f, 0, 34f) + 9f : 0f;      // falling: out to the sides for balance
            armFL.Step(f, 7.5f, 0.42f, dt); armFR.Step(f * 0.92f, 7.0f, 0.42f, dt);
            armSL.Step(-sd + lift, 8f, 0.5f, dt); armSR.Step(sd + lift * 0.9f, 7.6f, 0.5f, dt);
        }
        float amp = (walk * 21f * Mathf.Clamp(speed / 1.4f, 0.5f, 1.25f) * Mathf.Lerp(1f, 0.55f, c) + run * 34f) * (0.35f + 0.65f * Mathf.Abs(along)) * (1f - sprintW);
        if (dt > 0) armSign = Mathf.MoveTowards(armSign, along >= -0.1f ? 1f : -1f, dt * 5f);
        float sgn = armSign;
        for (int k = 0; k < 2; k++)
        {
            var arm = k == 0 ? armL : armR; var sh = k == 0 ? shoulderL : shoulderR; float side = k == 0 ? -1f : 1f;
            Quaternion B(Quaternion[,] q) => Quaternion.Slerp(Quaternion.Slerp(q[0, k], q[1, k], moveW * (1f - airW)), q[2, k], Mathf.Max(run, airW * 0.35f));
            // the shoulder girdle: up with the breath, forward with the arm
            float legK = k == 0 ? 0.5f : 0f;                            // the right arm goes with the left leg
            float sw = Cos01(ph - s - legK - 0.03f) * sgn, swLate = Cos01(ph - s - legK - 0.10f) * sgn;
            sh.localRotation = B(rig.armShoulder);
            sh.rotation = Quaternion.AngleAxis(side * (1.5f * breathNow + 4f * airW), F) * Quaternion.AngleAxis(-side * sw * 5f * run, U) * sh.rotation;
            arm.upper.localRotation = B(rig.armUpper);
            arm.lower.localRotation = B(rig.armLower);
            arm.wrist.localRotation = B(rig.armWrist);
            float fwd = sw * amp + 3f * walk * sgn + (k == 0 ? armFL.x : armFR.x) + 20f * c + 14f * airW + idleW * 1.8f * Drift(t * 0.9f, 11f + k * 3f) + 55f * landFlex.x;
            float outw = Mathf.Max(-3f, k == 0 ? armSL.x : armSR.x) + 7f * c + idleW * 0.8f * Drift(t * 0.7f, 17f + k * 5f) + 2f * run;
            // gravity: hanging, whatever the chest leans
            float hang = 0.72f * Mathf.Max(0, Mathf.Atan2(Vector3.Dot(U, transform.forward), Vector3.Dot(U, transform.up)) * Mathf.Rad2Deg) * (1f - 0.5f * run) * (1f - sprintW);
            arm.upper.rotation = Quaternion.AngleAxis(-(fwd + hang), R) * Quaternion.AngleAxis(side * outw, F) * arm.upper.rotation;
            if (run > 0.01f) arm.upper.rotation = Quaternion.AngleAxis(-side * Mathf.Max(0, sw) * 14f * run, U) * arm.upper.rotation;    // the fist comes in front of the chest
            float elbow = walk * (4f + 9f * (swLate + 1f) * 0.5f) + run * (30f + 14f * swLate) + 24f * c + 26f * airW + 3f * idleW + 60f * landFlex.x;
            arm.lower.rotation = Quaternion.AngleAxis(-elbow, R) * arm.lower.rotation;
            if (sprintW > 0.01f) SprintArm(arm, side, sprintW, cw);
            if (gaitStill) Curl(arm, side, 0.22f);      // else the fingers are the hands' (Fingers, AstronautHands.cs)
        }
    }

    /// <summary>Turn a bone so that it points along <paramref name="dir"/> (by <paramref name="w"/>).</summary>
    static void AimBone(Transform bone, Transform child, Vector3 dir, float w)
    {
        Quaternion q = Quaternion.FromToRotation(child.position - bone.position, dir);
        bone.rotation = (w >= 1f ? q : Quaternion.Slerp(Quaternion.identity, q, w)) * bone.rotation;
    }
}
