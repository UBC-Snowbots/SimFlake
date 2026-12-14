using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using Object = UnityEngine.Object;

/// <summary>
/// The arm itself (Arm.prefab: its own fingers, steppers, backlash and flex) doing prop jobs in tests. It is driven as RoverFlake2
/// would, with velocity commands to its six motors and the gripper's, from an inverse kinematics of the stiff, play-free arm; what
/// the real one lacks in stiffness shows as the pads not being where they were sent. Like an operator with a camera it corrects that
/// slowly while the arm is unloaded, and not while it pushes on something.
/// The question is what props and gripper do to each other, not what this arm can reach or lift, so:
///   - it stands on a stiff carriage (x, y, z, yaw) that parks it where the job is comfortable and carries it over distances (the rover);
///   - its axes' motors are <see cref="Strength"/> times as strong and nothing breaks. The gripper's motor, the gears' stiffness and
///     play, and the flex of tubes and brackets are the arm's own.
/// The load on the pads is worked out from the joints' torques less the arm's weight (as a torque-sensing arm does).
/// </summary>
public sealed class ArmRig : PadRig
{
    public static float Strength = 5f;
    /// <summary>Trying out: the pads' friction, 0 = the model's.</summary>
    public static float PadMu;
    public static int PosIterations = 30, VelIterations = 20;
    /// <summary>One closed finger's thickness at the tip along the closing axis, m (measured on the model).</summary>
    public static float FingerT { get; private set; }
    /// <summary>How wide the pads are, m.</summary>
    public static float PadWide { get; private set; }
    /// <summary>From the grip frame's origin (the middle of the gripping strips) to the fingertips, m.</summary>
    public const float TipAhead = 0.0075f;
    public static bool Measured { get; private set; }

    const int Axes = 6, N = 10;         // carriage x, y, z, yaw + six joints
    internal const float Len = 0.3f;             // rad -> m in the errors
    static GameObject prefab;
    static Vector3 tcpPos; static Quaternion tcpRot; static float gapAtZero;

    readonly GameObject root;
    readonly ArticulationBody[] lift = new ArticulationBody[4];
    readonly ArmController arm;
    readonly ArticulationBody hand;
    readonly Vector3 home; readonly Quaternion homeRot;
    readonly double[] s = new double[N], last = new double[N];      // commanded: m, rad
    readonly Link[] chain;
    Vector3 aimP, biasP; Quaternion aimR; Vector3 biasR;
    Vector3 force, torque, calmForce, tareF, tareT; bool far;
    /// <summary>The farthest the plan itself was from what was asked (joints at their stops), since the last ResetPeaks: m, rad.</summary>
    public float PlanOff { get; private set; }
    public float PlanTurn { get; private set; }
    public override Vector3 Force => force;
    public ArmController Arm => arm;

    public override Vector3 TargetPos => aimP;
    public override Quaternion TargetRot => aimR;
    /// <summary>Where the pads are, from the hand (ee_base_link); after <see cref="Measure"/>.</summary>
    internal static (Vector3 p, Quaternion r) Palm(Transform hand) => (hand.TransformPoint(tcpPos), hand.rotation * tcpRot);
    internal static float GapOf(ArmController a) { var f = a.Fingers; return gapAtZero - (f[1].jointPosition[0] - f[0].jointPosition[0]); }
    public override Vector3 PalmPos => Palm(hand.transform).p;
    public override Quaternion PalmRot => Palm(hand.transform).r;
    public override float Gap
    {
        get
        {
            return GapOf(arm);
        }
    }

    // ---- the stiff arm ---------------------------------------------------------------------------------------------------------
    /// <summary>One body on the way from link_0 to the hand: where it sits on its parent at zero, and the axis it turns about (if it is an axis).</summary>
    internal struct Link { public Vector3 p, at, axis; public Quaternion r; public int joint; public float lo, hi; }

    internal static Link[] Chain(ArmController a)
    {
        var hand = a.GetComponentsInChildren<ArticulationBody>(true).First(b => b.name == "ee_base_link");
        var list = new List<Link>();
        for (var b = hand; b.name != "link_0"; b = b.transform.parent.GetComponentInParent<ArticulationBody>(true))
        {
            int j = -1; for (int i = 0; i < Axes; i++) if (a.Joint(i) == b || b.name == "link_" + (i + 1)) j = i;
            list.Add(new Link { p = b.transform.localPosition, r = b.transform.localRotation, at = b.anchorPosition, axis = b.anchorRotation * Vector3.right, joint = j, lo = b.xDrive.lowerLimit * Mathf.Deg2Rad, hi = b.xDrive.upperLimit * Mathf.Deg2Rad });
        }
        list.Reverse();
        return list.ToArray();
    }

    /// <summary>The grip frame for joint angles q (from index o), and each joint's axis and a point on it.</summary>
    internal static void Forward(Link[] chain, Vector3 p, Quaternion r, double[] q, int o, out Vector3 tp, out Quaternion tr, Vector3[] at, Vector3[] axis)
    {
        foreach (var l in chain)
        {
            p += r * l.p; r *= l.r;
            if (l.joint < 0) continue;
            Vector3 c = p + r * l.at, ax = r * l.axis;
            at[l.joint] = c; axis[l.joint] = ax;
            var turn = Quaternion.AngleAxis((float)(q[o + l.joint] * Mathf.Rad2Deg), ax);
            p = c + turn * (p - c); r = turn * r;
        }
        tp = p + r * tcpPos; tr = r * tcpRot;
    }

    internal static Vector3 RotVec(Quaternion from, Quaternion to)
    {
        var q = to * Quaternion.Inverse(from);
        if (q.w < 0) q = new Quaternion(-q.x, -q.y, -q.z, -q.w);
        var v = new Vector3(q.x, q.y, q.z); float m = v.magnitude;
        return m < 1e-9f ? Vector3.zero : v / m * (2 * Mathf.Atan2(m, q.w));
    }

    /// <summary>Least-squares solution of J x = e with a weight per unknown and damping (6 rows).</summary>
    internal static double[] Solve(double[,] J, double[] e, double[] w, double damp)
    {
        int n = w.Length; var A = new double[6, 7];
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 6; j++) { double t = 0; for (int k = 0; k < n; k++) t += J[i, k] * w[k] * J[j, k]; A[i, j] = t + (i == j ? damp : 0); }
            A[i, 6] = e[i];
        }
        for (int c = 0; c < 6; c++)
        {
            int best = c; for (int i = c + 1; i < 6; i++) if (Math.Abs(A[i, c]) > Math.Abs(A[best, c])) best = i;
            if (Math.Abs(A[best, c]) < 1e-15) return new double[n];
            for (int k = 0; k < 7; k++) (A[c, k], A[best, k]) = (A[best, k], A[c, k]);
            for (int i = 0; i < 6; i++) if (i != c) { double f = A[i, c] / A[c, c]; for (int k = c; k < 7; k++) A[i, k] -= f * A[c, k]; }
        }
        var x = new double[n];
        for (int k = 0; k < n; k++) for (int i = 0; i < 6; i++) x[k] += w[k] * J[i, k] * A[i, 6] / A[i, i];
        return x;
    }

    internal static double[,] Jacobian(Vector3 tp, Vector3 yawAt, Vector3[] at, Vector3[] axis, bool carriage)
    {
        int o = carriage ? 4 : 0; var J = new double[6, o + Axes];
        void Put(int c, Vector3 lin, Vector3 ang) { for (int k = 0; k < 3; k++) { J[k, c] = lin[k]; J[3 + k, c] = ang[k] * Len; } }
        if (carriage)
        {
            Put(0, Vector3.right, Vector3.zero); Put(1, Vector3.up, Vector3.zero); Put(2, Vector3.forward, Vector3.zero);
            Put(3, Vector3.Cross(Vector3.up, tp - yawAt), Vector3.up);
        }
        for (int i = 0; i < Axes; i++) Put(o + i, Vector3.Cross(axis[i], tp - at[i]), axis[i]);
        return J;
    }

    // ---- setting up --------------------------------------------------------------------------------------------------------------
    /// <summary>Look at the model once: where the pads are on the hand, how far apart at zero, how thick the fingertips are.</summary>
    public static IEnumerator Measure()
    {
        if (Measured) yield break;
        foreach (var e in RoverCatalog.Load().rovers) if (e.prefab != null && e.prefab.TryGetComponent(out RoverPayload p) && p.armPrefab != null) prefab = p.armPrefab;
        var staging = new GameObject("staging"); staging.SetActive(false);
        var go = Object.Instantiate(prefab, staging.transform); go.name = "arm (being measured)";
        go.transform.position = new Vector3(0, 60, 0);
        go.transform.SetParent(null, true); go.SetActive(true); Object.Destroy(staging);
        yield return new WaitForFixedUpdate();
        var a = go.GetComponent<ArmController>();
        var hand = a.GetComponentsInChildren<ArticulationBody>().First(b => b.name == "ee_base_link").transform;
        Collider[] Of(ArticulationBody f) => f.GetComponentsInChildren<Collider>().Where(c => c.sharedMaterial != null).ToArray();      // the pads, not the plates and racks
        var cl = Of(a.Fingers[0]); var cr = Of(a.Fingers[1]);
        Vector3 pl = default, pr = default; float best = 9;
        foreach (var x in cl) foreach (var y in cr)
        {
            Vector3 u0 = x.bounds.center, v0 = y.bounds.center;
            for (int i = 0; i < 20; i++) { v0 = Physics.ClosestPoint(u0, y, y.transform.position, y.transform.rotation); u0 = Physics.ClosestPoint(v0, x, x.transform.position, x.transform.rotation); }
            if (Vector3.Distance(u0, v0) < best) { best = Vector3.Distance(u0, v0); pl = u0; pr = v0; }
        }
        // closing axis = the fingers' slide; the approach = along the gripper (+y of link_6)
        var slide = a.Fingers[1].transform.rotation * a.Fingers[1].anchorRotation * Vector3.right;
        Vector3 u = (Vector3.Dot(slide, pr - pl) < 0 ? -slide : slide).normalized;
        Vector3 ap = Vector3.ProjectOnPlane(a.Joint(5).transform.up, u).normalized, w = Vector3.Cross(ap, u);
        float Reach(Collider[] cs, Vector3 d) => cs.Max(c => Vector3.Dot(Physics.ClosestPoint(hand.position + d * 5, c, c.transform.position, c.transform.rotation), d));
        float tip = Mathf.Min(Reach(cl, ap), Reach(cr, ap));
        float wide(Collider[] cs) => Reach(cs, w) + Reach(cs, -w);
        float mid = (Reach(cl, w) - Reach(cl, -w) + Reach(cr, w) - Reach(cr, -w)) / 4;
        // the faces of the gripping strips, by rays from the middle
        Vector3 c0 = (pl + pr) / 2; c0 += ap * (tip - TipAhead - Vector3.Dot(c0, ap)) + w * (mid - Vector3.Dot(c0, w));
        float Face(Collider[] cs, Vector3 from, Vector3 d) { float m = 9; foreach (var c in cs) if (c.Raycast(new Ray(from, d), out var h, 0.5f)) m = Mathf.Min(m, h.distance); return m; }
        float dl = Face(cl, c0, -u), dr = Face(cr, c0, u);
        c0 += u * (dr - dl) / 2; gapAtZero = dl + dr;
        float ol = Face(cl, c0 - u * 0.3f, u), or = Face(cr, c0 + u * 0.3f, -u);
        FingerT = Mathf.Max(0.3f - ol, 0.3f - or) - gapAtZero / 2;
        PadWide = Mathf.Max(wide(cl), wide(cr));
        tcpPos = hand.InverseTransformPoint(c0); tcpRot = Quaternion.Inverse(hand.rotation) * Quaternion.LookRotation(ap, w);
        Debug.Log($"[ArmRig] pads {gapAtZero * 1000:0.0} mm apart at zero, {wide(cl) * 1000:0} / {wide(cr) * 1000:0} mm wide, fingertips {FingerT * 1000:0.0} mm thick in the middle of the strip; closest point of the fingers {best * 1000:0.0} mm");
        for (float back = 0.002f; back < 0.06f; back += 0.008f)
        {
            Vector3 q = c0 + ap * (TipAhead - back);
            Debug.Log($"[ArmRig]   {back * 1000:0} mm from the tips: faces {Face(cl, q, -u) * 1000:0.0} / {Face(cr, q, u) * 1000:0.0} mm from the middle, backs {(0.3f - Face(cl, q - u * 0.3f, u)) * 1000:0.0} / {(0.3f - Face(cr, q + u * 0.3f, -u)) * 1000:0.0}");
        }
        Object.Destroy(go);
        Measured = true;
        yield return new WaitForFixedUpdate();
    }

    /// <summary>The arm with its pads at a pose, <paramref name="gap"/> apart, its base on the <paramref name="side"/> of it.</summary>
    public ArmRig(Vector3 at, Quaternion rot, float gap, Vector3 side, float ground, bool slippery = false)
    {
        var staging = new GameObject("staging"); staging.SetActive(false);
        root = new GameObject("Arm rig (carriage)"); root.transform.SetParent(staging.transform, false);
        var go = Object.Instantiate(prefab, root.transform);
        arm = go.GetComponent<ArmController>();
        chain = Chain(arm);
        var q = Posture(at, rot, side, ground, out home, out homeRot, out string how);
        // the carriage: three slides and a turntable on a fixed root, far stiffer than the arm
        root.transform.SetPositionAndRotation(home, homeRot);
        var fix = root.AddComponent<ArticulationBody>(); fix.useGravity = false;
        Transform on = root.transform;
        for (int i = 0; i < 4; i++)
        {
            var t = new GameObject(new[] { "carriage x", "carriage y", "carriage z", "carriage yaw" }[i]).transform;
            t.SetParent(on, false); t.gameObject.layer = ArmController.ArmLayer;
            var b = t.gameObject.AddComponent<ArticulationBody>();
            b.useGravity = false; b.mass = 40; b.inertiaTensor = Vector3.one * 4; b.linearDamping = b.angularDamping = b.jointFriction = 0;
            b.jointType = i < 3 ? ArticulationJointType.PrismaticJoint : ArticulationJointType.RevoluteJoint;
            Vector3 ax = Quaternion.Inverse(homeRot) * (i == 0 ? Vector3.right : i == 2 ? Vector3.forward : Vector3.up);
            b.matchAnchors = true; b.anchorRotation = Quaternion.FromToRotation(Vector3.right, ax);
            if (i < 3) b.linearLockX = ArticulationDofLock.FreeMotion; else b.twistLock = ArticulationDofLock.FreeMotion;
            b.xDrive = new ArticulationDrive { driveType = ArticulationDriveType.Force, stiffness = i < 3 ? 3e7f : 3e6f, damping = i < 3 ? 2e5f : 2e4f, forceLimit = float.MaxValue };
            lift[i] = b; on = t;
        }
        go.transform.SetParent(on, false); go.transform.localPosition = Vector3.zero; go.transform.localRotation = Quaternion.identity;
        foreach (var b in go.GetComponentsInChildren<ArticulationBody>(true)) b.immovable = false;
        for (int i = 0; i < Axes; i++) { arm.motors[i] = Object.Instantiate(arm.motors[i]); arm.motors[i].holdingTorque *= Strength; }
        go.GetComponent<ArmBreakage>().breakable = false;
        if (!slippery && PadMu > 0)
            foreach (var c in go.GetComponentsInChildren<Collider>(true)) if (c.sharedMaterial != null) { c.material.staticFriction = PadMu; c.material.dynamicFriction = PadMu * 0.9f; }
        if (slippery)
        {
            var ice = new PhysicMaterial("Pad (no friction)") { staticFriction = 0, dynamicFriction = 0, frictionCombine = PhysicMaterialCombine.Minimum };
            foreach (var n in new[] { "finger_left", "finger_right" })
                foreach (var c in go.GetComponentsInChildren<ArticulationBody>(true).First(b => b.name == n).GetComponentsInChildren<Collider>(true)) c.sharedMaterial = ice;
        }
        root.transform.SetParent(null, true);
        root.SetActive(true); go.SetActive(true);
        // these don't stick when set while inactive (the whole carriage fell)
        fix.immovable = true; fix.solverIterations = PosIterations; fix.solverVelocityIterations = VelIterations;
        Object.Destroy(staging);
        for (int i = 0; i < Axes; i++) { arm.Joint(i).jointPosition = new ArticulationReducedSpace((float)q[i]); s[4 + i] = last[4 + i] = q[i]; }
        float each = (gapAtZero - gap) / 2;       // each finger's travel toward the other
        var fl = arm.Fingers; fl[0].jointPosition = new ArticulationReducedSpace(-each); fl[1].jointPosition = new ArticulationReducedSpace(each);
        hand = go.GetComponentsInChildren<ArticulationBody>().First(b => b.name == "ee_base_link");
        foreach (var b in go.GetComponentsInChildren<ArticulationBody>()) b.gameObject.AddComponent<Bump>().rig = this;
        aimP = at; aimR = rot;
        Debug.Log($"[ArmRig] {how}");
    }

    /// <summary>Joint angles that point the gripper as wanted from an upright base, comfortable ones: joints off their stops, the base on the
    /// given side and about deck height over the ground, elbow and wrist clear of the ground, not near a singularity.</summary>
    double[] Posture(Vector3 at, Quaternion rot, Vector3 side, float ground, out Vector3 basePos, out Quaternion baseRot, out string how)
    {
        var rnd = new System.Random(1); double best = double.MaxValue; double[] bestQ = null; basePos = at; baseRot = Quaternion.identity; how = "";
        var pa = new Vector3[Axes]; var ax = new Vector3[Axes]; var lim = new Link[Axes];
        foreach (var l in chain) if (l.joint >= 0) lim[l.joint] = l;
        side = Vector3.ProjectOnPlane(side, Vector3.up).normalized;
        for (int k = 0; k < 6000; k++)
        {
            var q = new double[Axes];
            for (int i = 1; i < Axes; i++) q[i] = i == 5 ? (rnd.NextDouble() * 2 - 1) * Math.PI : lim[i].lo + (lim[i].hi - lim[i].lo) * (0.08 + 0.84 * rnd.NextDouble());
            double yaw = rnd.NextDouble() * 2 * Math.PI;
            Vector3 tp = default; Quaternion tr = default; float off = 9;
            for (int it = 0; it < 25; it++)      // turn the wrist (and the base) until the gripper points right
            {
                Forward(chain, Vector3.zero, Quaternion.AngleAxis((float)(yaw * Mathf.Rad2Deg), Vector3.up), q, 0, out tp, out tr, pa, ax);
                Vector3 e = RotVec(tr, rot); off = e.magnitude;
                if (off < 1e-4f) break;
                // yaw, wrist pitch, wrist roll; the elbow and the forearm's roll help where those don't do (pointing straight down)
                var A = new double[6, 5]; var cols = new[] { Vector3.up, ax[4], ax[5], ax[2], ax[3] };
                for (int c = 0; c < 5; c++) for (int d = 0; d < 3; d++) A[3 + d, c] = cols[c][d];
                var x = Solve(A, new double[] { 0, 0, 0, e.x, e.y, e.z }, new double[] { 1, 1, 1, 0.1, 0.1 }, 1e-5);
                for (int c = 0; c < 5; c++) x[c] = Math.Max(-0.6, Math.Min(0.6, x[c]));
                yaw += x[0]; q[4] += x[1]; q[5] += x[2]; q[2] += x[3]; q[3] += x[4];
            }
            if (off > 1e-3f) continue;
            if (Vector3.Cross(ax[3], ax[5]).magnitude < 0.4f) continue;       // forearm and wrist roll in line: the wrist can't turn sideways
            q[5] = Math.IEEERemainder(q[5], 2 * Math.PI);
            double cost = 0; bool ok = true;
            for (int i = 1; i < 5; i++)
            {
                double u = (q[i] - lim[i].lo) / (lim[i].hi - lim[i].lo) * 2 - 1;
                if (Math.Abs(u) > 0.88) { ok = false; break; }
                cost += 0.5 * u * u * u * u;
            }
            if (!ok) continue;
            Vector3 bp = at - tp;                                   // the base, relative poses shifted so the pads are at `at`
            float high = bp.y - ground;
            if (high < 0.05f) continue;
            cost += 4 * Math.Pow(high - 0.45f, 2);
            float back = Vector3.Dot(bp - at, side), across = (Vector3.ProjectOnPlane(bp - at, Vector3.up) - back * side).magnitude;
            if (back < 0.35f) continue;
            cost += across * across * 3;
            foreach (int i in new[] { 1, 2, 4, 5 })
            {
                Vector3 p = pa[i] + bp;
                if (p.y < ground + 0.09f) { ok = false; break; }
                if (Vector3.Dot(p - at, side) < (i < 4 ? 0.12f : -0.02f)) { ok = false; break; }
            }
            if (!ok) continue;
            // how well it moves every way: the least it moves for a unit of joint motion, roughly (from the damped inverse)
            var J = Jacobian(tp, Vector3.zero, pa, ax, false); double worst = 0;
            for (int i = 0; i < 6; i++) { var e = new double[6]; e[i] = 1; var x = Solve(J, e, new double[] { 1, 1, 1, 1, 1, 1 }, 1e-6); double m = 0; foreach (var v in x) m += v * v; worst = Math.Max(worst, Math.Sqrt(m)); }
            cost += 0.002 * worst * worst;
            if (cost >= best) continue;
            best = cost; bestQ = q; basePos = bp; baseRot = Quaternion.AngleAxis((float)(yaw * Mathf.Rad2Deg), Vector3.up);
            how = $"posture {string.Join(" ", q.Select(v => (v * Mathf.Rad2Deg).ToString("0")))} deg, base {high:0.00} m over the ground, {back:0.00} m back (cost {cost:0.00}, worst direction {worst:0.0} rad/m)";
        }
        if (bestQ == null) { how = "NO POSTURE for this grip"; Debug.LogError("[ArmRig] " + how); return new double[Axes]; }
        return bestQ;
    }

    public override void Destroy() { if (root != null) { root.SetActive(false); Object.Destroy(root); } }

    // ---- moving ------------------------------------------------------------------------------------------------------------------
    protected override void Moving(bool f) => far = f;

    protected override void Aim(Vector3 p, Quaternion r)
    {
        if (far)
        {
            // the carriage goes along, and turns with the grip about the vertical, so the arm keeps its posture
            var d = r * Quaternion.Inverse(aimR);
            double yaw = 2 * Math.Atan2(d.y, d.w); yaw = Math.IEEERemainder(yaw, 2 * Math.PI);
            Vector3 b = home + new Vector3((float)s[0], (float)s[1], (float)s[2]);
            Vector3 n = p + Quaternion.AngleAxis((float)(yaw * Mathf.Rad2Deg), Vector3.up) * (b - aimP) - home;
            s[0] = n.x; s[1] = n.y; s[2] = n.z; s[3] += yaw;
        }
        aimP = p; aimR = r;
    }

    void Command()
    {
        float dt = Time.fixedDeltaTime;
        Vector3 wantP = aimP + biasP; Quaternion wantR = Quaternion.AngleAxis(biasR.magnitude * Mathf.Rad2Deg, biasR) * aimR;
        var pa = new Vector3[Axes]; var ax = new Vector3[Axes];
        for (int pass = 0; pass < 3; pass++)
        {
            Vector3 b = home + new Vector3((float)s[0], (float)s[1], (float)s[2]);
            Forward(chain, b, Quaternion.AngleAxis((float)(s[3] * Mathf.Rad2Deg), Vector3.up) * homeRot, s, 4, out var tp, out var tr, pa, ax);
            Vector3 ep = wantP - tp, er = RotVec(tr, wantR) * Len;
            var e = new double[] { ep.x, ep.y, ep.z, er.x, er.y, er.z };
            var J = Jacobian(tp, b, pa, ax, true);
            // the arm does it; the carriage only helps where the arm is slow, or a joint is at its stop
            var w = new double[N]; for (int i = 0; i < N; i++) w[i] = i < 3 ? 0.01 : i == 3 ? 0.02 : 1;
            for (int again = 0; again < 4; again++)
            {
                var x = Solve(J, e, w, 1e-6); bool stopped = false;
                foreach (var l in chain)
                {
                    if (l.joint < 0 || l.joint == 5) continue;
                    int k = 4 + l.joint; double m = 0.07;
                    if (w[k] > 0 && ((s[k] + x[k] > l.hi - m && x[k] > 0) || (s[k] + x[k] < l.lo + m && x[k] < 0))) { w[k] = 0; stopped = true; }
                }
                if (stopped) continue;
                for (int k = 0; k < N; k++) s[k] += Math.Max(-0.01, Math.Min(0.01, x[k]));
                break;
            }
        }
        {
            Vector3 b = home + new Vector3((float)s[0], (float)s[1], (float)s[2]);
            Forward(chain, b, Quaternion.AngleAxis((float)(s[3] * Mathf.Rad2Deg), Vector3.up) * homeRot, s, 4, out var tp, out var tr, pa, ax);
            PlanOff = Mathf.Max(PlanOff, (wantP - tp).magnitude); PlanTurn = Mathf.Max(PlanTurn, RotVec(tr, wantR).magnitude);
        }
        for (int i = 0; i < 4; i++)
        {
            var d = lift[i].xDrive; double v = (s[i] - last[i]) / dt;
            d.target = (float)(i < 3 ? s[i] : s[i] * Mathf.Rad2Deg); d.targetVelocity = (float)(i < 3 ? v : v * Mathf.Rad2Deg);
            lift[i].xDrive = d; last[i] = s[i];
        }
        // velocity commands to the motors: the planned speed, and what their step counts are behind
        var cmd = Enumerable.Repeat(double.NaN, 7).ToArray();
        for (int i = 0; i < Axes; i++)
        {
            var d = arm.Drive(i); if (d == null) return;
            double sign = d.outputs[0].sign, want = s[4 + i] * sign;
            cmd[i] = ((s[4 + i] - last[4 + i]) * sign / dt + 20 * (want - d.field)) * Mathf.Rad2Deg;
            last[4 + i] = s[4 + i];
        }
        arm.ArmCommandCallback(new rover_msgs.msg.ArmCommand { cmd_type = (byte)'V', velocities = cmd });
    }

    /// <summary>The load on the pads: what the joints' torques leave over after the arm's weight.</summary>
    void Feel()
    {
        var (f, m) = Wrench(arm, beyond, PalmPos);
        const float blend = 0.1f;        // ~50 ms
        force += (f - tareF - force) * blend;
        torque += (m - tareT - torque) * blend;
    }

    internal static (Vector3 force, Vector3 torque) Wrench(ArmController arm, ArticulationBody[][] beyond, Vector3 tp)
    {
        Vector3 g = Physics.gravity; var pa = new Vector3[Axes]; var ax = new Vector3[Axes]; var t = new double[Axes];
        for (int i = 0; i < Axes; i++)
        {
            var b = arm.Joint(i);
            pa[i] = b.transform.TransformPoint(b.anchorPosition); ax[i] = b.transform.rotation * b.anchorRotation * Vector3.right;
            Vector3 m = Vector3.zero;
            foreach (var o in beyond[i]) m += Vector3.Cross(o.worldCenterOfMass - pa[i], g * o.mass);
            t[i] = -(arm.Drive(i).outputs[0].force + Vector3.Dot(m, ax[i]));
        }
        // t = J^T wrench: the rows and columns swapped, solved the same way
        var J = Jacobian(tp, Vector3.zero, pa, ax, false); var T = new double[6, 6];
        for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) T[i, j] = J[j, i];
        var x = Solve(T, t, new double[] { 1, 1, 1, 1, 1, 1 }, 1e-3);
        return (new Vector3((float)x[0], (float)x[1], (float)x[2]), new Vector3((float)x[3], (float)x[4], (float)x[5]) * Len);
    }
    /// <summary>Per axis, everything it carries.</summary>
    internal static ArticulationBody[][] Beyond(ArmController arm) => Enumerable.Range(0, Axes).Select(i => arm.Joint(i).GetComponentsInChildren<ArticulationBody>()).ToArray();
    ArticulationBody[][] beyond;
    bool settling;

    /// <summary>After it appears: let it hang, look where the pads are, and take what is felt as zero.</summary>
    public IEnumerator Begin()
    {
        settling = true;
        yield return Wait(1.5f);
        for (int i = 0; i < 600 && Off > 0.0003f; i++) yield return Step();
        settling = false;
        Raw = force; Tare();
        yield return Wait(0.2f);
        PlanOff = PlanTurn = 0;
    }
    /// <summary>What was felt with nothing in the pads, before the tare.</summary>
    public Vector3 Raw { get; private set; }

    protected override IEnumerator Step()
    {
        if (arm.Drive(0) != null) Command();
        yield return new WaitForFixedUpdate();
        if (arm.Drive(0) == null) yield break;
        beyond ??= Beyond(arm);
        Feel();
        var f = arm.Drive(ArmController.EE).outputs;
        Squeeze = (Mathf.Abs(f[0].force) + Mathf.Abs(f[1].force)) / 2;
        PeakForce = Mathf.Max(PeakForce, force.magnitude); PeakTorque = Mathf.Max(PeakTorque, torque.magnitude);
        // the operator sees the pads are off and nudges: only while the arm isn't leaning on anything new
        if (settling || (force - calmForce).magnitude < 4f)
        {
            const float nudge = 3f;
            biasP += Vector3.ClampMagnitude(aimP - PalmPos, 0.01f) * nudge * Time.fixedDeltaTime;
            biasR += Vector3.ClampMagnitude(RotVec(PalmRot, aimR), 0.05f) * nudge * Time.fixedDeltaTime;
        }
        OnStep?.Invoke();
    }

    /// <summary>Does the model in here agree with the physics? The pads by forward kinematics of the joints' and carriage's true positions, against where they are.</summary>
    public string Selfcheck()
    {
        var q = new double[Axes]; for (int i = 0; i < Axes; i++) q[i] = arm.Joint(i).jointPosition[0];
        var b = lift[3].transform; var pa = new Vector3[Axes]; var ax = new Vector3[Axes];
        Forward(chain, b.position, b.rotation, q, 0, out var tp, out var tr, pa, ax);
        return $"home {home.ToString("F3")}, root {root.transform.position.ToString("F3")} {root.transform.eulerAngles.ToString("F1")} (want {homeRot.eulerAngles.ToString("F1")}), carriage {string.Join(" ", lift.Select(l => l.transform.position.ToString("F3")))}, link_0 {arm.GetComponentsInChildren<Transform>().First(t => t.name == "link_0").position.ToString("F3")}, aim {aimP.ToString("F3")} palm {PalmPos.ToString("F3")}; kinematics against physics: {(tp - PalmPos).magnitude * 1000:0.00} mm, {RotVec(PalmRot, tr).magnitude * Mathf.Rad2Deg:0.00} deg; joints {string.Join(" ", q.Select(v => (v * Mathf.Rad2Deg).ToString("0.0")))}, planned {string.Join(" ", s.Skip(4).Select(v => (v * Mathf.Rad2Deg).ToString("0.0")))}; carriage {string.Join(" ", lift.Select(l => l.jointPosition[0].ToString("0.000")))}, planned {string.Join(" ", s.Take(4).Select(v => v.ToString("0.000")))}; " +
               string.Join(" ", Enumerable.Range(0, Axes).Select(i => $"{(pa[i] - arm.Joint(i).transform.TransformPoint(arm.Joint(i).anchorPosition)).magnitude * 1000:0}mm/{Vector3.Angle(ax[i], arm.Joint(i).transform.rotation * arm.Joint(i).anchorRotation * Vector3.right):0}deg"));
    }

    /// <summary>Which parts of the arm touched what since the last ResetPeaks, and how hard (N): the job, and what got in its way.</summary>
    public string Touched => string.Join(", ", touches.OrderByDescending(t => t.Value).Take(5).Select(t => $"{t.Key} {t.Value:0} N"));
    readonly Dictionary<string, float> touches = new Dictionary<string, float>();
    public override void ResetPeaks() { base.ResetPeaks(); touches.Clear(); PlanOff = PlanTurn = 0; }
    sealed class Bump : MonoBehaviour
    {
        public ArmRig rig; string me;
        void Awake() => me = ArmBreakage.NiceName(name).ToLowerInvariant();
        void OnCollisionStay(Collision c)
        {
            float f = c.impulse.magnitude / Time.fixedDeltaTime;
            if (f < 0.5f || ArmInSoil.Drops(c)) return;
            string k = $"{me} on {(c.collider.transform.parent != null && c.collider.attachedRigidbody == null ? c.collider.transform.parent.name + "/" : "")}{(c.collider.attachedRigidbody != null ? c.collider.attachedRigidbody.name + "/" : "")}{c.collider.name}";
            rig.touches.TryGetValue(k, out float was); if (f > was) rig.touches[k] = f;
        }
    }

    /// <summary>Debug: the plan and what it is off by.</summary>
    public string State => $"joints {string.Join(" ", s.Skip(4).Select(v => (v * Mathf.Rad2Deg).ToString("0")))}, carriage {string.Join(" ", s.Take(4).Select(v => v.ToString("0.000")))}, plan off {PlanOff * 1000:0.0} mm {PlanTurn * Mathf.Rad2Deg:0.0} deg, nudge {(biasP * 1000).ToString("F1")} {biasR.magnitude * Mathf.Rad2Deg:0.0} deg, feels {force.ToString("F0")} {torque.ToString("F1")}, soil {(arm.TryGetComponent(out ArmInSoil s0) ? s0.SoilForce : Vector3.zero).ToString("F0")}; {Touched}";

    /// <summary>Debug: where the pads and a held body touch, in the grip frame (mm), and how hard.</summary>
    public string Touching(Rigidbody b)
    {
        if (rec == null || rec.gameObject != b.gameObject) { rec = b.gameObject.AddComponent<Recorder>(); return ""; }
        var t = string.Join(" ", rec.now.Where(x => x.n > 0.05f).Select(x => $"{x.who}{((InPalm(x.at)) * 1000).ToString("F1")} {x.sep * 1000:0.00}mm {x.n:0.0}N"));
        return t;
    }
    Recorder rec;
    sealed class Recorder : MonoBehaviour
    {
        public readonly List<(string who, Vector3 at, float n, float sep)> now = new List<(string, Vector3, float, float)>();
        void FixedUpdate() => now.Clear();
        void OnCollisionStay(Collision c)
        {
            for (int i = 0; i < c.contactCount; i++) { var p = c.GetContact(i); now.Add(((c.articulationBody != null ? c.articulationBody.name : c.gameObject.name).Replace("finger_", "").Substring(0, 1), p.point, p.impulse.magnitude / Time.fixedDeltaTime, p.separation)); }
        }
    }

    /// <summary>How far the pads are from where they were sent.</summary>
    public float Off => (aimP - PalmPos).magnitude;

    protected override IEnumerator Settle()
    {
        yield return Wait(0.1f);
        for (int i = 0; i < 400 && (Off > 0.0004f || RotVec(PalmRot, aimR).magnitude > 0.003f) && (force - calmForce).magnitude < 4f; i++) yield return Step();
    }

    void Gripper(double degPerS)
    {
        var v = Enumerable.Repeat(double.NaN, 7).ToArray(); v[ArmController.EE] = degPerS;
        arm.ArmCommandCallback(new rover_msgs.msg.ArmCommand { cmd_type = (byte)'V', velocities = v });
    }

    public override IEnumerator Close()
    {
        var d = arm.Drive(ArmController.EE); long lost = d.lostSteps;
        Gripper(90);
        for (int i = 0; i < 1000 && d.lostSteps == lost && Gap > -0.01f; i++) yield return Step();
        Gripper(0);
        yield return Wait(0.3f);
        calmForce = force;
        ResetPeaks();
    }

    public override IEnumerator OpenBy(float eachSide)
    {
        float to = Gap + 2 * eachSide;
        Gripper(-90);
        for (int i = 0; i < 1000 && Gap < to; i++) yield return Step();
        Gripper(0);
        yield return Wait(0.3f);
        calmForce = force;
    }

    /// <summary>What it holds now is what it will carry: corrections go on from here.</summary>
    public void Calm() => calmForce = force;

    /// <summary>With nothing in the pads: what is felt now is the drives' friction and damping, not a load.</summary>
    public void Tare() { tareF += force; tareT += torque; force = torque = calmForce = Vector3.zero; ResetPeaks(); }
}
