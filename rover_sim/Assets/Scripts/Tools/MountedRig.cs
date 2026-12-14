using System;
using System.Collections;
using System.Linq;
using UnityEngine;

/// <summary>
/// The arm where it is, on the rover, doing jobs in tests: like <see cref="ArmRig"/> (same commands to the motors, same kinematics), but
/// without the carriage, with its own motors' strength, its breakage, and the rover's suspension giving way under it. So it can only
/// reach what the rover is parked at: ask <see cref="Plan"/> first. Needs <see cref="ArmRig.Measure"/> once before.
/// </summary>
public sealed class MountedRig : PadRig
{
    const int Axes = 6;
    readonly ArmController arm; readonly ArmRig.Link[] chain; readonly Transform root, hand; readonly ArticulationBody[][] beyond;
    readonly double[] s = new double[Axes], last = new double[Axes];        // planned joints, rad
    Vector3 aimP, force, torque, tareF, tareT; Quaternion aimR; bool free = true;

    public ArmController Arm => arm;
    public override Vector3 Force => force;
    public override Vector3 TargetPos => aimP;
    public override Quaternion TargetRot => aimR;
    public override Vector3 PalmPos => ArmRig.Palm(hand).p;
    public override Quaternion PalmRot => ArmRig.Palm(hand).r;
    public override float Gap => ArmRig.GapOf(arm);
    public float Off => (aimP - PalmPos).magnitude;

    public MountedRig(ArmController a)
    {
        arm = a; chain = ArmRig.Chain(a); beyond = ArmRig.Beyond(a);
        var bodies = a.GetComponentsInChildren<ArticulationBody>();
        root = bodies.First(b => b.name == "link_0").transform; hand = bodies.First(b => b.name == "ee_base_link").transform;
        for (int i = 0; i < Axes; i++) s[i] = last[i] = a.Joint(i).jointPosition[0];
        aimP = PalmPos; aimR = PalmRot;
    }

    /// <summary>Joint angles that hold the pads there from where the rover stands now, or null. Comfortable ones: off their stops, elbow and
    /// wrist up off the ground (<paramref name="ground"/>, m), not near a singularity. <paramref name="stay"/>: the posture closest to the one it is in.</summary>
    public double[] Plan(Vector3 at, Quaternion rot, float ground, out string how, bool stay = false)
    {
        var rnd = new System.Random(1); double best = double.MaxValue; double[] bestQ = null; how = "can't reach it";
        var pa = new Vector3[Axes]; var ax = new Vector3[Axes]; var lim = new ArmRig.Link[Axes];
        foreach (var l in chain) if (l.joint >= 0) lim[l.joint] = l;
        var one = new double[] { 1, 1, 1, 1, 1, 1 };
        for (int k = 0; k < 400; k++)
        {
            var q = new double[Axes];
            for (int i = 0; i < Axes; i++) q[i] = i == 5 || i == 0 ? (rnd.NextDouble() * 2 - 1) * Math.PI * 0.9 : lim[i].lo + (lim[i].hi - lim[i].lo) * (0.1 + 0.8 * rnd.NextDouble());
            bool ok = false; Vector3 tp = default;
            for (int it = 0; it < 60 && !ok; it++)
            {
                ArmRig.Forward(chain, root.position, root.rotation, q, 0, out tp, out var tr, pa, ax);
                Vector3 ep = at - tp, er = ArmRig.RotVec(tr, rot) * ArmRig.Len;
                if (ep.magnitude < 2e-4f && er.magnitude < 5e-4f) { ok = true; break; }
                ep = Vector3.ClampMagnitude(ep, 0.15f); er = Vector3.ClampMagnitude(er, 0.15f);
                var x = ArmRig.Solve(ArmRig.Jacobian(tp, Vector3.zero, pa, ax, false), new double[] { ep.x, ep.y, ep.z, er.x, er.y, er.z }, one, 1e-4);
                for (int i = 0; i < Axes; i++) q[i] += Math.Max(-0.4, Math.Min(0.4, x[i]));
            }
            if (!ok) continue;
            q[5] = Math.IEEERemainder(q[5], 2 * Math.PI); q[0] = Math.IEEERemainder(q[0], 2 * Math.PI);
            double cost = 0.05 * q[0] * q[0];
            for (int i = 0; i < 5; i++)
            {
                double u = (q[i] - lim[i].lo) / (lim[i].hi - lim[i].lo) * 2 - 1;
                if (Math.Abs(u) > 0.93) { ok = false; break; }
                cost += 0.5 * u * u * u * u;
            }
            foreach (int i in new[] { 2, 3, 4 }) if (pa[i].y < ground + 0.12f) ok = false;
            if (!ok) continue;
            var J = ArmRig.Jacobian(tp, Vector3.zero, pa, ax, false); double worst = 0;
            for (int i = 0; i < 6; i++) { var e = new double[6]; e[i] = 1; worst = Math.Max(worst, Math.Sqrt(ArmRig.Solve(J, e, one, 1e-6).Sum(v => v * v))); }
            cost += 0.002 * worst * worst - pa[2].y;        // the elbow high: clear of the deck and the wheels
            if (stay) for (int i = 0; i < Axes; i++) { double d = q[i] - arm.Joint(i).jointPosition[0]; cost += 5 * d * d; }
            if (cost >= best) continue;
            best = cost; bestQ = q;
            how = $"joints {string.Join(" ", q.Select(v => (v * Mathf.Rad2Deg).ToString("0")))} deg, worst direction {worst:0.0} rad/m";
        }
        return bestQ;
    }

    /// <summary>Joint by joint to a plan, the base last, so the arm goes over the deck folded up.</summary>
    public IEnumerator Go(double[] q, float degPerS = 25)
    {
        free = false;
        foreach (var axes in new[] { new[] { 1, 2, 3, 4, 5 }, new[] { 0 } })
        {
            var from = (double[])s.Clone(); double far = axes.Max(i => Math.Abs(q[i] - from[i]));
            int n = Mathf.CeilToInt((float)(far * Mathf.Rad2Deg / degPerS * 1.5f) / Time.fixedDeltaTime) + 1;
            for (int k = 1; k <= n; k++) { float u = Mathf.SmoothStep(0, 1, (float)k / n); foreach (int i in axes) s[i] = from[i] + (q[i] - from[i]) * u; yield return Step(); }
        }
        yield return Wait(0.5f);
        ArmRig.Forward(chain, root.position, root.rotation, s, 0, out aimP, out aimR, new Vector3[Axes], new Vector3[Axes]);
        free = true;
        yield return Wait(0.5f);
    }

    protected override void Aim(Vector3 p, Quaternion r) { aimP = p; aimR = r; }

    protected override IEnumerator Step()
    {
        float dt = Time.fixedDeltaTime;
        if (free)
        {
            // from where the rover holds its base now
            var pa = new Vector3[Axes]; var ax = new Vector3[Axes];
            for (int pass = 0; pass < 3; pass++)
            {
                ArmRig.Forward(chain, root.position, root.rotation, s, 0, out var tp, out var tr, pa, ax);
                Vector3 ep = aimP - tp, er = ArmRig.RotVec(tr, aimR) * ArmRig.Len;
                var x = ArmRig.Solve(ArmRig.Jacobian(tp, Vector3.zero, pa, ax, false), new double[] { ep.x, ep.y, ep.z, er.x, er.y, er.z }, new double[] { 1, 1, 1, 1, 1, 1 }, 1e-5);
                for (int i = 0; i < Axes; i++) s[i] += Math.Max(-0.01, Math.Min(0.01, x[i]));
                // out of reach: stay at the stops (planned past them, it wouldn't find its way back)
                foreach (var l in chain) if (l.joint >= 0 && l.joint < 5) s[l.joint] = Math.Max(l.lo, Math.Min(l.hi, s[l.joint]));
            }
        }
        var cmd = Enumerable.Repeat(double.NaN, 7).ToArray();
        for (int i = 0; i < Axes; i++)
        {
            var d = arm.Drive(i); double sign = d.outputs[0].sign;
            cmd[i] = ((s[i] - last[i]) * sign / dt + 20 * (s[i] * sign - d.field)) * Mathf.Rad2Deg; last[i] = s[i];
        }
        arm.ArmCommandCallback(new rover_msgs.msg.ArmCommand { cmd_type = (byte)'V', velocities = cmd });
        yield return new WaitForFixedUpdate();
        var (f, m) = ArmRig.Wrench(arm, beyond, PalmPos);
        force += (f - tareF - force) * 0.1f; torque += (m - tareT - torque) * 0.1f;
        var g = arm.Drive(ArmController.EE)?.outputs; Squeeze = g != null && g.Count == 2 ? (Mathf.Abs(g[0].force) + Mathf.Abs(g[1].force)) / 2 : 0;       // (a finger can be broken off)
        PeakForce = Mathf.Max(PeakForce, force.magnitude); PeakTorque = Mathf.Max(PeakTorque, torque.magnitude);
        OnStep?.Invoke();
    }

    /// <summary>What is felt now (the rest of the arm's own friction and weight) counts as nothing.</summary>
    public void Tare() { tareF += force; tareT += torque; force = torque = Vector3.zero; ResetPeaks(); }

    void Gripper(double degPerS)
    {
        var v = Enumerable.Repeat(double.NaN, 7).ToArray(); v[ArmController.EE] = degPerS;
        arm.ArmCommandCallback(new rover_msgs.msg.ArmCommand { cmd_type = (byte)'V', velocities = v });
    }

    public override IEnumerator Close()
    {
        var d = arm.Drive(ArmController.EE); long lost = d.lostSteps;
        Gripper(90);
        for (int i = 0; i < 1000 && d.lostSteps == lost; i++) yield return Step();
        Gripper(0);
        yield return Wait(0.3f);
    }

    public override IEnumerator OpenBy(float eachSide)
    {
        float to = Gap + 2 * eachSide;
        Gripper(-90);
        for (int i = 0; i < 1000 && Gap < to; i++) yield return Step();
        Gripper(0);
        yield return Wait(0.3f);
    }

    public override void Destroy() { Gripper(0); }
}
