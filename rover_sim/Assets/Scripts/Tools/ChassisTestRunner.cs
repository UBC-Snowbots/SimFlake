using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;

/// <summary>
/// Test of the breakable chassis (<see cref="ChassisBreakage"/>), headless:
///   rover_sim.x86_64 -batchmode -nographics --chassis-test [--world ChassisPlayground --rover chassis2026]
/// On the scene's rover: drives 1 m/s (nothing may come off), shoots a wheel off (pellet hits on its parts, as the shotgun
/// does), checks it lies on the ground and the rover still drives on five, shoots off the mast (camera offline) and a
/// bogie / rocker, repairs (everything back where it was, drives straight again), then turns the wheel dial down until a
/// wheel comes off by load alone. Log lines <c>[ChassisTest]</c>, PASS/FAIL list, exit 1 on a fail.
/// </summary>
public class ChassisTestRunner : MonoBehaviour
{
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Create()
    {
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "--chassis-test") < 0) return;
        TitleScreen.DeferIfTitle(() => new GameObject("Chassis test").AddComponent<ChassisTestRunner>());
    }

    readonly List<string> results = new List<string>();
    bool failed;
    MotorController mc;
    ChassisBreakage cb;
    Transform body;

    void Check(bool ok, string what)
    {
        results.Add((ok ? "PASS  " : "FAIL  ") + what);
        Debug.Log($"[ChassisTest] {(ok ? "PASS" : "FAIL")} {what}");
        if (!ok) failed = true;
    }

    float Heading() => Mathf.Atan2(body.forward.x, body.forward.z) * Mathf.Rad2Deg;

    // Drives with a constant command for 'seconds' (the bypass path, as the keyboard and benches do). Returns speed made good (m/s) and heading change (deg).
    IEnumerator Drive(float v, float w, float seconds, Action<float, float> done)
    {
        var msg = new geometry_msgs.msg.Twist();
        msg.linear.x = v; msg.angular.z = w;
        Vector3 p0 = body.position; float h0 = Heading(), t0 = Time.time;
        while (Time.time - t0 < seconds) { mc.CmdVelCallback(msg); yield return new WaitForFixedUpdate(); }
        float dist = Vector3.ProjectOnPlane(body.position - p0, Vector3.up).magnitude;
        done?.Invoke(dist / seconds, Mathf.DeltaAngle(h0, Heading()));
        msg.linear.x = 0; msg.angular.z = 0; mc.CmdVelCallback(msg);
    }

    // Pellets (25 hp each) on every part of that object until 'until' or 40 shots.
    static int Shoot(ChassisBreakage.Joint j, Func<bool> until)
    {
        int n = 0;
        var parts = j.body.GetComponents<Damageable>();
        Vector3 p = j.body.worldCenterOfMass;
        while (!until() && n < 40)
        {
            foreach (var d in parts) d.Hit(25f, p, Vector3.down, Vector3.up, d.transform, showEffects: n == 0);
            n++;
        }
        return n;
    }

    static float GroundBelow(Vector3 p, Transform ignore)
    {
        var hits = Physics.RaycastAll(p + Vector3.up * 3f, Vector3.down, 10f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
        float best = float.NegativeInfinity;
        foreach (var h in hits)
        {
            if (h.collider.attachedArticulationBody != null || (ignore != null && h.collider.transform.IsChildOf(ignore))) continue;
            if (h.point.y > best && h.point.y < p.y + 0.5f) best = h.point.y;
        }
        return best;
    }

    IEnumerator Start()
    {
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;
        yield return null;
        mc = FindObjectsOfType<MotorController>().FirstOrDefault(m => m.isActiveAndEnabled);
        cb = mc != null ? mc.GetComponent<ChassisBreakage>() : null;
        if (cb == null) { Debug.LogError("[ChassisTest] no rover with ChassisBreakage"); Application.Quit(1); yield break; }
        body = mc.GetComponentsInChildren<ArticulationBody>().First(b => b.isRoot).transform;
        yield return new WaitForSeconds(2.5f);   // settle + arming delay
        string Solver() { var r = body.GetComponent<ArticulationBody>(); return $"{r.solverIterations}/{r.solverVelocityIterations}"; }
        string solver0 = Solver();
        Debug.Log($"[ChassisTest] rover {mc.name}: solver iterations {solver0}, {cb.Weight:0} N, wheel r {cb.WheelRadius:0.000} m, parts: " +
                  string.Join(", ", cb.joints.Select(j => $"{j.label} ({j.part}, {j.ForceLimit:0} N / {j.MomentLimit:0.0} N·m)")));
        // the mini rover tops out at 0.65 m/s
        var dw0 = mc.GetComponentInChildren<DriveWheel>();
        float top = dw0 != null && dw0.motor != null ? dw0.motor.NoLoadWheelSpeed * dw0.Radius : 3f;
        float slow = Mathf.Min(0.6f, 0.75f * top);
        var home = cb.joints.ToDictionary(j => j, j => (j.body.transform.parent, body.InverseTransformPoint(j.body.transform.position)));

        // 1. regular driving, as hard as the keyboard (Shift: 1 m/s, 1.6 rad/s) and a ROS command at 2 m/s: nothing comes off
        float speed = 0, turn = 0;
        yield return Drive(1f, 0, 3f, (s, h) => { speed = s; turn = h; });
        float straight = speed;
        yield return Drive(1f, 1.6f, 3f, null);
        yield return Drive(0, -1.6f, 3f, null);
        yield return Drive(2f, 0, 3f, null);
        yield return Drive(0, 0, 1.5f, null);       // full stop from 2 m/s
        yield return Drive(-1f, 0, 2f, null);
        yield return Drive(1.5f, -1.6f, 3f, null);
        yield return Drive(0, 0, 1.5f, null);
        Debug.Log($"[ChassisTest] regular driving peaks: {cb.PeakReport()}");
        var worstPart = cb.joints.OrderByDescending(j => j.peak).First();
        Check(!cb.AnyBroken && straight > slow, $"regular driving (1 m/s, arcs and point turns at 1.6 rad/s, 2 m/s + full stop, reverse): nothing came off " +
              $"(straight {straight:0.00} m/s; highest load {worstPart.peak * 100:0} % on {worstPart.label})");

        // 2. shoot a wheel off
        RobotDamage.EnsureAll();
        var wheel = cb.joints.First(j => j.part == ChassisBreakage.Part.Wheel);
        int shots = Shoot(wheel, () => wheel.broken);
        Check(wheel.broken && !wheel.body.transform.IsChildOf(mc.transform), $"{wheel.label} shot off after {shots} pellets");
        var dw = wheel.body.GetComponent<DriveWheel>();
        Check(dw != null && dw.Detached && !dw.enabled && wheel.body.isRoot, "the wheel is loose debris (own articulation, no drive)");
        yield return new WaitForSeconds(2.5f);
        float g = GroundBelow(wheel.body.worldCenterOfMass, mc.transform);
        float above = wheel.body.worldCenterOfMass.y - g;
        Check(!float.IsInfinity(g) && above > -0.03f && above < cb.WheelRadius * 1.6f, $"the wheel lies on the ground (centre {above * 100:0.0} cm above it, radius {cb.WheelRadius * 100:0.0} cm)");
        yield return Drive(0.8f, 0, 3f, (s, h) => { speed = s; turn = h; });
        Check(speed > 0.25f, $"drives on five wheels: {speed:0.00} m/s, heading change {turn:0} deg");

        // 3. the mast (camera offline) and a rocker or bogie
        var mast = cb.joints.FirstOrDefault(j => j.part == ChassisBreakage.Part.Mast);
        if (mast != null)
        {
            shots = Shoot(mast, () => mast.broken);
            var cams = mast.body.GetComponentsInChildren<RGBCameraCapture>(true).ToList();
            Check(mast.broken && cams.Count > 0 && cams.All(c => !c.enabled), $"mast shot off after {shots} pellets, its camera came with it and is offline ({cams.Count} cameras)");
        }
        var pivot = cb.joints.FirstOrDefault(j => j.part == ChassisBreakage.Part.Rocker) ?? cb.joints.FirstOrDefault(j => j.part == ChassisBreakage.Part.Bogie);
        if (pivot != null)
        {
            shots = Shoot(pivot, () => pivot.broken);
            Check(pivot.broken, $"{pivot.label} shot off after {shots} pellets ({cb.joints.Count(j => j.carried)} parts came off with it)");
            yield return new WaitForSeconds(1.5f);
            // what came off with it can still be shot off the debris: one wheel, then the bogie (if any), then the rest
            var onIt = cb.joints.Where(j => j.carried && !j.broken).ToList();
            var order = onIt.Where(j => j.part == ChassisBreakage.Part.Wheel).Take(1)
                .Concat(onIt.Where(j => j.part != ChassisBreakage.Part.Wheel))
                .Concat(onIt.Where(j => j.part == ChassisBreakage.Part.Wheel).Skip(1)).ToList();
            foreach (var c in order)
            {
                var from = c.body.transform.parent != null ? c.body.transform.parent.name : "-";
                shots = Shoot(c, () => c.broken);
                yield return new WaitForSeconds(0.5f);
                var dwc = c.body.GetComponent<DriveWheel>();
                Check(c.broken && c.body.isRoot && c.body.transform.parent == null && (dwc == null || dwc.Detached),
                      $"{c.label} shot off the debris (was on {from}) after {shots} pellets, now loose on its own");
            }
            Check(onIt.Count > 0, $"{onIt.Count} parts on the {pivot.label} were shootable after it came off");
        }
        yield return new WaitForSeconds(2f);
        System.Func<ChassisBreakage.Part, float> hp = p => ChassisBreakage.Strengths(p).health;
        System.Func<ChassisBreakage.Part, float> fw = p => ChassisBreakage.Strengths(p).force;
        Check(hp(ChassisBreakage.Part.Wheel) < hp(ChassisBreakage.Part.Mast) && hp(ChassisBreakage.Part.Mast) < hp(ChassisBreakage.Part.Bogie) && hp(ChassisBreakage.Part.Bogie) < hp(ChassisBreakage.Part.Rocker)
              && fw(ChassisBreakage.Part.Wheel) < fw(ChassisBreakage.Part.Mast) && fw(ChassisBreakage.Part.Mast) < fw(ChassisBreakage.Part.Bogie) && fw(ChassisBreakage.Part.Bogie) < fw(ChassisBreakage.Part.Rocker),
              "toughness order (shot health and strength): wheel < mast < bogie < rocker");

        // 4. repair: everything back where it was, drives straight
        var rd = mc.GetComponent<RobotDamage>();
        rd.RepairAll();
        yield return new WaitForSeconds(2.5f);
        float worst = 0; string worstName = "";
        foreach (var kv in home)
        {
            float d = Vector3.Distance(body.InverseTransformPoint(kv.Key.body.transform.position), kv.Value.Item2);
            if (d > worst) { worst = d; worstName = kv.Key.label; }
        }
        bool parents = home.All(kv => kv.Key.body.transform.parent == kv.Value.parent && !kv.Key.body.isRoot);
        Check(!cb.AnyBroken && parents && worst < 0.03f, $"repaired: all parts back on the rover (furthest {worst * 100:0.0} cm from where it was: {worstName})");
        Check(Solver() == solver0, $"the rover still has its solver iterations: {solver0} at the start, {Solver()} after parts came off and were put back");
        var wheels = mc.GetComponentsInChildren<DriveWheel>();
        Check(wheels.All(w => w.enabled && !w.Detached && w.GetComponentsInChildren<Collider>().All(c => c.gameObject.layer == DriveWheel.WheelLayer)),
              $"{wheels.Length} wheels driven again (enabled, on the RoverWheel layer)");
        if (mast != null)
        {
            var cams = mc.GetComponentsInChildren<RGBCameraCapture>(true);
            Check(cams.All(c => c.enabled), "the mast camera is back online");
        }
        yield return Drive(1f, 0, 4f, (s, h) => { speed = s; turn = h; });
        Check(speed > slow && Mathf.Abs(turn) < 10f && !cb.AnyBroken, $"after the repair: {speed:0.00} m/s, heading change {turn:0.0} deg, nothing came off");

        // 5. the dial: weak wheels come off by load alone (driving + turning)
        float keep = ChassisBreakage.WheelStrength;
        ChassisBreakage.WheelStrength = 0.05f;
        float tw = Time.time;
        while (!cb.AnyBroken && Time.time - tw < 8f) yield return Drive(1f, Time.time - tw > 3f ? 1.2f : 0f, 0.5f, null);
        var off = cb.joints.FirstOrDefault(j => j.broken);
        Check(off != null && off.part == ChassisBreakage.Part.Wheel, $"wheel strength x0.05: {(off != null ? off.label + " came off by load (" + off.brokeBecause + ")" : "nothing came off")} after {Time.time - tw:0.0} s");
        ChassisBreakage.WheelStrength = keep;
        cb.Repair();
        yield return new WaitForSeconds(1f);

        Debug.Log("[ChassisTest] RESULTS\n" + string.Join("\n", results) + "\n");
        Debug.Log($"[ChassisTest] done: {(failed ? "FAILED" : "all passed")}");
        Application.Quit(failed ? 1 : 0);
    }
}
