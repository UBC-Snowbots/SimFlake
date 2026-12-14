using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using Object = UnityEngine.Object;

/// <summary>
/// Headless arm tests (no ROS): a player run with <c>--arm-test</c> builds its own test area away from the scene and
/// checks the stepper drives, the gripper and breakage, on a fixed base and on chassis_2024, then quits. Results go to
/// the log as <c>[ArmTest]</c> lines. <c>--arm-test-only hold,grip,...</c> picks tests.
///   tools/arm_test.sh     (builds a player with ArmScene and runs this)
/// </summary>
public class ArmTestRunner : MonoBehaviour
{
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Create()
    {
        if (!Environment.GetCommandLineArgs().Contains("--arm-test")) return;
        TitleScreen.DeferIfTitle(() => new GameObject("Arm test").AddComponent<ArmTestRunner>());
    }

    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }

    static readonly Vector3 Origin = new Vector3(100, 0, 100);   // near the scene origin (floats resolve ~8 µm here; at 4000 m it was ~0.5 mm)
    HashSet<string> only;
    GameObject armPrefab, roverPrefab;
    readonly List<string> summary = new List<string>();
    int failures;

    void Log(string s) => Debug.Log("[ArmTest] " + s);
    void Check(bool ok, string what)
    {
        string line = (ok ? "PASS " : "FAIL ") + what;
        summary.Add(line);
        if (!ok) failures++;
        Log(line);
    }
    bool Run(string name) => only == null || only.Contains(name);

    IEnumerator Start()
    {
        ArmBreakage.LogDetails = true;
        noBreak = Environment.GetCommandLineArgs().Contains("--arm-test-nobreak");
        if (float.TryParse(Arg("--arm-break-filter"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var ft)) filterOverride = ft;
        var o = Arg("--arm-test-only");
        if (o != null) only = new HashSet<string>(o.Split(','));
        Application.targetFrameRate = -1;
        QualitySettings.vSyncCount = 0;
        Time.maximumDeltaTime = 1f;
        Time.timeScale = 20f;

        if (Arg("--patch-friction") != null) Physics.improvedPatchFriction = Arg("--patch-friction") == "1";
        Log($"improved patch friction {Physics.improvedPatchFriction}");
        var cat = RoverCatalog.Load();
        foreach (var e in cat.rovers)
            if (e.prefab != null && e.prefab.TryGetComponent(out RoverPayload p)) { roverPrefab = e.prefab; armPrefab = p.armPrefab; }
        if (armPrefab == null) { Log("FAIL no chassis with a RoverPayload/arm prefab in the RoverCatalog"); Application.Quit(1); yield break; }

        // ArmScene's own arm stands at 30 / 20 solver iterations, and PhysX solves what it batches together with the highest count among it:
        // as long as it is there, a rover set to 6 / 1 gets 30 / 20 too. Off for comparing them.
        if (Arg("--arm-test-solver") != null || Environment.GetCommandLineArgs().Contains("--arm-test-alone") || only != null && only.Contains("solvertime"))
            foreach (var other in FindObjectsOfType<ArmController>()) { Log($"switched off the scene's own arm ({other.name})"); other.gameObject.SetActive(false); }

        var ground = GameObject.CreatePrimitive(PrimitiveType.Cube);
        ground.name = "arm test ground";
        ground.transform.position = Origin + new Vector3(0, -0.5f, 0);
        ground.transform.localScale = new Vector3(200, 1, 200);

        if (only != null && only.Contains("scene")) { yield return SceneRover(); only.Remove("scene"); if (only.Count == 0) { Finish(); yield break; } }
        if (Run("hold")) yield return Hold();
        if (Run("move")) yield return Move();
        if (Run("limit")) yield return Limit();
        if (Run("flex")) yield return Flexing();
        if (Run("roll")) yield return WristRoll();
        if (Run("slip")) yield return GripFriction();
        if (only != null && only.Contains("slipcontrol")) yield return GripFrictionControl();
        if (Run("geom")) yield return Geometry();
        if (Run("grip")) yield return Grip();
        if (only != null && only.Contains("gprobe")) yield return GripperProbe();
        if (Run("hammer")) yield return HammerGrasps();
        if (Run("drop")) yield return Drop();
        if (Run("push")) yield return Push();
        if (Run("bent")) yield return Bent();
        if (only != null && only.Contains("solvertime")) yield return SolverTime();
        if (Run("rover")) yield return Rover();
        if (Run("swapdrive")) yield return SwapWhileDriving();
        if (Run("hold")) yield return Hold();

        Finish();
    }

    void Finish()
    {
        Log("SUMMARY");
        foreach (var s in summary) Log("  " + s);
        Log($"done: {summary.Count - failures}/{summary.Count} passed");
        Application.Quit(failures == 0 ? 0 : 1);
    }

    // The scene's own rover (not the test area): attach the arm the way the Esc menu does, a few seconds in.
    IEnumerator SceneRover()
    {
        Log("== scene: attach the arm to the scene's rover");
        var payload = FindObjectOfType<RoverPayload>();
        if (payload == null) { Check(false, "scene: no RoverPayload in this scene"); yield break; }
        var rover = payload.gameObject;
        var body = RoverSwap.Body(rover);
        float oldScale = Time.timeScale; Time.timeScale = 1f;
        for (float t = 0; t < 3f; t += Time.deltaTime) yield return null;   // like a person opening the menu
        Log("before: " + Pose(rover, body) + $" pos {body.position.ToString("F2")}");
        Vector3 p0 = body.position;
        payload.Apply(RoverPayload.Configuration.Arm);
        float maxV = 0, maxW = 0;
        for (int i = 0; i < 400; i++)
        {
            yield return new WaitForFixedUpdate();
            var ab = body.GetComponent<ArticulationBody>();
            maxV = Mathf.Max(maxV, ab.velocity.magnitude); maxW = Mathf.Max(maxW, ab.angularVelocity.magnitude);
            if (i < 5 || i % 50 == 0) Log($"  step {i}: {Pose(rover, body)} v {ab.velocity.magnitude:0.00} w {ab.angularVelocity.magnitude:0.00}");
        }
        var br = payload.Arm;
        Check(br != null && !br.AnyBroken && maxV < 0.5f && Vector3.Distance(p0, body.position) < 0.2f,
              $"scene: arm attaches quietly (max chassis speed {maxV:0.00} m/s, spin {maxW:0.00} rad/s, moved {Vector3.Distance(p0, body.position):0.00} m, broken: {(br == null ? "no arm" : string.Join(",", br.links.Where(l => l.broken).Select(l => l.name)))})");

        // FIX ARM (what the menu button does) must keep it intact too: the fresh arm needs the same overlap exclusions.
        if (br != null) { br.Break(br.links.First(l => l.name == "link_2")); br = br.Repair(); }
        p0 = body.position; maxV = 0;
        for (int i = 0; i < 400; i++)
        {
            yield return new WaitForFixedUpdate();
            maxV = Mathf.Max(maxV, body.GetComponent<ArticulationBody>().velocity.magnitude);
        }
        Time.timeScale = oldScale;
        br = payload.Arm;
        Check(br != null && !br.AnyBroken && maxV < 0.5f && Vector3.Distance(p0, body.position) < 0.2f,
              $"scene: FIX ARM on the scene's rover stays intact (max chassis speed {maxV:0.00} m/s, broken: {(br == null ? "no arm" : string.Join(",", br.links.Where(l => l.broken).Select(l => l.name)))})");
    }

    // ---------------------------------------------------------------- helpers

    static IEnumerator Steps(float seconds)
    {
        int n = Mathf.CeilToInt(seconds / Time.fixedDeltaTime);
        for (int i = 0; i < n; i++) yield return new WaitForFixedUpdate();
    }

    static geometry_msgs.msg.Twist Twist(double x) { var t = new geometry_msgs.msg.Twist(); t.linear.x = x; return t; }

    static double[] Nan7() => Enumerable.Repeat(double.NaN, 7).ToArray();

    static void V(ArmController a, int axis, double degPerSec)
    {
        var v = Nan7(); v[axis] = degPerSec;
        a.ArmCommandCallback(new rover_msgs.msg.ArmCommand { cmd_type = (byte)'V', velocities = v });
    }

    static void P(ArmController a, int axis, double deg)
    {
        var p = Nan7(); p[axis] = deg / 360.0;
        a.ArmCommandCallback(new rover_msgs.msg.ArmCommand { cmd_type = (byte)'P', positions = p, velocities = Nan7() });
    }

    bool noBreak;
    float filterOverride = -1;

    void Configure(ArmBreakage b)
    {
        if (b == null) return;
        if (noBreak) b.breakable = false;
        if (filterOverride > 0) b.filterTime = filterOverride;
    }

    string Peaks(ArmBreakage b) =>
        string.Join(", ", b.links.Where(l => l.body != null).Select(l => $"{ArmBreakage.NiceName(l.name)} {l.peakForce:0}N/{l.peakMoment:0}Nm"));

    ArmController StandaloneArm(Vector3 at)
    {
        // Placed while inactive: an articulation is created where it is on enable, and moving its transform afterwards
        // doesn't move the bodies (until 2026-12-06 every test arm stayed at the scene origin, in ArmScene's own arm).
        var staging = new GameObject("staging"); staging.SetActive(false);
        var arm = Instantiate(armPrefab, staging.transform);
        Configure(arm.GetComponent<ArmBreakage>());
        arm.name = "test arm";
        arm.transform.SetPositionAndRotation(at, Quaternion.identity);
        arm.transform.SetParent(null, true);
        arm.SetActive(true);
        Destroy(staging);
        return arm.GetComponent<ArmController>();
    }

    static void Kill(Component c) { if (c != null) { c.gameObject.SetActive(false); Destroy(c.gameObject); } }

    string Axes(ArmController a)
    {
        var parts = new List<string>();
        for (int i = 0; i < ArmController.NUM_CMD; i++)
        {
            var d = a.Drive(i);
            if (d == null) continue;
            parts.Add($"{ArmController.AxisNames[i]} {a.Reading(i):0.00}° τ {d.torque:0.0}/{d.available:0.0} lost {d.lostSteps}");
        }
        return string.Join(" | ", parts);
    }

    string Loads(ArmBreakage b) =>
        string.Join(", ", b.links.Where(l => l.body != null).Select(l => $"{ArmBreakage.NiceName(l.name)} {l.force:0}N/{l.moment:0.0}Nm ({l.peak * 100:0}%)" + (l.broken ? " BROKEN" : "")));

    static float SubtreeMass(ArticulationBody b) => b.GetComponentsInChildren<ArticulationBody>().Sum(x => x.mass);

    // ---------------------------------------------------------------- tests

    IEnumerator Hold()
    {
        Log("== hold: arm on a fixed base, straight out, gravity on");
        var a = StandaloneArm(Origin + new Vector3(0, 0.6f, 0));
        yield return Steps(3f);
        var br = a.GetComponent<ArmBreakage>();
        Log(Axes(a));
        Log(Loads(br));
        foreach (var l in br.links.Take(3)) Log($"  {l.name}: {br.Describe(l)}");
        float maxDroop = 0; long lost = 0;
        for (int i = 0; i < ArmController.NUM_AXES; i++) { maxDroop = Mathf.Max(maxDroop, Mathf.Abs((float)a.Reading(i))); lost += a.Drive(i).lostSteps; }
        Check(maxDroop < 1.5f && lost == 0, $"hold: max droop {maxDroop:0.00}° (< 1.5), lost steps {lost}");
        // Static loads = weight of what each joint carries (no contacts): checks the Newton-Euler signs.
        foreach (var l in br.links.Where(x => x.body != null && x.body.jointType == ArticulationJointType.RevoluteJoint))
        {
            float w = SubtreeMass(l.body) * 9.81f;
            Log($"  {l.name}: force {l.force:0.0} N, weight carried {w:0.0} N");
            if (l.name == "link_2") Check(Mathf.Abs(l.force - w) < 0.15f * w + 1f, $"hold: shoulder load {l.force:0.0} N = weight beyond it {w:0.0} N");
        }
        Check(!br.AnyBroken, "hold: nothing broke");
        Kill(a);
    }

    IEnumerator Move()
    {
        Log("== move: shoulder 20 deg/s for 1.5 s, stop, then P back to 0");
        var a = StandaloneArm(Origin + new Vector3(3, 0.6f, 0));
        yield return Steps(1f);
        V(a, 1, 20);
        yield return Steps(1.5f);
        V(a, 1, 0);
        yield return Steps(0.5f);
        double moved = a.Reading(1);
        Log($"after V: {Axes(a)}");
        Check(Math.Abs(moved - 30) < 3 && a.Drive(1).lostSteps == 0, $"move: V 20 deg/s x 1.5 s -> {moved:0.0}° (want ~30, ramp), lost {a.Drive(1).lostSteps}");
        P(a, 1, 0);
        yield return Steps(3f);
        Check(Math.Abs(a.Reading(1)) < 0.5, $"move: P back to 0 -> {a.Reading(1):0.00}°");
        Kill(a);
    }

    IEnumerator Limit()
    {
        Log("== limit: elbow driven into its joint limit (stall, lost steps, no blow-up)");
        var a = StandaloneArm(Origin + new Vector3(6, 0.6f, 0));
        a.GetComponent<ArmBreakage>().breakable = false;
        yield return Steps(1f);
        V(a, 2, 40);
        yield return Steps(5f);
        var d = a.Drive(2);
        float vel = Mathf.Abs((float)a.Joint(2).jointVelocity[0]);
        Log($"at limit: {Axes(a)}, joint speed {vel * Mathf.Rad2Deg:0.0} deg/s");
        Check(d.lostSteps > 0 && vel < 0.2f, $"limit: elbow stalls at {a.Reading(2):0.0}° with {d.lostSteps} lost steps, speed {vel * Mathf.Rad2Deg:0.0} deg/s");
        V(a, 2, 0);
        P(a, 2, 0);
        yield return Steps(4f);
        Check(Math.Abs(a.Reading(2)) < 0.5, $"limit: back to 0 afterwards -> {a.Reading(2):0.00}°");
        Kill(a);
    }

    Bounds FingerBounds(ArticulationBody f)
    {
        Bounds b = default; bool first = true;
        foreach (var c in f.GetComponentsInChildren<Collider>())
        {
            if (c.attachedArticulationBody != f) continue;
            if (first) { b = c.bounds; first = false; } else b.Encapsulate(c.bounds);
        }
        return b;
    }

    // Inner gap between the fingers through point p along u (raycast onto each finger's own colliders).
    static float Gap(ArticulationBody l, ArticulationBody r, Vector3 p, Vector3 u)
    {
        float Dist(ArticulationBody f, Vector3 dir)
        {
            float best = float.PositiveInfinity;
            foreach (var h in Physics.RaycastAll(p, dir, 0.3f, ~0, QueryTriggerInteraction.Ignore))
                if (IsPad(h.collider, f)) best = Mathf.Min(best, h.distance);
            return best;
        }
        return Dist(r, u) + Dist(l, -u);
    }

    /// <summary>One of this finger's gripping faces (they sit on a small body of their own, with the pads' material).</summary>
    static bool IsPad(Collider c, ArticulationBody finger) => c.sharedMaterial != null && c.transform.IsChildOf(finger.transform);

    // Closest points between the two fingers' colliders (alternating projection, convex hulls).
    static float FingerDistance(ArticulationBody l, ArticulationBody r, out Vector3 pl, out Vector3 pr)
    {
        // the pad blocks (the racks pass each other on their way out)
        var cl = l.GetComponentsInChildren<Collider>().Where(c => c.sharedMaterial != null).ToArray();
        var cr = r.GetComponentsInChildren<Collider>().Where(c => c.sharedMaterial != null).ToArray();
        float best = float.PositiveInfinity; pl = pr = Vector3.zero;
        foreach (var a in cl)
            foreach (var b in cr)
            {
                Vector3 x = a.bounds.center, y = b.bounds.center;
                for (int i = 0; i < 8; i++) { y = Physics.ClosestPoint(x, b, b.transform.position, b.transform.rotation); x = Physics.ClosestPoint(y, a, a.transform.position, a.transform.rotation); }
                float d = Vector3.Distance(x, y);
                if (d < best) { best = d; pl = x; pr = y; }
            }
        return best;
    }

    /// <summary>What friction the grip really has: things of different shapes held and pulled harder and harder until they slide. Should be
    /// the pads' coefficient times the squeeze on both sides.</summary>
    static int IntArg(string n, int d) => int.TryParse(Arg(n), out int v) ? v : d;

    IEnumerator GripFriction()
    {
        Log("== slip: a box, a rod across the pads, a rod along them and a ball, pulled out of the grip");
        int k = 0; var mus = new List<float>();
        foreach (var (name, type, size, turn) in new[]
        {
            ("box 40 mm", PrimitiveType.Cube, new Vector3(0.04f, 0.04f, 0.04f), Quaternion.identity),
            ("rod 25 mm across the fingers", PrimitiveType.Cylinder, new Vector3(0.025f, 0.05f, 0.025f), Quaternion.identity),
            ("rod 25 mm along the fingers", PrimitiveType.Cylinder, new Vector3(0.025f, 0.05f, 0.025f), Quaternion.Euler(90, 0, 0)),
            ("ball 40 mm", PrimitiveType.Sphere, new Vector3(0.04f, 0.04f, 0.04f), Quaternion.identity),
        })
            foreach (int dir in new[] { 0, 1 })
            {
                var a = StandaloneArm(Origin + new Vector3(24 + 3 * k++, 0.6f, 0));
                P(a, ArmController.EE, -20);
                yield return Steps(2f);
                GripFrame(a, out var mid, out var u, out var ap, out var w, out _);
                // in the middle of the gripping strips, 7.5 mm from the tips
                float tip = a.Fingers.SelectMany(f => f.GetComponentsInChildren<Collider>()).Where(c => c.sharedMaterial != null)
                             .Max(c => Vector3.Dot(Physics.ClosestPoint(mid + ap, c, c.transform.position, c.transform.rotation) - mid, ap));
                var go = GameObject.CreatePrimitive(type);
                go.transform.localScale = size;
                go.transform.SetPositionAndRotation(mid + ap * (tip - 0.0075f), Quaternion.LookRotation(ap, w) * turn);
                if (type == PrimitiveType.Cylinder) { var m = go.GetComponent<MeshFilter>().sharedMesh; Destroy(go.GetComponent<Collider>()); yield return null; var mc = go.AddComponent<MeshCollider>(); mc.sharedMesh = m; mc.convex = true; }
                go.GetComponent<Collider>().sharedMaterial = new PhysicMaterial { staticFriction = 0.4f, dynamicFriction = 0.35f };
                var rb = go.AddComponent<Rigidbody>(); rb.mass = 0.3f; rb.useGravity = false; rb.solverIterations = IntArg("--slip-p", 32); rb.solverVelocityIterations = IntArg("--slip-v", 4); rb.drag = 5; rb.angularDrag = 5;
                long lost = a.Drive(ArmController.EE).lostSteps;
                var top = a.GetComponentsInChildren<ArticulationBody>().First(b => b.isRoot);
                top.solverIterations = IntArg("--slip-ap", top.solverIterations); top.solverVelocityIterations = IntArg("--slip-av", top.solverVelocityIterations);
                V(a, ArmController.EE, 90);
                for (int i = 0; i < 1000 && a.Drive(ArmController.EE).lostSteps == lost; i++) yield return new WaitForFixedUpdate();
                V(a, ArmController.EE, 0);
                yield return Steps(1f);
                var hand = a.Joint(5).transform; Vector3 pull = dir == 0 ? w : ap;
                Vector3 p0 = hand.InverseTransformPoint(rb.position); float f = 0;
                var pads = a.GetComponentsInChildren<ArticulationBody>().Where(b => b.name.EndsWith("_pad")).Select(b => b.transform).ToArray();
                var l0 = pads.Select(b => b.InverseTransformPoint(rb.position)).ToArray();
                while (f < 200 && (hand.InverseTransformPoint(rb.position) - p0).magnitude < 0.001f)
                {
                    f += 20 * Time.fixedDeltaTime;
                    rb.AddForce(pull * f);
                    yield return new WaitForFixedUpdate();
                    if (Environment.GetCommandLineArgs().Contains("--arm-test-trace") && Mathf.RoundToInt(f * 10) % 30 == 0)
                        Log($"    {f:0} N: moved {((hand.InverseTransformPoint(rb.position) - p0) * 1000).ToString("F3")} mm, in the pads {(pads[0].InverseTransformPoint(rb.position) - l0[0]).magnitude * 1000:0.000} / {(pads[1].InverseTransformPoint(rb.position) - l0[1]).magnitude * 1000:0.000}; speed {(rb.velocity - ((ArticulationBody)a.Joint(5)).velocity).magnitude * 1000:0.0} mm/s");
                }
                var o = a.Drive(ArmController.EE).outputs; float n = Mathf.Abs(o[0].force) + Mathf.Abs(o[1].force), mu = f / n;
                string what = $"slip: {name}, pulled {(dir == 0 ? "across the pads" : "out of the fingers")}: slid at {f:0} N with {n / 2:0} N a finger: friction {mu:0.00}";
                Log("  " + what); mus.Add(mu);
                Destroy(go); Kill(a);
                yield return null;
            }
        // uneven from shape to shape (contact points, the solver), so: right on average, none far out
        float mean = mus.Average(), real = ArmController.PadFriction;
        Check(Mathf.Abs(mean - real) < 0.15f * real && mus.Min() > 0.45f * real && mus.Max() < 1.4f * real,
              $"slip: the grip's friction comes out at {mean:0.00} on average ({mus.Min():0.00} to {mus.Max():0.00} by shape and direction); the pads' is {real:0.0}");
    }

    /// <summary>The control for <see cref="GripFriction"/>: the same with rigid-body pads (<see cref="GripRig"/>).</summary>
    IEnumerator GripFrictionControl()
    {
        Log("== slipcontrol: the same with the stand-in's rigid-body pads");
        int k = 0;
        foreach (var (name, type, size, turn) in new[]
        {
            ("box 40 mm", PrimitiveType.Cube, new Vector3(0.04f, 0.04f, 0.04f), Quaternion.identity),
            ("rod 25 mm across the fingers", PrimitiveType.Cylinder, new Vector3(0.025f, 0.05f, 0.025f), Quaternion.identity),
            ("rod 25 mm along the fingers", PrimitiveType.Cylinder, new Vector3(0.025f, 0.05f, 0.025f), Quaternion.Euler(90, 0, 0)),
            ("ball 40 mm", PrimitiveType.Sphere, new Vector3(0.04f, 0.04f, 0.04f), Quaternion.identity),
        })
            foreach (int dir in new[] { 0, 1 })
            {
                Vector3 at = Origin + new Vector3(-24 - 3 * k++, 1f, 0); var rot = Quaternion.identity;
                var rig = new GripRig(at, rot, 0.08f);
                var go = GameObject.CreatePrimitive(type);
                go.transform.localScale = size; go.transform.SetPositionAndRotation(at, rot * turn);
                if (type == PrimitiveType.Cylinder) { var m = go.GetComponent<MeshFilter>().sharedMesh; Destroy(go.GetComponent<Collider>()); yield return null; var mc = go.AddComponent<MeshCollider>(); mc.sharedMesh = m; mc.convex = true; }
                go.GetComponent<Collider>().sharedMaterial = new PhysicMaterial { staticFriction = 0.4f, dynamicFriction = 0.35f };
                var rb = go.AddComponent<Rigidbody>(); rb.mass = 0.3f; rb.useGravity = false; rb.solverIterations = IntArg("--slip-p", 32); rb.solverVelocityIterations = IntArg("--slip-v", 4); rb.drag = 5; rb.angularDrag = 5;
                yield return rig.Close(); yield return rig.Wait(0.5f);
                Vector3 p0 = rig.InPalm(rb.position); float f = 0, speed = 0;
                while (f < 200 && (rig.InPalm(rb.position) - p0).magnitude < 0.001f)
                {
                    f += 20 * Time.fixedDeltaTime;
                    rb.AddForce((dir == 0 ? Vector3.up : Vector3.forward) * f);
                    yield return rig.Wait(0.004f); speed = rb.velocity.magnitude;
                }
                Log($"slipcontrol: {name}, pulled {(dir == 0 ? "across the pads" : "out of the fingers")}: slid at {f:0} N with {rig.Squeeze:0} N a finger: friction {f / (2 * rig.Squeeze):0.00}, speed just before {speed * 1000:0} mm/s");
                Destroy(go); rig.Destroy();
                yield return null;
            }
    }

    /// <summary>The wrist turns on and on (its limits are +-573 deg): through half and whole turns, both ways.</summary>
    IEnumerator WristRoll()
    {
        Log("== roll: the wrist roll through +-400 deg");
        var a = StandaloneArm(Origin + new Vector3(21, 0.6f, 0));
        yield return Steps(1f);
        var ee = a.GetComponentsInChildren<ArticulationBody>().First(b => b.name == "link_5").transform;
        Vector3 p0 = ee.position; float far = 0, jump = 0, last = a.Joint(5).jointPosition[0];
        foreach (int way in new[] { 1, -1, -1 })
        {
            V(a, 5, 40 * way);
            for (int i = 0; i < 2000; i++)
            {
                yield return new WaitForFixedUpdate();
                far = Mathf.Max(far, (ee.position - p0).magnitude);
                if (a.Joint(5).jointPosition.dofCount == 0) { Check(false, $"roll: the wrist broke off at {last * Mathf.Rad2Deg:0.0} deg"); Kill(a); yield break; }
                float q = a.Joint(5).jointPosition[0]; jump = Mathf.Max(jump, Mathf.Abs(q - last)); last = q;
                if (i % 400 == 399 || Mathf.Abs(Mathf.Abs(q) * Mathf.Rad2Deg - 180) < 0.8f) Log($"  wrist roll {a.Reading(5):0.0} deg (joint {q * Mathf.Rad2Deg:0.0}), wrist moved {(ee.position - p0).magnitude * 1000:0.0} mm, {a.Drive(5).torque:0.0} N·m, lost {a.Drive(5).lostSteps}");
            }
        }
        Check(far < 0.01f && jump < 0.1f, $"roll: the wrist stays put while it turns (moved at most {far * 1000:0.0} mm; the joint's reading jumped at most {jump * Mathf.Rad2Deg:0.0} deg in a step)");
        Kill(a);
    }

    /// <summary>Push the gripper sideways and down by hand (a force on the gripper, nothing else) and compare how far it gives with
    /// the springs' sum: every joint's gearbox, the two tubes and the gripper's mount; then turn the push round: the play shows.</summary>
    IEnumerator Flexing()
    {
        Log("== flex: the gripper pushed with a known force, against the sum of the joints' and tubes' springs; backlash on reversal");
        var a = StandaloneArm(Origin + new Vector3(18, 0.6f, 0));
        P(a, 2, 40); P(a, 4, 20);
        yield return Steps(4f);
        V(a, 2, 0); V(a, 4, 0);       // hold like the motors do: a 'P' move closes its loop on the joint and takes the sag out
        var ee = a.GetComponentsInChildren<ArticulationBody>().First(b => b.name == "ee_base_link");
        var springs = a.GetComponentsInChildren<ArticulationBody>().Where(b => b.name.Contains("_flex")).ToArray();
        foreach (var l in springs)
            Log($"  spring joint {l.name}: {l.xDrive.stiffness * Mathf.Deg2Rad:0} N·m/deg");
        Vector3 side = Vector3.Cross(Vector3.up, ee.transform.position - a.transform.position).normalized;
        IEnumerator Push(Vector3 f, float s, Action<Vector3> done)
        {
            for (int i = 0; i < s / Time.fixedDeltaTime; i++)
            {
                ee.AddForceAtPosition(f * Mathf.Min(1, i / 50f), ee.transform.position);
                yield return new WaitForFixedUpdate();
            }
            done(ee.transform.position);
        }
        // how far the point gives along f per the springs: sum over the joints of (moment about the joint)^2 / stiffness / force
        float Give(Vector3 f, bool play)
        {
            Vector3 p = ee.transform.position, n = f.normalized; float x = 0;
            for (int i = 0; i < 6; i++)
            {
                var j = a.Joint(i); var d = a.Drive(i); var o = d.outputs[0];
                Vector3 ax = (j.transform.rotation * j.anchorRotation * Vector3.right).normalized;
                float arm = Vector3.Dot(Vector3.Cross(p - j.transform.TransformPoint(j.anchorPosition), n), ax);
                double motor = d.available * d.spec.ElectricalPerOutputRad;
                x += play ? Mathf.Abs(arm) * 2 * o.play : arm * arm * f.magnitude * (float)(1 / (double)o.stiffness + 1 / motor);
            }
            if (play) return x;
            foreach (var b in springs)
                x += Mathf.Pow(Vector3.Dot(Vector3.Cross(p - b.transform.TransformPoint(b.anchorPosition), n), b.transform.rotation * b.anchorRotation * Vector3.right), 2) * f.magnitude / b.xDrive.stiffness;
            return x;
        }
        foreach (var (name, dir) in new[] { ("sideways", side), ("down", Vector3.down) })
        {
            // 10 and 30 N the same way: the play is taken up in both
            Vector3 p10 = default, p30 = default, back = default;
            yield return Push(dir * 10, 1.5f, p => p10 = p);
            yield return Push(dir * 30, 1.5f, p => p30 = p);
            yield return Push(dir * -10, 1.5f, p => back = p);
            float got = Vector3.Dot(p30 - p10, dir) * 1000, want = Give(dir * 20, false) * 1000;
            float loose = Vector3.Dot(p10 - back, dir) * 1000 - want, all = Give(dir, true) * 1000;
            Check(Mathf.Abs(got - want) < 0.15f * want + 0.1f, $"flex {name}: 20 N more gives {got:0.00} mm, the springs add up to {want:0.00} mm ({20 / got:0.0} N/mm at the gripper)");
            if (name == "sideways") Check(loose > 0.5f * all && loose < 1.2f * all, $"backlash {name}: turning 10 N round moves it {loose:0.0} mm beyond the springs; all the joints' play adds up to {all:0.0} mm");
            else Log($"  backlash {name}: turning 10 N round moves it {loose:0.0} mm beyond the springs (of {all:0.0}: the weight keeps the loaded joints on one side)");
        }
        foreach (bool loop in new[] { false, true })
        {
            if (loop) for (int i = 0; i < 6; i++) P(a, i, a.Reading(i) + (i == 0 ? 5 : 0));
            yield return Push(Vector3.zero, 3f, _ => { });
            Vector3 p0 = ee.transform.position; float far = 0;      // positions: an articulation's velocities read high
            for (int i = 0; i < 400; i++) { yield return new WaitForFixedUpdate(); far = Mathf.Max(far, (ee.transform.position - p0).magnitude); }
            Check(far < 0.0005f, $"flex: left alone {(loop ? "in position mode, moved 5 deg," : "")} the arm stands still (gripper wanders {far * 1000:0.000} mm in 2 s)");
        }
        Kill(a);
    }

    IEnumerator Geometry()
    {
        Log("== geom: gripper finger distance vs EE position");
        var a = StandaloneArm(Origin + new Vector3(15, 0.6f, 0));
        yield return Steps(1f);
        var fl = a.Fingers[0]; var fr = a.Fingers[1];
        var w = a.Joint(5).transform;
        foreach (double t in new[] { -65.0, -40, -20, 0, 20, 40, 60 })
        {
            P(a, ArmController.EE, t);
            yield return Steps(1.2f);
            float d = FingerDistance(fl, fr, out var pl, out var pr);
            Log($"EE {a.Reading(6):0.0}° (q {fl.jointPosition[0] * 1000:0.0} / {fr.jointPosition[0] * 1000:0.0} mm): closest {d * 1000:0.0} mm at L {w.InverseTransformPoint(pl).ToString("F3")} R {w.InverseTransformPoint(pr).ToString("F3")} " +
                $"Lc {w.InverseTransformPoint(FingerBounds(fl).center).ToString("F3")} Rc {w.InverseTransformPoint(FingerBounds(fr).center).ToString("F3")} tt {w.InverseTransformPoint(a.transform.GetComponentsInChildren<Transform>().First(x => x.name == "link_tt").position).ToString("F3")}");
        }
        Kill(a);
    }

    // Pad zone: the closing axis u (left -> right closest points), the approach (wrist -> pads, across u) and the width axis.
    static void GripFrame(ArmController a, out Vector3 mid, out Vector3 u, out Vector3 approach, out Vector3 width, out float gap)
    {
        var fl = a.Fingers[0]; var fr = a.Fingers[1];
        gap = FingerDistance(fl, fr, out var pl, out var pr);
        mid = (pl + pr) / 2; u = (pr - pl).normalized;
        approach = mid - a.Joint(5).transform.position; approach -= Vector3.Dot(approach, u) * u; approach.Normalize();
        width = Vector3.Cross(u, approach).normalized;
    }

    static Vector3 GripMid(ArmController a) { FingerDistance(a.Fingers[0], a.Fingers[1], out var pl, out var pr); return (pl + pr) / 2; }

    // One finger's inner face as a depth map: rays from the plane through `mid` (normal u) toward the finger.
    static string FaceMap(ArticulationBody f, Vector3 mid, Vector3 dir, Vector3 approach, Vector3 width)
    {
        var sb = new System.Text.StringBuilder();
        sb.Append("      w\\a(mm)");
        for (int ia = -40; ia <= 40; ia += 5) sb.Append($"{ia,6}");
        sb.Append('\n');
        for (int iw = -30; iw <= 30; iw += 5)
        {
            sb.Append($"      {iw,6}  ");
            for (int ia = -40; ia <= 40; ia += 5)
            {
                Vector3 p = mid + approach * ia * 0.001f + width * iw * 0.001f;
                float best = float.PositiveInfinity;
                foreach (var h in Physics.RaycastAll(p, dir, 0.3f, ~0, QueryTriggerInteraction.Ignore))
                    if (IsPad(h.collider, f)) best = Mathf.Min(best, h.distance);
                sb.Append(float.IsInfinity(best) ? "     ." : $"{best * 1000,6:0}");
            }
            sb.Append('\n');
        }
        return sb.ToString();
    }

    IEnumerator GripperProbe()
    {
        Log("== gprobe: finger closing range, inner faces, gripper-down pose");
        var a = StandaloneArm(Origin + new Vector3(21, 0.6f, 0));
        yield return Steps(1f);
        var fl = a.Fingers[0]; var fr = a.Fingers[1];
        var rootB = a.GetComponentsInChildren<ArticulationBody>().First(b => b.isRoot);
        Log($"where: arm transform {a.transform.position.ToString("F3")}, root body {rootB.name} {rootB.transform.position.ToString("F3")}, base joint {a.Joint(0).transform.position.ToString("F3")}, wrist {a.Joint(5).transform.position.ToString("F3")}, finger {fl.transform.position.ToString("F3")} / closest-point mid {(GripMid(a)).ToString("F3")}");
        foreach (var f in a.Fingers)
        {
            var cs = f.GetComponentsInChildren<Collider>().Where(c => IsPad(c, f)).ToArray();
            Log($"{f.name}: {cs.Length} colliders ({string.Join(", ", cs.Select(c => c.GetType().Name + (c is MeshCollider m && m.sharedMesh != null ? $" {m.sharedMesh.vertexCount}v" : "") + (c.sharedMaterial != null ? " " + c.sharedMaterial.name : "")).Distinct())}), limits {f.xDrive.lowerLimit * 1000:0.0}..{f.xDrive.upperLimit * 1000:0.0} mm, mass {f.mass * 1000:0} g");
        }
        foreach (double t in new[] { -65.0, -30, 0, 30, 60, 90, 110, 122, 140 })
        {
            P(a, ArmController.EE, t);
            yield return Steps(2f);
            GripFrame(a, out var mid, out var u, out var ap, out var w, out float gap);
            var d = a.Drive(6);
            Log($"EE cmd {t:0}° read {a.Reading(6):0.0}° q {fl.jointPosition[0] * 1000:0.0} / {fr.jointPosition[0] * 1000:0.0} mm: closest {gap * 1000:0.0} mm, " +
                $"ray gap at mid {Gap(fl, fr, mid, u) * 1000:0.0} mm, forces {d.outputs[0].force:0.0}/{d.outputs[1].force:0.0} N, lost {d.lostSteps}");
            if (t == -65 || t == 60 || t == 122)
            {
                Log($"  right finger face (mm from the mid plane along u), approach -> columns, width -> rows:\n" + FaceMap(fr, mid, u, ap, w));
                Log($"  left finger face:\n" + FaceMap(fl, mid, -u, ap, w));
            }
        }
        P(a, ArmController.EE, -65);
        yield return Steps(2f);
        // which way the gripper points for wrist pitch / elbow
        foreach (double e in new[] { 0.0, 45, 90 })
            foreach (double wp in new[] { -120.0, -90, -60, -30, 0, 30, 60, 90, 120 })
            {
                P(a, 2, e); P(a, 4, wp);
                yield return Steps(4f);
                GripFrame(a, out var mid, out var u, out var ap, out var w, out float gap);
                Log($"elbow {a.Reading(2):0} wrist {a.Reading(4):0}: approach {ap.ToString("F2")} u {u.ToString("F2")} mid {(mid - a.transform.position).ToString("F3")} (base-relative) lost {a.Drive(4).lostSteps}");
            }
        Kill(a);
    }

    // ---------------------------------------------------------------- the real rock pick hammer

    // A grasp on the hammer lying on its side: the point between the pads in hammer-local mm (y = up the handle from the butt,
    // x = toward the pick), closing across local x.
    struct HammerGrasp
    {
        public string name; public Vector2 at; public bool hold, swings, info;
        public HammerGrasp(string n, float x, float y, bool hold = false, bool swings = false, bool info = false)
        { name = n + (hold ? ", close held" : ""); at = new Vector2(x, y); this.hold = hold; this.swings = swings; this.info = info; }
    }

    // hold = the operator keeps the close button down the whole time (the stepper stays stalled, buzzing, at full squeeze).
    // swings = the centre of mass is so far from the pinch that its weight twists harder than the pads' torsional friction
    // (~mu N L / 4 a pad for a 50 mm line contact: ~0.9 N·m for two pads at 37 N, mu 1): the hammer swings round the pinch until
    // it hangs, as it would from a real gripper. Then it only has to stay held; the others must not move in the grip.
    static readonly HammerGrasp[] HammerGraspList =
    {
        new HammerGrasp("shank 180 mm (50 mm below the centre of mass)", 0, 180),
        new HammerGrasp("shank 200 mm (just below the neck's flare)", 0, 200),
        // Info only (2026-12-06): the rubber grip, 160 mm from the centre of mass, is a marginal grasp. Lifted, the hammer swings
        // round the pinch at once (1.4 N·m against ~0.9), and while the pads slip round they hardly resist sliding (a spinning
        // contact slides easily), so it slides 50-80 mm up the tapering grip (32 -> 21 mm). Released, that is more than the
        // ~2.5 mm a side of finger flex still squeezing: it drops. Held, the motor follows; it stayed in one run and slid off in
        // the next. Grasp the shank near the centre of mass.
        new HammerGrasp("rubber grip 70 mm (160 mm from the centre of mass)", 0, 70, swings: true, info: true),
        new HammerGrasp("head across its 170 mm length", 30, 286, swings: true),
        new HammerGrasp("shank 180 mm", 0, 180, true),
        new HammerGrasp("shank 200 mm", 0, 200, true),
        // the 55 mm strip reaches 242 mm here, over the neck's flare (from 235 mm): its end alone bears on the slope, and it holds or
        // squeezes the hammer out from one run to the next
        new HammerGrasp("shank 215 mm, over the neck's flare", 0, 215, info: true),
        new HammerGrasp("shank 215 mm, over the neck's flare", 0, 215, true, info: true),
        new HammerGrasp("rubber grip 70 mm", 0, 70, true, true, true),
    };

    IEnumerator HammerGrasps()
    {
        Log("== hammer: the arm picks up the rock pick hammer (RockPickHammer) from a table, pads pointing down");
        int k = 0;
        var pick = Arg("--arm-hammer-case");
        foreach (var g in HammerGraspList)
        {
            int i = k++;
            if (pick != null && !pick.Split(',').Contains(i.ToString())) continue;
            yield return HammerGraspTest(g, Origin + new Vector3(24 + 3 * i, 0.6f, 0));
        }
    }

    IEnumerator HammerGraspTest(HammerGrasp g, Vector3 at)
    {
        var a = StandaloneArm(at);
        var wrist = a.Joint(5).transform;
        P(a, 2, 0); P(a, 4, -30); P(a, ArmController.EE, -65);
        yield return Steps(4f);
        // which shoulder direction lifts the pads
        GripFrame(a, out var mid0, out _, out _, out _, out _);
        P(a, 1, 8);
        yield return Steps(1.5f);
        GripFrame(a, out var mid1, out _, out _, out _, out _);
        float liftSign = mid1.y > mid0.y ? 1 : -1;
        P(a, 1, 0);
        yield return Steps(1.5f);
        GripFrame(a, out var mid, out var u, out var ap, out var w, out float open);

        // fingertips: the lowest point of the finger hulls along the approach
        float tip = float.PositiveInfinity;
        foreach (var f in a.Fingers)
            foreach (var c in f.GetComponentsInChildren<Collider>().Where(c => IsPad(c, f)))
                tip = Mathf.Min(tip, Physics.ClosestPoint(mid + ap * 1f, c, c.transform.position, c.transform.rotation).y);
        float tableTop = tip - 0.004f;
        var table = GameObject.CreatePrimitive(PrimitiveType.Cube);
        table.name = "hammer table";
        table.transform.localScale = new Vector3(0.6f, 0.05f, 0.6f);
        table.transform.position = new Vector3(mid.x, tableTop - 0.025f, mid.z);

        // the hammer on its side (+z down), handle across the closing axis, the grasp point between the pads
        Vector3 handle = Vector3.ProjectOnPlane(w, Vector3.up).normalized;
        Quaternion rot = Quaternion.LookRotation(Vector3.down, handle);
        if (Vector3.Dot(rot * Vector3.right, u) < 0) { handle = -handle; rot = Quaternion.LookRotation(Vector3.down, handle); }
        Vector3 local = new Vector3(g.at.x, g.at.y, 0) * 0.001f;
        Vector3 grasp = new Vector3(mid.x, tableTop + RockPickHammer.LyingHeight + 0.002f, mid.z);
        var go = new GameObject("test hammer");
        go.transform.SetPositionAndRotation(grasp - rot * local, rot);
        var h = go.AddComponent<RockPickHammer>();
        var rec = go.AddComponent<ContactRecorder>();
        bool trace = Environment.GetCommandLineArgs().Contains("--arm-hammer-trace");
        yield return Steps(1.5f);
        var body = h.Body;
        var fl0 = a.Fingers[0].transform.position; var fr0 = a.Fingers[1].transform.position;
        Vector3 GraspWorld() => body.position + body.rotation * local;
        float aboveTable = GraspWorld().y - tableTop;
        float graspUp = Vector3.Dot(GraspWorld() - tip * Vector3.up - new Vector3(mid.x, 0, mid.z), Vector3.up);
        Log($"[{g.name}] pads open {open * 1000:0} mm, tips {(tip - at.y) * 1000:0} mm below the base, grasp section centre {graspUp * 1000:0.0} mm above the fingertips; " +
            $"hammer {body.mass:0.000} kg settled {(OnlyTouches(h, table) ? "on the table" : "TOUCHING SOMETHING ELSE")}");

        // close like an operator holding the button: 90 deg/s at the EE motor until it stalls, then let go of the button
        var d = a.Drive(6);
        long lost0 = d.lostSteps;
        V(a, ArmController.EE, 90);
        float tContact = -1;
        for (int i = 0; i < 40; i++)
        {
            yield return Steps(0.1f);
            if (tContact < 0 && h.TouchingRover) tContact = i * 0.1f;
        }
        if (!g.hold) V(a, ArmController.EE, 0);
        yield return Steps(0.5f);
        {
            Vector3 ml = a.Fingers[0].transform.position - fl0, mr = a.Fingers[1].transform.position - fr0;
            Log($"  finger travel while closing (u / approach / width, mm): left {Vector3.Dot(ml, u) * 1000:0.0} / {Vector3.Dot(ml, ap) * 1000:0.0} / {Vector3.Dot(ml, w) * 1000:0.0}, right {Vector3.Dot(mr, u) * 1000:0.0} / {Vector3.Dot(mr, ap) * 1000:0.0} / {Vector3.Dot(mr, w) * 1000:0.0}");
            Log("  contacts after closing: " + rec.Describe(wrist));
        }
        float gap = FingerDistance(a.Fingers[0], a.Fingers[1], out _, out _);
        float squeeze = Mathf.Min(Mathf.Abs(d.outputs[0].force), Mathf.Abs(d.outputs[1].force));
        Log($"  closed: contact after {tContact:0.0} s, EE {a.Reading(6):0.0}°, closest finger hulls {gap * 1000:0.0} mm, squeeze {d.outputs[0].force:0.0} / {d.outputs[1].force:0.0} N (max {a.MaxGripForce:0}), lost {d.lostSteps - lost0} steps, hammer moved {(GraspWorld() - grasp).magnitude * 1000:0.0} mm");

        // lift: shoulder 30 deg (~35 cm: a hammer hanging from its head clears the table)
        Vector3 relG = wrist.InverseTransformPoint(GraspWorld());
        Quaternion relR = Quaternion.Inverse(wrist.rotation) * body.rotation;
        Vector3 uW = wrist.InverseTransformDirection(u), handleW = wrist.InverseTransformDirection(body.rotation * Vector3.up);
        // roll = about the handle (the section turning between the pads); pivot = the handle swinging about the pinch line (u)
        float Roll() { Vector3 x = wrist.InverseTransformDirection(body.rotation * Vector3.right), hy = wrist.InverseTransformDirection(body.rotation * Vector3.up);
                       return Vector3.Angle(Vector3.ProjectOnPlane(x, hy), Vector3.ProjectOnPlane(uW, hy)); }
        float Pivot() { Vector3 hy = wrist.InverseTransformDirection(body.rotation * Vector3.up); return Vector3.SignedAngle(Vector3.ProjectOnPlane(handleW, uW), Vector3.ProjectOnPlane(hy, uW), uW); }
        Log($"  before lifting: roll {Roll():0.0}°, pivot {Pivot():0.0}°");
        float com0 = body.worldCenterOfMass.y;
        P(a, 1, 30 * liftSign);
        for (int i = 0; i < 60; i++)
        {
            yield return Steps(0.05f);
            if (trace && (i < 30 || i % 5 == 0))
                Log($"    t {i * 0.05f:0.00} shoulder {a.Reading(1):0.0}° squeeze {d.outputs[0].force:0.0}/{d.outputs[1].force:0.0} q {a.Fingers[0].jointPosition[0] * 1000:0.0}/{a.Fingers[1].jointPosition[0] * 1000:0.0} grasp in wrist {((wrist.InverseTransformPoint(GraspWorld()) - relG) * 1000).ToString("F1")} roll {Roll():0.0}° pivot {Pivot():0.0}° | " + rec.Describe(wrist));
        }
        float slip = (wrist.InverseTransformPoint(GraspWorld()) - relG).magnitude;
        float pivot = Quaternion.Angle(relR, Quaternion.Inverse(wrist.rotation) * body.rotation);
        float rise = body.worldCenterOfMass.y - com0;
        bool lifted = h.Lifted;
        Log($"  lifted: centre of mass up {rise * 1000:0} mm, Lifted={lifted}, grasp point slipped {slip * 1000:0.0} mm, turned {pivot:0.0}° in the gripper (roll {Roll():0.0}°, pivot {Pivot():0.0}°), squeeze {d.outputs[0].force:0.0} / {d.outputs[1].force:0.0} N, lost {d.lostSteps - lost0}");
        void HCheck(bool ok, string what) { if (g.info) Log((ok ? "INFO (would pass) " : "INFO (would fail) ") + what); else Check(ok, what); }
        HCheck(lifted && rise > 0.1f, $"hammer [{g.name}]: picked up off the table (Lifted, centre of mass up {rise * 1000:0} mm)");
        if (!g.swings) HCheck(slip < 0.01f, $"hammer [{g.name}]: stays put in the grip after lifting (grasp point slipped {slip * 1000:0.0} mm, pivot {pivot:0.0}°)");

        // carry: roll the forearm 60 deg, yaw the base 30 deg, hold 2 s
        P(a, 3, 60); P(a, 0, 30);
        yield return Steps(2.5f);
        yield return Steps(2f);
        float slip2 = (wrist.InverseTransformPoint(GraspWorld()) - relG).magnitude;
        float pivot2 = Quaternion.Angle(relR, Quaternion.Inverse(wrist.rotation) * body.rotation);
        Log($"  carried (forearm roll 60°, base 30°, 2 s): slipped {slip2 * 1000:0.0} mm, turned {pivot2:0.0}° (roll {Roll():0.0}°, pivot {Pivot():0.0}°), Lifted={h.Lifted}, squeeze {d.outputs[0].force:0.0} / {d.outputs[1].force:0.0} N");
        if (g.swings) HCheck(h.Lifted, $"hammer [{g.name}]: still held after carrying (swung {pivot2:0}° round the pinch, slid {slip2 * 1000:0} mm)");
        else HCheck(h.Lifted && slip2 < 0.02f, $"hammer [{g.name}]: carried without moving in the grip (slipped {slip2 * 1000:0.0} mm, turned {pivot2:0.0}°)");

        // give: open
        V(a, ArmController.EE, -150);
        yield return Steps(1.5f);
        HCheck(!h.TouchingRover, $"hammer [{g.name}]: opening lets go");
        Destroy(go); Destroy(table);
        Kill(a);
        yield return Steps(0.2f);
    }

    /// <summary>The hammer's contacts in the last physics step (OnCollisionStay).</summary>
    class ContactRecorder : MonoBehaviour
    {
        readonly List<(Collider c, Vector3 p, Vector3 n, float sep, Vector3 j)> now = new List<(Collider, Vector3, Vector3, float, Vector3)>();
        readonly List<ContactPoint> buf = new List<ContactPoint>();
        void FixedUpdate() => now.Clear();   // runs before the step; the collision callbacks after it
        void OnCollisionStay(Collision c) => Add(c);
        void OnCollisionEnter(Collision c) => Add(c);
        void Add(Collision c)
        {
            c.GetContacts(buf);
            Vector3 j = c.impulse;
            foreach (var p in buf) now.Add((p.otherCollider, p.point, p.normal, p.separation, j));
        }
        public string Describe(Transform frameT)
        {
            var groups = now.GroupBy(x => x.c != null && x.c.attachedArticulationBody != null ? x.c.attachedArticulationBody.name : x.c != null ? x.c.name : "?");
            return string.Join("; ", groups.Select(gr => $"{gr.Key} x{gr.Count()}: " + string.Join(" ", gr.Take(6).Select(x =>
                $"p{(frameT.InverseTransformPoint(x.p) * 1000).ToString("F0")} n{frameT.InverseTransformDirection(x.n).ToString("F2")} s{x.sep * 1000:0.0}")) +
                $" J {frameT.InverseTransformDirection(gr.First().j / Time.fixedDeltaTime).ToString("F1")}N"));
        }
    }

    // The hammer touches nothing but the table (a sleeping body keeps its last contacts; good enough here).
    static bool OnlyTouches(RockPickHammer h, GameObject table) => h.OnGround && !h.TouchingRover;

    IEnumerator Grip()
    {
        Log("== grip: close on a box, stop commanding, release the box, lift, open");
        var a = StandaloneArm(Origin + new Vector3(9, 0.6f, 0));
        yield return Steps(1f);
        // Point the gripper down: wrist pitch, so a box hangs in it.
        V(a, ArmController.EE, -150);
        yield return Steps(1f);
        V(a, ArmController.EE, 0);
        yield return Steps(0.3f);
        var fl = a.Fingers[0]; var fr = a.Fingers[1];
        var wrist = a.Joint(5).transform;
        float open = FingerDistance(fl, fr, out var pl, out var pr);
        Vector3 u = (pr - pl).normalized;
        // Box centre between the fingertips' closest points, 1.5 cm in from the tips (towards the wrist).
        Vector3 inward = (wrist.position - (pl + pr) / 2); inward -= Vector3.Dot(inward, u) * u; inward.Normalize();
        Vector3 mid = (pl + pr) / 2 + inward * 0.015f;
        float gap = FingerDistance(fl, fr, out _, out _);
        Log($"open: fingers {open * 1000:0} mm apart, EE {a.Reading(6):0}°");
        float size = 0.05f;
        var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = "grip box";
        box.transform.localScale = Vector3.one * size;
        box.transform.SetPositionAndRotation(mid, Quaternion.LookRotation(u, inward));
        var rb = box.AddComponent<Rigidbody>();
        rb.mass = 0.2f;
        rb.isKinematic = true;
        long lost0 = a.Drive(6).lostSteps;
        V(a, ArmController.EE, 90);
        yield return Steps(2.5f);
        var d = a.Drive(6);
        Log($"closing: EE {a.Reading(6):0.0}°, finger forces {d.outputs[0].force:0.0} / {d.outputs[1].force:0.0} N, motor {d.torque:0.00}/{d.available:0.00} N·m, lost {d.lostSteps - lost0}");
        Check(d.lostSteps > lost0, $"grip: motor stalls on the box (lost {d.lostSteps - lost0} steps)");
        V(a, ArmController.EE, 0);   // stop: nothing commanded from here on
        yield return Steps(0.3f);
        rb.isKinematic = false;
        var ee = wrist;  // wrist pitch link: the box should move with it
        Vector3 rel0 = ee.InverseTransformPoint(box.transform.position);
        var forces = new List<float>();
        for (int i = 0; i < 10; i++)
        {
            yield return Steps(0.2f);
            forces.Add(Mathf.Min(Mathf.Abs(d.outputs[0].force), Mathf.Abs(d.outputs[1].force)));
        }
        float slip = (ee.InverseTransformPoint(box.transform.position) - rel0).magnitude;
        Log($"held 2 s with no command: squeeze {string.Join(" ", forces.Select(f => f.ToString("0.0")))} N, box moved {slip * 1000:0.0} mm in the gripper");
        Check(forces.Min() > 5f && forces.Max() - forces.Min() < 0.25f * forces.Max() + 0.5f, $"grip: squeeze holds without a command ({forces.Min():0.0}-{forces.Max():0.0} N, max {a.MaxGripForce:0} N)");
        Check(slip < 0.005f, $"grip: box stays in the gripper ({slip * 1000:0.0} mm)");

        Vector3 tip0 = box.transform.position;
        P(a, 1, 20);
        yield return Steps(1.5f);
        P(a, 3, 60);
        yield return Steps(2f);
        float slip2 = (ee.InverseTransformPoint(box.transform.position) - rel0).magnitude;
        Log($"moved the arm: box travelled {Vector3.Distance(tip0, box.transform.position) * 1000:0} mm, slipped {slip2 * 1000:0.0} mm. {Axes(a)}");
        // A cube pinched at two faces can pivot about the pinch line (so can a real one); it must not come out.
        Check(slip2 < 0.03f && Vector3.Distance(tip0, box.transform.position) > 0.05f, $"grip: box moves with the arm and stays in the gripper (shifted {slip2 * 1000:0.0} mm, pivoting allowed)");

        // Heavier: 1 kg.
        rb.mass = 1f;
        Vector3 rel1 = ee.InverseTransformPoint(box.transform.position);
        yield return Steps(1.5f);
        float slip3 = (ee.InverseTransformPoint(box.transform.position) - rel1).magnitude;
        Log($"1 kg box: slipped {slip3 * 1000:0.0} mm in 1.5 s");

        V(a, ArmController.EE, -150);
        yield return Steps(1f);
        float fell = (ee.InverseTransformPoint(box.transform.position) - rel1).magnitude;
        Check(fell > 0.03f, $"grip: opening drops the box (moved {fell * 1000:0} mm)");
        Destroy(box);
        Kill(a);
    }

    IEnumerator DropOn(ArmController a, float mass, float size, float height, Action<GameObject> done)
    {
        var target = a.Joint(3);   // forearm
        var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = $"drop {mass} kg";
        box.transform.localScale = Vector3.one * size;
        box.transform.position = target.worldCenterOfMass + Vector3.up * (height + size / 2 + 0.08f);
        box.AddComponent<Rigidbody>().mass = mass;
        yield return Steps(2.5f);
        done(box);
    }

    IEnumerator Drop()
    {
        Log("== drop: boxes onto the forearm");
        var a = StandaloneArm(Origin + new Vector3(12, 0.6f, 0));
        var br = a.GetComponent<ArmBreakage>();
        yield return Steps(1.5f);
        GameObject box = null;
        yield return DropOn(a, 0.5f, 0.08f, 0.3f, b => box = b);
        Log("0.5 kg from 0.3 m: " + Loads(br));
        Log("  PEAKS drop 0.5 kg: " + Peaks(br));
        br.ResetPeaks();
        Check(!br.AnyBroken, "drop: 0.5 kg from 0.3 m breaks nothing");
        // Box resting on the forearm: elbow and shoulder carry its weight too (checks the contact force signs).
        var shoulder = br.links.First(l => l.name == "link_2");
        float w = (SubtreeMass(shoulder.body) + 0.5f) * 9.81f;
        Log($"  shoulder force with the box resting on the forearm {shoulder.force:0.0} N, weight {w:0.0} N");
        Check(Mathf.Abs(shoulder.force - w) < 0.2f * w, $"drop: contact forces counted with the right sign ({shoulder.force:0.0} vs {w:0.0} N)");
        Destroy(box);
        yield return Steps(0.5f);

        yield return DropOn(a, 80f, 0.40f, 1.5f, b => box = b);
        Log("80 kg from 1.5 m: " + Loads(br));
        Log("  PEAKS drop 80 kg: " + Peaks(br));
        var broke = br.links.Where(l => l.broken).Select(l => ArmBreakage.NiceName(l.name) + " (" + l.brokeBecause + ")").ToArray();
        Check(broke.Length > 0, "drop: 80 kg from 1.5 m breaks the arm: " + string.Join(", ", broke));
        Log("after break: " + Axes(a));
        Destroy(box);
        yield return Steps(0.5f);

        var fixedArm = br.Repair();
        yield return Steps(2f);
        var fa = fixedArm.GetComponent<ArmController>();
        bool intact = !fixedArm.AnyBroken && Enumerable.Range(0, 7).All(i => fa.Powered(i));
        Log("repaired: " + Axes(fa));
        Check(intact && Math.Abs(fa.Reading(1)) < 1.5, $"drop: FIX ARM gives an intact arm at home (shoulder {fa.Reading(1):0.00}°), debris gone: {br == null}");
        Kill(fa);
    }

    string Pose(GameObject rover, Transform body) =>
        $"chassis y {body.position.y - Origin.y:0.000} euler {body.eulerAngles.ToString("F1")} wheels y " +
        string.Join(" ", rover.GetComponentsInChildren<DriveWheel>().Select(w => (w.transform.position.y - Origin.y).ToString("0.000"))) +
        " bogies " + string.Join(" ", rover.GetComponentsInChildren<ArticulationBody>().Where(b => b.name.Contains("bogie")).Select(b => (b.jointPosition.dofCount > 0 ? b.jointPosition[0] * Mathf.Rad2Deg : 0).ToString("0.0")));

    IEnumerator Push()
    {
        Log("== push: shoulder drives the gripper down onto a block until the motor stalls");
        var a = StandaloneArm(Origin + new Vector3(18, 0.6f, 0));
        var br = a.GetComponent<ArmBreakage>();
        yield return Steps(1f);
        var tt = a.transform.GetComponentsInChildren<Transform>().First(x => x.name == "link_tt");
        var block = GameObject.CreatePrimitive(PrimitiveType.Cube);
        block.name = "push block";
        block.transform.localScale = new Vector3(0.3f, 0.6f, 0.3f);
        block.transform.position = tt.position - Vector3.up * 0.33f;
        br.ResetPeaks();
        for (int dir = -1; dir <= 1; dir += 2)
        {
            V(a, 1, 15 * dir);
            yield return Steps(4f);
            Log($"shoulder {(dir < 0 ? "-" : "+")}: {Axes(a)}");
        }
        V(a, 1, 0);
        Check(br.AnyBroken, "push: forcing the gripper into a block with the shoulder at stall breaks the arm" + (br.AnyBroken ? ": " + string.Join(", ", br.links.Where(l => l.broken).Select(l => ArmBreakage.NiceName(l.name))) : ""));
        Log("  PEAKS push: " + Peaks(br) + (br.AnyBroken ? "  BROKE: " + string.Join(", ", br.links.Where(l => l.broken).Select(l => l.name + " " + l.brokeBecause)) : ""));
        Destroy(block);
        Kill(a);
    }

    // ---- breaking in a bent pose ----

    /// <summary>One part broken off on purpose while the arm is bent: only that part may go, everything else stays where it was. (PhysX makes
    /// the articulation anew when a link leaves it, and forgets its joints' positions and speeds: <see cref="ArticulationMemory"/>.)</summary>
    IEnumerator Bent()
    {
        Log("== bent: a part broken off with the arm bent");
        yield return BentCase("finger, holding", Origin + new Vector3(24, 1.2f, 0), false, "finger_left", false);
        yield return BentCase("wrist, holding", Origin + new Vector3(27, 1.2f, 0), false, "link_5", false);
        yield return BentCase("finger, elbow turning", Origin + new Vector3(30, 1.2f, 0), false, "finger_left", true);
        yield return BentCase("finger, on the rover driving", Origin + new Vector3(40, 0.45f, -40), true, "finger_left", false);
        yield return BentCase("wrist, on the rover driving", Origin + new Vector3(46, 0.45f, -40), true, "link_5", false);
        yield return BentWheel(Origin + new Vector3(52, 0.45f, -40));
    }

    /// <summary>The rover's parts coming off and going back on remake the same articulation: a wheel off, FIX CHASSIS, and a new arm, with the arm bent.</summary>
    IEnumerator BentWheel(Vector3 at)
    {
        var rover = SpawnRover(at, out var body); var payload = rover.GetComponent<RoverPayload>(); payload.Apply(RoverPayload.Configuration.Arm);
        Configure(payload.Arm); var a = payload.Arm.GetComponent<ArmController>(); var br = payload.Arm; var cb = rover.GetComponent<ChassisBreakage>();
        yield return Steps(1.5f);
        float[] pose = { 20, -57, 80, 15, 25, 40 };
        for (int i = 0; i < ArmController.NUM_AXES; i++) P(a, i, pose[i]);
        yield return Steps(5f);
        for (int i = 0; i < ArmController.NUM_AXES; i++) V(a, i, 0);
        yield return Steps(1f);
        solver.Clear(); solverOk = true; Solver(body, "arm mounted");
        foreach (string what in new[] { "a wheel comes off the rover", "FIX CHASSIS" })
        {
            var r0 = Enumerable.Range(0, 6).Select(a.Reading).ToArray(); var lost0 = Enumerable.Range(0, 6).Select(i => a.Drive(i).lostSteps).ToArray();
            br.ResetPeaks(); float drift = 0;
            if (what == "FIX CHASSIS") cb.Repair(); else cb.Break(cb.joints.First(j => j.part == ChassisBreakage.Part.Wheel), "test");
            for (float t = 0; t < 2f; t += Time.fixedDeltaTime) { yield return new WaitForFixedUpdate(); for (int i = 0; i < 6; i++) drift = Mathf.Max(drift, Mathf.Abs((float)(a.Reading(i) - r0[i]))); }
            Solver(body, what);
            long lost = Enumerable.Range(0, 6).Sum(i => a.Drive(i).lostSteps - lost0[i]);
            // (FIX CHASSIS drops the rover 5 cm onto its wheels: a motor may slip a pole or two, 4 steps each)
            Check(!br.AnyBroken && drift < 2f && lost <= (what == "FIX CHASSIS" ? 8 : 0) && body.up.y > 0.9f, $"bent, {what}: the arm holds its pose (within {drift:0.00} deg, {lost} steps lost, highest load {br.links.Max(l => l.peak) * 100:0} %)" + (br.AnyBroken ? " BROKE: " + string.Join(", ", br.links.Where(l => l.broken).Select(l => l.name + " " + l.brokeBecause)) : ""));
        }
        // FIX ARM and no arm: the rover's own joints and its wheels' angles stay
        foreach (string what in new[] { "FIX ARM", "the arm taken off" })
        {
            var mine = rover.GetComponentsInChildren<ArticulationBody>().Where(b => b.GetComponentInParent<ArmBreakage>() == null && b.dofCount == 1).ToArray(); var q0 = mine.Select(Q).ToArray();
            if (what == "FIX ARM") payload.Arm.Repair(); else payload.Apply(RoverPayload.Configuration.None);
            yield return new WaitForFixedUpdate();
            float off = mine.Select((b, i) => Mathf.Abs(Q(b) - q0[i]) * Mathf.Rad2Deg).Max();
            Check(off < 0.5f, $"bent, {what}: the rover's joints stay where they were ({off:0.00} deg off; the furthest turned {q0.Max(Mathf.Abs) * Mathf.Rad2Deg:0} deg)");
            yield return Steps(0.5f);
            Solver(body, what);
        }
        payload.Apply(RoverPayload.Configuration.Arm); yield return Steps(1f); Solver(body, "mounted again");
        payload.Arm.Break(payload.Arm.links.First(l => l.name == "link_5")); yield return Steps(0.5f); Solver(body, "wrist broken off");
        Check(solverOk || Arg("--arm-test-solver") != null, "bent: the rover keeps its solver iterations: " + string.Join(", ", solver));
        rover.SetActive(false); Destroy(rover);
        yield return Steps(0.2f);
    }

    // The rover's solver iterations must outlast whatever puts links in or takes them out.
    readonly List<string> solver = new List<string>(); bool solverOk = true;
    void Solver(Transform body, string when)
    {
        var r = body.GetComponent<ArticulationBody>(); var want = body.GetComponentInParent<RobotPhysicsSetup>();
        solver.Add($"{when} {r.solverIterations}/{r.solverVelocityIterations}");
        if (r.solverIterations < (want != null ? want.solverIterations : 30) || r.solverVelocityIterations < (want != null ? want.solverVelocityIterations : 20)) solverOk = false;
    }

    // --arm-test-solver 6,1: hold the rover's solver iterations there (comparisons)
    void ForceSolver(GameObject rover, Transform body)
    {
        var f = Arg("--arm-test-solver")?.Split(','); if (f == null) return;
        var t = rover.AddComponent<PhysicsStepTimer>(); t.root = body.GetComponent<ArticulationBody>(); t.Force = new Vector2Int(int.Parse(f[0]), int.Parse(f[1]));
    }

    /// <summary>Only when named: PhysX time per step of the rover with the arm at different solver iterations, standing and driving, in turns.</summary>
    IEnumerator SolverTime()
    {
        var rover = SpawnRover(Origin + new Vector3(0, 0.45f, -40), out var body); var mc = rover.GetComponent<MotorController>(); var payload = rover.GetComponent<RoverPayload>();
        Log($"== solvertime: {roverPrefab.name} with the arm, PhysX ms per step (median of blocks in turns)");
        foreach (bool arm in new[] { true, false })
        {
            payload.Apply(arm ? RoverPayload.Configuration.Arm : RoverPayload.Configuration.None);
            yield return Steps(2f);
            var t = rover.AddComponent<PhysicsStepTimer>(); t.root = body.GetComponent<ArticulationBody>();
            var sets = new[] { new Vector2Int(1, 1), new Vector2Int(6, 1), new Vector2Int(30, 20), new Vector2Int(255, 255) };
            foreach (float v in new[] { 0f, 0.5f })
            {
                var all = sets.ToDictionary(s => s, s => new List<float>()); var read = sets.ToDictionary(s => s, s => "");
                for (int k = 0; k < 24; k++)
                {
                    t.Force = sets[k % 4]; yield return Steps(0.1f); t.ms.Clear();
                    for (int i = 0; i < 200; i++) { mc.CmdVelCallback(Twist(k % 8 < 4 ? v : -v)); yield return new WaitForFixedUpdate(); }
                    all[t.Force].AddRange(t.ms); read[t.Force] = $"{t.root.solverIterations}/{t.root.solverVelocityIterations}";
                }
                Log($"  {(arm ? "with" : "without")} arm, {(v == 0 ? "standing" : "driving 0.5 m/s")}: " + string.Join(", ", sets.Select(s => $"{s.x}/{s.y} (reads {read[s]}) {PhysicsStepTimer.Median(all[s]):0.000} ms")));
            }
            mc.CmdVelCallback(Twist(0)); yield return Steps(0.5f);
            if (arm)
            {
                // does it change how the arm holds? 60 N on the hand for half a second each, the best first (at 1 / 1 it is torn out of its pose)
                var hand = payload.Arm.links.First(l => l.name == "ee_base_link").body;
                foreach (var s in sets.Reverse())
                {
                    t.Force = s; yield return Steps(0.5f); Vector3 p0 = hand.worldCenterOfMass - body.position; float most = 0;
                    for (int i = 0; i < 100; i++) { hand.AddForce(new Vector3(0, 60, 0)); yield return new WaitForFixedUpdate(); most = Mathf.Max(most, (hand.worldCenterOfMass - body.position - p0).magnitude); }
                    Log($"  60 N up on the hand at {s.x}/{s.y}: {most * 1000:0.0000} mm");
                    yield return Steps(0.5f);
                }
            }
            Destroy(t);
        }
        rover.SetActive(false); Destroy(rover);
        yield return Steps(0.2f);
    }

    static float Q(ArticulationBody b) => b != null && b.jointPosition.dofCount > 0 ? b.jointPosition[0] : 0;
    static float Qd(ArticulationBody b) => b != null && b.jointVelocity.dofCount > 0 ? b.jointVelocity[0] : 0;

    IEnumerator BentCase(string what, Vector3 at, bool mounted, string part, bool turning)
    {
        GameObject rover = null; Transform body = null; MotorController mc = null; ArmController a;
        if (mounted)
        {
            rover = SpawnRover(at, out body); mc = rover.GetComponent<MotorController>();
            var payload = rover.GetComponent<RoverPayload>(); payload.Apply(RoverPayload.Configuration.Arm);
            Configure(payload.Arm); a = payload.Arm.GetComponent<ArmController>();
        }
        else a = StandaloneArm(at);
        var br = a.GetComponent<ArmBreakage>();
        yield return Steps(1.5f);
        // shoulder 57, elbow 80 deg (about the pose the gripper works on the ground in; the elbow's stop is at 85.9), forearm, wrist and wrist roll turned too
        float[] pose = { 20, -57, 80, 15, 25, 40 };
        for (int i = 0; i < ArmController.NUM_AXES; i++) P(a, i, pose[i]);
        yield return Steps(5f);
        for (int i = 0; i < ArmController.NUM_AXES; i++) V(a, i, 0);
        yield return Steps(1f);
        Log($"{what}: {Axes(a)}");
        bool posed = Math.Abs(a.Reading(1) + 57) < 2 && Math.Abs(a.Reading(2) - 80) < 2 && !br.AnyBroken;
        if (!posed) Check(false, $"bent, {what}: the arm didn't get into the pose: {Loads(br)}");
        IEnumerator Run_(float s) { for (float t = 0; t < s; t += Time.fixedDeltaTime) { if (mounted) mc.CmdVelCallback(Twist(0.7)); yield return new WaitForFixedUpdate(); } }
        if (turning) V(a, 2, -20);
        yield return Run_(mounted ? 2f : 1f);

        var bodies = (mounted ? rover : a.gameObject).GetComponentsInChildren<ArticulationBody>();
        var broken = br.links.First(l => l.name == part); var gone = broken.body.GetComponentsInChildren<ArticulationBody>();
        var q0 = bodies.ToDictionary(b => b, Q); var v0 = bodies.ToDictionary(b => b, Qd);
        var p0 = bodies.ToDictionary(b => b, b => (b.transform.position, b.transform.rotation, b.worldCenterOfMass, b.velocity));
        var anchors = bodies.ToDictionary(b => b, b => (b.parentAnchorPosition, b.parentAnchorRotation));
        var lost0 = Enumerable.Range(0, 7).Select(i => a.Drive(i).lostSteps).ToArray(); var r0 = Enumerable.Range(0, 7).Select(a.Reading).ToArray();
        br.ResetPeaks();
        br.Break(broken);
        // right after it, and one step later
        float Jump(ArticulationBody b) => Mathf.Abs(Q(b) - q0[b]) * (b.jointType == ArticulationJointType.PrismaticJoint ? 1 : Mathf.Rad2Deg);
        string Worst(Func<ArticulationBody, float> f, IEnumerable<ArticulationBody> of) { var w = of.OrderByDescending(f).First(); return $"{f(w):0.000} ({w.name})"; }
        var rest = bodies.Where(b => !gone.Contains(b)).ToArray();
        float Off(ArticulationBody b) => (b.worldCenterOfMass - p0[b].worldCenterOfMass).magnitude * 1000;
        Log($"  right after: joint positions off by {Worst(Jump, rest)}, speeds by {Worst(b => Mathf.Abs(Qd(b) - v0[b]), rest)} rad/s, places by {Worst(Off, rest)} mm; the piece: places {Worst(Off, gone)} mm" +
            (gone.Length > 1 ? $", joints {Worst(Jump, gone.Skip(1))}" : ""));
        float AnchorOff(ArticulationBody b) => (b.parentAnchorPosition - anchors[b].parentAnchorPosition).magnitude * 1000 + Quaternion.Angle(b.parentAnchorRotation, anchors[b].parentAnchorRotation);
        Log($"  anchors changed by (mm + deg) {Worst(AnchorOff, rest)}" + (gone.Length > 1 ? $", in the piece {Worst(AnchorOff, gone.Skip(1))}" : "") + $", its root's own {AnchorOff(gone[0]):0.0}");
        yield return Run_(Time.fixedDeltaTime * 0.5f);
        float dv = rest.Max(b => (b.velocity - p0[b].velocity).magnitude), moved = rest.Max(b => ((b.worldCenterOfMass - p0[b].worldCenterOfMass) - p0[b].velocity * Time.fixedDeltaTime).magnitude) * 1000;
        float wheelDv = mounted ? rover.GetComponentsInChildren<DriveWheel>().Max(w => Mathf.Abs(Qd(w.GetComponent<ArticulationBody>()) - v0[w.GetComponent<ArticulationBody>()])) : 0;
        float pieceOff = gone.Max(b => ((b.worldCenterOfMass - p0[b].worldCenterOfMass) - p0[b].velocity * Time.fixedDeltaTime).magnitude) * 1000;
        // (a turning wheel goes on by its speed)
        float chassisOff = mounted ? rest.Where(b => b.GetComponentInParent<ArmBreakage>() == null).Max(b => Mathf.Abs(Q(b) - q0[b] - v0[b] * Time.fixedDeltaTime) * Mathf.Rad2Deg) : 0;
        Log($"  one step later: joints off by {Worst(Jump, rest)}, places by {moved:0.00} mm (beyond what they moved at), speeds by {dv:0.000} m/s" + (mounted ? $", wheels {wheelDv:0.00} rad/s, rover joints {chassisOff:0.00}" : "") + $", the piece {pieceOff:0.00} mm");
        float drift = 0; bool[] mine = Enumerable.Range(0, 6).Select(i => !gone.Contains(a.Joint(i)) && !(turning && i == 2)).ToArray();
        for (float t = 0; t < 2f; t += Time.fixedDeltaTime)
        {
            yield return Run_(Time.fixedDeltaTime * 0.5f);
            for (int i = 0; i < 6; i++) if (mine[i]) drift = Mathf.Max(drift, Mathf.Abs((float)(a.Reading(i) - r0[i])));
        }
        long lost = Enumerable.Range(0, 6).Where(i => !gone.Contains(a.Joint(i))).Sum(i => a.Drive(i).lostSteps - lost0[i]);
        var others = br.links.Where(l => l.broken && l.name != part).Select(l => $"{ArmBreakage.NiceName(l.name)} ({l.brokeBecause})").ToArray();
        double turned = a.Reading(2) - r0[2];
        Log($"  2 s later: {Axes(a)}; {Loads(br)}");
        Check(others.Length == 0, $"bent, {what}: only that part came off" + (others.Length > 0 ? ", but so did " + string.Join(", ", others) : "") + $" (highest load after it {br.links.Where(l => !l.broken).Select(l => l.peak).DefaultIfEmpty(0).Max() * 100:0} %)");
        Check(drift < 1f && lost == 0, $"bent, {what}: the joints stay where they were (within {drift:0.00} deg), {lost} steps lost");
        Check(moved < 1f && dv < 0.1f && pieceOff < 1f, $"bent, {what}: no jump in the next step ({moved:0.00} mm, {dv:0.000} m/s; the piece {pieceOff:0.00} mm)");
        if (turning) Check(Math.Abs(turned + 40) < 3, $"bent, {what}: the elbow kept turning ({turned:0.0} deg in 2 s at -20 deg/s)");
        if (mounted) Check(chassisOff < 0.5f && wheelDv < 0.3f && body.up.y > 0.97f, $"bent, {what}: the rover's joints keep their positions ({chassisOff:0.00} deg off) and the wheels their speed ({wheelDv:0.00} rad/s off)");
        if (mounted) { rover.SetActive(false); Destroy(rover); } else Kill(a);
        yield return Steps(0.2f);
    }

    GameObject SpawnRover(Vector3 at, out Transform body)
    {
        var staging = new GameObject("staging"); staging.SetActive(false);
        var rover = Instantiate(roverPrefab, staging.transform);
        rover.name = "test rover";
        body = RoverSwap.Body(rover);
        rover.transform.rotation = Quaternion.Inverse(Quaternion.Euler(0, body.eulerAngles.y, 0)) * rover.transform.rotation;
        rover.transform.position += at - body.position;
        rover.transform.SetParent(null, true);
        rover.SetActive(true);
        Destroy(staging);
        body = RoverSwap.Body(rover);
        ForceSolver(rover, body);
        return rover;
    }

    IEnumerator SwapWhileDriving()
    {
        Log("== swapdrive: change configuration and FIX ARM while driving at 1 m/s");
        var rover = SpawnRover(Origin + new Vector3(20, 0.45f, -40), out var body);
        var payload = rover.GetComponent<RoverPayload>();
        var mc = rover.GetComponent<MotorController>();
        payload.Apply(RoverPayload.Configuration.Arm);
        yield return Steps(2.5f);
        Vector3 p0 = body.position;
        float minUp = 1;
        for (int k = 0; k < 4; k++)
        {
            for (float t = 0; t < 1.5f; t += Time.fixedDeltaTime)
            {
                mc.CmdVelCallback(Twist(1.0));
                yield return new WaitForFixedUpdate();
                minUp = Mathf.Min(minUp, body.up.y);
            }
            if (k == 0) payload.Apply(RoverPayload.Configuration.None);
            if (k == 1) payload.Apply(RoverPayload.Configuration.Arm);
            if (k == 2) { payload.Arm.Break(payload.Arm.links.First(l => l.name == "link_2")); payload.Arm.Repair(); }
            Log($"  after step {k}: {Pose(rover, body)} wheels " + string.Join(", ", rover.GetComponentsInChildren<DriveWheel>().Select(w => $"{w.TargetSpeed:0.0}/{w.SetpointSpeed:0.0}/{w.Speed:0.0}")) + $" t {Time.time:0.0}");
        }
        mc.CmdVelCallback(Twist(0));
        float d = Vector3.Distance(p0, body.position);
        Check(minUp > 0.97f && d > 4.5f && payload.Arm != null && !payload.Arm.AnyBroken,
              $"swapdrive: rover stays upright (min up.y {minUp:0.000}) and keeps going ({d:0.0} m in 6 s at 1 m/s) through NONE / ARM / FIX ARM");
        rover.SetActive(false);
        Destroy(rover);
    }

    IEnumerator Rover()
    {
        Log($"== rover: {roverPrefab.name} with the arm mounted");
        var staging = new GameObject("staging"); staging.SetActive(false);
        var rover = Instantiate(roverPrefab, staging.transform);
        rover.name = "test rover";
        var body = RoverSwap.Body(rover);
        rover.transform.rotation = Quaternion.identity * Quaternion.Inverse(Quaternion.Euler(0, body.eulerAngles.y, 0)) * rover.transform.rotation;
        rover.transform.position += Origin + new Vector3(0, 0.45f, -40) - body.position;
        rover.transform.SetParent(null, true);
        rover.SetActive(true);
        Destroy(staging);
        body = RoverSwap.Body(rover);
        ForceSolver(rover, body);
        var payload = rover.GetComponent<RoverPayload>();
        var mc = rover.GetComponent<MotorController>();
        yield return Steps(2f);
        Log("before mount: " + Pose(rover, body));

        var sw = System.Diagnostics.Stopwatch.StartNew();
        payload.Apply(RoverPayload.Configuration.Arm);
        Log($"mounting the arm took {sw.ElapsedMilliseconds} ms");
        for (int i = 0; i < 4; i++) { float t0 = Time.realtimeSinceStartup; yield return new WaitForFixedUpdate(); Log($"  step {i}: {(Time.realtimeSinceStartup - t0) * 1000:0} ms real"); }
        Log("after mount: " + Pose(rover, body));
        var br = payload.Arm;
        Configure(br);
        var a = br.GetComponent<ArmController>();
        yield return Steps(3f);
        float massTotal = rover.GetComponentsInChildren<ArticulationBody>().Sum(b => b.mass);
        Log($"mounted: rover + arm {massTotal:0.0} kg; {Axes(a)}");
        Log(Loads(br));
        Check(!br.AnyBroken && Math.Abs(a.Reading(1)) < 1.5, $"rover: arm holds on the rover (shoulder {a.Reading(1):0.00}°)");

        // Drive over 4 cm bumps at 1 m/s.
        bool ramps = Environment.GetCommandLineArgs().Contains("--arm-test-ramps");
        var bumps = new List<GameObject>();
        for (int i = 0; i < 4; i++)
        {
            var bump = GameObject.CreatePrimitive(PrimitiveType.Cube);
            bumps.Add(bump);
            bump.name = "bump";
            if (ramps)
            {
                // 4 cm high, 30 cm long hump: a cube rotated about the rover's lateral axis, mostly buried.
                bump.transform.localScale = new Vector3(3, 0.2f, 0.2f);
                bump.transform.rotation = Quaternion.LookRotation(body.forward) * Quaternion.Euler(45, 0, 0);
                bump.transform.position = body.position + body.forward * (2.5f + 1.7f * i) + Vector3.up * (0.04f - 0.1414f - (body.position.y - Origin.y));
            }
            else
            {
                bump.transform.localScale = new Vector3(3, 0.04f, 0.15f);
                bump.transform.position = body.position + body.forward * (2.5f + 1.7f * i) + Vector3.up * (0.02f - (body.position.y - Origin.y));
            }
        }
        Vector3 p0 = body.position;
        br.ResetPeaks();
        bool savedBreakable = br.breakable;
        br.breakable = Environment.GetCommandLineArgs().Contains("--arm-test-trace") ? false : savedBreakable;
        var fore = br.links.First(l => l.name == "link_4");
        var trace = new List<string>();
        Vector3 bp1 = body.position, bp2 = body.position; float bestLoad = 0; int bestIdx = 0;
        var chassisAb = body.GetComponent<ArticulationBody>();
        for (float t = 0; t < 8f; t += Time.fixedDeltaTime)
        {
            mc.CmdVelCallback(Twist(1.0));
            yield return new WaitForFixedUpdate();
            Vector3 bp = chassisAb.worldCenterOfMass;
            Vector3 acc = (bp - 2 * bp1 + bp2) / (Time.fixedDeltaTime * Time.fixedDeltaTime);
            bp2 = bp1; bp1 = bp;
            if (fore.load > bestLoad) { bestLoad = fore.load; bestIdx = trace.Count; }
            trace.Add($"t {t:0.000} chassis acc {acc.ToString("F0")} fore {fore.force:0}N {fore.moment:0.0}Nm | " +
                      string.Join(" ", Enumerable.Range(0, 6).Select(i => $"{a.Reading(i):0.00}/{a.Drive(i).torque:0.0}")));
        }
        br.breakable = savedBreakable;
        if (Environment.GetCommandLineArgs().Contains("--arm-test-trace"))
            for (int i = Mathf.Max(0, bestIdx - 60); i < Mathf.Min(trace.Count, bestIdx + 20); i++) Log("  trace " + trace[i]);
        mc.CmdVelCallback(Twist(0));
        yield return Steps(1f);
        Log($"drove {Vector3.Distance(p0, body.position):0.0} m over bumps: " + Loads(br) + $"; rover up.y {body.up.y:0.00}");
        Log("  " + Axes(a));
        Log("  PEAKS bumps: " + Peaks(br));
        Check(!br.AnyBroken, $"rover: 1 m/s over 4 cm bumps breaks nothing (worst {br.links.Max(l => l.peak) * 100:0}% of a limit)");
        br.ResetPeaks();
        foreach (var bmp in bumps) Destroy(bmp);   // so the rover isn't left sitting on one

        // Break it on purpose, FIX ARM, then none -> arm, then drive: the rover still works.
        br.Break(br.links.First(l => l.name == "link_3"));
        yield return Steps(1f);
        Check(br.AnyBroken && !a.Powered(4), "rover: a broken elbow leaves the forearm unpowered");
        br = br.Repair();
        yield return Steps(2f);
        Check(!br.AnyBroken && Math.Abs(br.GetComponent<ArmController>().Reading(1)) < 1.5, "rover: FIX ARM on the rover");
        payload.Apply(RoverPayload.Configuration.None);
        yield return Steps(0.5f);
        Log("after NONE: " + Pose(rover, body));
        Check(payload.Arm == null && rover.GetComponentsInChildren<ArmController>().Length == 0, "rover: configuration NONE removes the arm");
        payload.Apply(RoverPayload.Configuration.Arm);
        yield return new WaitForFixedUpdate();
        Log("right after ARM: " + Pose(rover, body));
        yield return Steps(2f);
        Log("after ARM: " + Pose(rover, body));
        p0 = body.position;
        for (float t = 0; t < 3f; t += Time.fixedDeltaTime)
        {
            mc.CmdVelCallback(Twist(-0.5));
            yield return new WaitForFixedUpdate();
        }
        mc.CmdVelCallback(Twist(0));
        float d = Vector3.Distance(p0, body.position);
        Log($"re-mounted drive: rover up.y {body.up.y:0.00}, wheels: " + string.Join(", ", rover.GetComponentsInChildren<DriveWheel>().Select(w => $"{w.name.Replace("_wheel_link", "")} {w.Speed:0.0} rad/s")));
        Check(d > 1.0f && payload.Arm != null && !payload.Arm.AnyBroken, $"rover: arm re-mounted, rover still drives ({d:0.00} m in 3 s at 0.5 m/s)");
        Check(!payload.Apply(RoverPayload.Configuration.RoverLab), "rover: ROVER LAB is refused (not modelled yet)");

        // Last: into a wall fast with the arm sticking out in front. Informational: steppers skip and the arm folds
        // back, so whether something breaks depends on how it hits.
        br = payload.Arm;
        float wallSpeed = float.TryParse(Arg("--arm-test-wall-speed"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var ws) ? ws : 3f;
        br.ResetPeaks();
        var wall = GameObject.CreatePrimitive(PrimitiveType.Cube);
        wall.name = "wall";
        wall.transform.localScale = new Vector3(6, 2, 0.5f);
        wall.transform.rotation = Quaternion.LookRotation(body.forward);
        wall.transform.position = body.position + body.forward * 6f + Vector3.up * (1 - (body.position.y - Origin.y));
        for (float t = 0; t < 4f; t += Time.fixedDeltaTime)
        {
            mc.CmdVelCallback(Twist(wallSpeed));
            yield return new WaitForFixedUpdate();
        }
        mc.CmdVelCallback(Twist(0));
        yield return Steps(1f);
        Log($"wall at {wallSpeed} m/s: " + (br.AnyBroken ? "BROKE " + string.Join(", ", br.links.Where(l => l.broken).Select(l => ArmBreakage.NiceName(l.name) + " (" + l.brokeBecause + ")")) : "nothing broke") + "; PEAKS " + Peaks(br));
        Destroy(wall);
        rover.SetActive(false);   // MotorController finds wheels by name: the next rover must not see these
        Destroy(rover);
    }
}
