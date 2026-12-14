using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEngine;

/// <summary>
/// <c>--servicing-test &lt;dir&gt;</c> (with <c>--world Warehouse</c>, or <c>--world UrcAutonomySite --task servicing</c>; -nographics skips
/// the pictures). Does the new Equipment Servicing tasks (URC 2027 1.d.ii) the way an arm would: a <see cref="GripRig"/>, two
/// finger pads with the arm's squeeze and friction on a springy, force-limited wrist, closes on each prop and moves. Nothing else
/// touches the props: no forces, joints or poses are set on them, so every pull goes through the pads' friction.
///   1. drawer: pads without friction pull the bar: it must stay shut (the control); then with friction: open;
///   2. sample tube: out of the rack, into the cache; 3. lid: shut by its handle; 4. lock: wing turned a quarter;
///   5. cache: carried by its handle into the drawer's nest, a few mm off; 6. drawer pushed shut;
///   7. panel: pulled while latched (must hold), latch turned, door swung open;
///   8. hose: coupler picked off the ground, pushed onto the fuel inlet 1.5 mm off, let go (must stay), pulled off again;
///   9. the rules' heaviest cache (under 5 kg) lifted; a cache lifted with frictionless pads (must stay: the control);
///  10. the controls by contact: the valve, the selector and the L-handle gripped and turned, a button pushed, a guarded switch's
///      cover flipped up and its toggle pushed.
/// Logs [ServicingTest] lines with the peak wrist force and torque each job took; exit code 1 if a check fails.
/// <c>--servicing-only drawer,hose</c> runs some parts (drawer, cache = 1-6, panel, hose, lift, controls; sweep = how far off the
/// coupler still goes on, only when named; photo = pictures from the cameras of the two photos the lander was measured on); <c>--servicing-trace</c> logs the insertions step by step.
/// </summary>
[DefaultExecutionOrder(-30)]
public partial class ServicingTestRunner : MonoBehaviour
{
    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static string F(float v) => v.ToString("0.##", CultureInfo.InvariantCulture);
    static string Mm(float m) => (m * 1000).ToString("0.0", CultureInfo.InvariantCulture) + " mm";

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (Arg("--servicing-test") == null) return;
        TitleScreen.DeferIfTitle(() => new GameObject("Servicing Test Runner").AddComponent<ServicingTestRunner>());
    }

    readonly List<string> failures = new List<string>();
    string dir; string[] only; Camera cam; int shots;
    Vector3 open;
    LanderDrawer drawer; LatchedPanel panel; FuelInlet inlet; FuelHose hose; CacheContainer cache; SampleTube tube;
    PadRig rig;

    void Check(bool ok, string what)
    {
        Debug.Log($"[ServicingTest] {(ok ? "ok  " : "FAIL")} {what}");
        if (rig is ArmRig a && a.Touched != "") Debug.Log($"[ServicingTest]        touched: {a.Touched}");
        if (!ok) failures.Add(what);
    }
    /// <summary><c>--servicing-trace</c>: a line every 0.1 s while the current rig moves.</summary>
    void Trace(string what, Func<string> line)
    {
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "--servicing-trace") < 0) return;
        int n = 0, every = int.TryParse(Arg("--servicing-trace"), out int e) ? e : 20;
        rig.OnStep = () => { if (n++ % every == 0) Debug.Log($"[ServicingTest]      . {what} {line()} | squeeze {F(rig.Squeeze)}, wrist {F((rig.TargetPos - rig.PalmPos).magnitude * 1000)} mm {V((rig.TargetPos - rig.PalmPos) * 1000)}, {F(Quaternion.Angle(rig.TargetRot, rig.PalmRot))} deg"); };
    }
    static string V(Vector3 v) => $"({F(v.x)}, {F(v.y)}, {F(v.z)})";
    static void Info(string s) => Debug.Log("[ServicingTest]      " + s);
    bool Do(string part) => only == null || only.Contains(part);
    string Load => $"wrist {F(rig.PeakForce)} N, {F(rig.PeakTorque)} N m" + (rig is ArmRig a && (a.PlanOff > 0.001f || a.PlanTurn > 0.01f) ? $" (ARM AT ITS STOPS: plan off by {Mm(a.PlanOff)}, {F(a.PlanTurn * Mathf.Rad2Deg)} deg)" : "");

    IEnumerator Start()
    {
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;
        dir = Arg("--servicing-test"); Directory.CreateDirectory(dir);
        only = Arg("--servicing-only")?.Split(',');
        withArm = Arg("--servicing-rig") == "arm";
        if (float.TryParse(Arg("--pad-mu"), NumberStyles.Float, CultureInfo.InvariantCulture, out float mu)) ArmRig.PadMu = mu;
        if (int.TryParse(Arg("--rig-piter"), out int pi)) ArmRig.PosIterations = pi;
        if (int.TryParse(Arg("--rig-viter"), out int vi)) ArmRig.VelIterations = vi;
        if (float.TryParse(Arg("--arm-strength"), NumberStyles.Float, CultureInfo.InvariantCulture, out float k)) ArmRig.Strength = k;
        for (int i = 0; i < 400; i++) yield return new WaitForFixedUpdate();
        hose = FindObjectOfType<FuelHose>(); cache = FindObjectOfType<CacheContainer>(); tube = FindObjectOfType<SampleTube>();
        // the lander of this course (the URC site may have another by the C2): the one nearest the hose
        Vector3 near = hose != null ? hose.transform.position : Vector3.zero;
        T Nearest<T>() where T : Component => FindObjectsOfType<T>().OrderBy(x => (x.transform.position - near).sqrMagnitude).FirstOrDefault();
        drawer = Nearest<LanderDrawer>(); panel = Nearest<LatchedPanel>(); inlet = Nearest<FuelInlet>();
        if (drawer == null || panel == null || inlet == null || hose == null || cache == null || tube == null)
        { Debug.LogError("[ServicingTest] props missing in this world"); Application.Quit(1); yield break; }

        if (withArm) yield return ArmRig.Measure();
        open = cache.transform.position;
        Rest();
        var body = drawer.GetComponentInParent<LanderRos>().transform;
        yield return Shot("start_lander", body, new Vector3(0.5f, 1.25f, -2.9f), new Vector3(0, 0.85f, 0.4f));
        yield return Shot("start_front", body, new Vector3(0, 0.95f, -1.25f), new Vector3(0, 0.88f, 0));
        yield return Shot("start_controls", panel.transform, new Vector3(0.15f, 0.2f, -1.1f), new Vector3(0, 0.15f, 0));
        yield return Shot("start_drawer", drawer.transform, new Vector3(-0.2f, 0.3f, -1.3f), new Vector3(0, 0.2f, 0));
        yield return Shot("start_station", cache.transform, new Vector3(-0.35f, 0.4f, -0.55f), new Vector3(-0.15f, 0.06f, 0));
        yield return Shot("start_hose", body, new Vector3(0.9f, 1.8f, -3.4f), new Vector3(-0.9f, 0.1f, -0.6f));

        if (Do("drawer") || Do("cache")) yield return Drawer();
        if (Do("photo")) yield return Photos(body);
        if (Do("cache")) yield return Cache();
        if (Do("panel")) yield return Panel();
        if (Do("hose")) yield return Hose();
        if (only != null && Do("sweep")) yield return Sweep();
        if (only != null && Do("friction")) yield return FrictionProbe();
        if (withArm && SoilWorld.Instance != null && Do("soil")) yield return SoilWorld.Instance.Active ? Soil() : SoilOff();
        if (withArm && only != null && Do("soildrag") && SoilWorld.Instance != null && SoilWorld.Instance.Active) yield return SoilDrag();
        if (withArm && only != null && Do("soilgrip") && SoilWorld.Instance != null && SoilWorld.Instance.Active) yield return SoilGrip();
        if (only != null && Do("soilrest") && SoilWorld.Instance != null && SoilWorld.Instance.Active) yield return SoilRest();
        if (withArm && only != null && Do("soilpick") && SoilWorld.Instance != null && SoilWorld.Instance.Active) yield return SoilPick();
        if (Do("lift")) yield return Lifts();
        if (Do("controls")) yield return Controls();

        foreach (var f in failures) Debug.LogError("[ServicingTest] FAIL " + f);
        Info($"{F(Time.fixedTime)} s of simulation in {F(Time.realtimeSinceStartup)} s");
        Debug.Log($"[ServicingTest] done: {(failures.Count == 0 ? "PASS" : failures.Count + " FAILED")} ({dir})");
        Application.Quit(failures.Count == 0 ? 0 : 1);
    }

    /// <summary>Two seconds after loading: is everything lying still, and asleep?</summary>
    void Rest()
    {
        var link = hose.Links;
        float v = link.Max(b => b.velocity.magnitude);
        Info($"tube {F(tube.Body.mass * 1000)} g, cache {F(cache.Mass)} kg, drawer {F(drawer.Part.mass)} kg, door {F(panel.Door.mass)} kg, hose {link.Count} links {F(link.Sum(b => b.mass))} kg, coupler {F(hose.Coupler.mass)} kg");
        Check(v < 0.05f && hose.Coupler.velocity.magnitude < 0.05f, $"the hose lies still after 2 s (fastest link {F(v * 1000)} mm/s, {link.Count(b => b.IsSleeping())}/{link.Count} asleep)");
        Check(drawer.ControlState == "closed" && panel.ControlState == "latched" && inlet.ControlState == "free" && cache.ControlState == "open", $"start: drawer {drawer.ControlState}, panel {panel.ControlState}, inlet {inlet.ControlState}, cache {cache.ControlState}");
        Check(Vector3.Angle(tube.transform.up, Vector3.up) < 12f, $"the tube stands in its rack ({F(Vector3.Angle(tube.transform.up, Vector3.up))} deg off upright)");
    }

    /// <param name="side">Where the arm's base goes, seen from the pads. Default: behind them, or away from the lander.</param>
    IEnumerator NewRig(Vector3 at, Quaternion rot, float gap, bool slippery = false, Vector3? side = null)
    {
        rig?.Destroy(); rig = null;
        yield return new WaitForFixedUpdate();
        if (!withArm) { rig = new GripRig(at, rot, gap, slippery); yield return rig.Wait(0.1f); yield break; }
        Vector3 s = side ?? Vector3.ProjectOnPlane(rot * Vector3.back, Vector3.up);
        if (s.magnitude < 0.3f)
        {
            s = Vector3.ProjectOnPlane(at - drawer.GetComponentInParent<LanderRos>().transform.position, Vector3.up);
        }
        float ground = Physics.Raycast(at + s.normalized * 0.6f + Vector3.up * 3, Vector3.down, out var h, 6, 1, QueryTriggerInteraction.Ignore) ? Mathf.Min(h.point.y, at.y) : 0;
        var a = new ArmRig(at, rot, gap, s, ground, slippery);
        rig = a;
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "--servicing-trace") >= 0) { Info(a.Selfcheck()); yield return a.Wait(0.02f); Info(a.Selfcheck()); }
        yield return a.Begin();
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "--servicing-trace") >= 0) Info(a.Selfcheck());
        Info($"arm: pads {Mm(a.Off)} from where they were sent, felt {F(a.Raw.magnitude)} N with nothing in them (taken as zero)");
    }
    bool withArm;
    /// <summary>How much further in the arm's grip frame goes for its fingertips to reach as deep as the stand-in's.</summary>
    float Deeper => GripRig.PadL / 2 - TipAhead;
    /// <summary>Handles that carry weight: the arm reaches 15 mm further over them, so they lie behind the 1 mm step of its
    /// gripping strips (which then keeps them from sliding out) and the strips stand 2 mm closer together.</summary>
    float Over => withArm ? 0.015f : 0;
    float Behind(float thick) => withArm ? thick - 0.002f : thick;
    float TipAhead => withArm ? ArmRig.TipAhead : GripRig.PadL / 2;
    /// <summary>Closed fingers for poking at a small thing on a panel, narrow side across: the stand-in's pads lie flat (24 mm high), the
    /// arm's stand on edge (two 8-11 mm tips across, 55 mm high). <c>half</c> = half their height.</summary>
    Quaternion Poke(Transform t, out float half)
    {
        half = withArm ? ArmRig.PadWide / 2 : GripRig.PadT;
        return withArm ? Quaternion.LookRotation(t.forward, t.up) : Quaternion.LookRotation(t.forward, t.right);
    }

    /// <summary>The pads must sit on the part, not in it: the gap between them against how thick it really is.</summary>
    void Held(string what, float thick, float within = 0.001f)
    {
        Check(Mathf.Abs(rig.Gap - thick) < within && rig.Squeeze > (withArm ? 25f : 30f), $"grip on {what}: pads {Mm(rig.Gap)} apart on {Mm(thick)}, {F(rig.Squeeze)} N a finger");
    }

    // ---- 1 ---------------------------------------------------------------------------------------------------------------
    IEnumerator Drawer()
    {
        Vector3 into = drawer.transform.forward, back = -into;
        var rot = Quaternion.LookRotation(into, drawer.transform.right);   // pads above and below the bar
        foreach (bool slippery in new[] { true, false })
        {
            Vector3 bar = drawer.PullPoint;
            yield return NewRig(bar + back * 0.08f, rot, 0.05f, slippery);
            yield return rig.MoveTo(bar, rot);
            yield return rig.Close();
            Held("the drawer bar", 0.014f);
            Vector3 p0 = rig.InPalm(drawer.PullPoint); float sq = rig.Squeeze;
            if (!slippery) yield return Shot("drawer_grip", drawer.transform, new Vector3(-0.35f, 0.15f, -0.45f), new Vector3(0, -0.04f, -0.05f));
            // (the arm swings a few mm sideways across its base yaw's play, and the pads creep along the bar with it)
            Trace("drawer", () => $"open {Mm(drawer.Open)}, bar in the pads {V((rig.InPalm(drawer.PullPoint) - p0) * 1000)}, by the body's own position {V((rig.InPalm(drawer.Part.position + drawer.Part.rotation * Quaternion.Inverse(drawer.Part.transform.rotation) * (drawer.PullPoint - drawer.Part.transform.position)) - p0) * 1000)}; transform behind its body {Mm((drawer.Part.position - drawer.Part.transform.position).magnitude)}; pads behind plan {V(Quaternion.Inverse(rig.PalmRot) * (rig.TargetPos - rig.PalmPos) * 1000)}, drawer sideways {Mm(Vector3.Dot(drawer.Part.position - drawer.transform.position, drawer.transform.right))}, feels {V(Quaternion.Inverse(rig.PalmRot) * ((rig as ArmRig)?.Force ?? default))}");
            yield return rig.MoveBy(back * (drawer.travel - 0.01f), 0.15f);
            float slip = (rig.InPalm(drawer.PullPoint) - p0).magnitude;
            if (slip > 0.002f) Info($"slipped {V((rig.InPalm(drawer.PullPoint) - p0) * 1000)} mm (along the closing, across the pads, along the fingers)");
            if (slippery) Check(drawer.Open < 0.003f, $"drawer: control, pads with no friction squeezing {F(sq)} N pull away: it stays shut ({Mm(drawer.Open)})");
            else
            {
                Check(drawer.Open > drawer.travel - 0.03f && drawer.ControlState == "open", $"drawer: gripped ({F(sq)} N a finger) and pulled: open {Mm(drawer.Open)}, {Load}");
                Check(slip < (withArm ? 0.008f : 0.004f), $"drawer: the bar slipped {Mm(slip)} in the pads");
                yield return Shot("drawer_open", drawer.transform, new Vector3(-0.6f, 0.55f, -0.75f), new Vector3(0, -0.02f, -0.15f));
            }
            yield return rig.OpenBy(0.015f);
            yield return rig.MoveBy(back * 0.10f, 0.3f);
        }
        float left = drawer.Open;
        yield return rig.Wait(0.5f);
        Check(Mathf.Abs(drawer.Open - left) < 0.002f, $"drawer: let go, it stays where it is ({Mm(drawer.Open)})");
        rig.Destroy();
    }

    // ---- 2 to 6 ------------------------------------------------------------------------------------------------------------
    IEnumerator Cache()
    {
        Transform c = cache.transform;
        // 2. the tube, pinched by its cap from above; the pads close along the cache's width
        var down = Quaternion.LookRotation(Vector3.down, c.forward);
        Vector3 g = tube.GripPoint;
        yield return NewRig(g + Vector3.up * 0.1f, down, 0.045f);
        yield return rig.MoveTo(g, down);
        yield return rig.Close();
        Held("the tube cap", SampleTube.CapRadius * 2);
        Vector3 p0 = rig.InPalm(tube.GripPoint);
        Trace("tube lift", () => $"in the pads {V((rig.InPalm(tube.GripPoint) - p0) * 1000)} tilt {F(Vector3.Angle(tube.transform.up, Vector3.up))} speed {F(tube.Body.velocity.magnitude * 1000)} mm/s spin {F(tube.Body.angularVelocity.magnitude)}, {(rig as ArmRig)?.Touching(tube.Body)}");
        yield return rig.MoveBy(Vector3.up * 0.16f);
        Check(tube.transform.position.y > c.position.y + 0.12f, $"tube: lifted out of the rack, {Load}");
        yield return Shot("tube_lift", c, new Vector3(-0.3f, 0.4f, -0.5f), new Vector3(-0.1f, 0.15f, 0));
        // along the cache's own axis: on uneven ground it stands a few degrees off upright
        var lean = Quaternion.FromToRotation(Vector3.up, c.up); var along = lean * down;
        Vector3 to = c.position + c.up * 0.008f + lean * (rig.TargetPos - tube.transform.position) + c.right * 0.003f;         // 3 mm off: the foam's lead-in has to take it
        yield return rig.MoveTo(to + c.up * Mathf.Max(0.12f, rig.TargetPos.y - to.y), along);
        Trace("tube", () => V(c.InverseTransformPoint(tube.transform.position) * 1000) + $" tilt {F(Vector3.Angle(tube.transform.up, c.up))}");
        yield return rig.MoveTo(to, along, 0.08f);
        yield return Shot("tube_in", c, new Vector3(-0.45f, 0.45f, -0.6f), new Vector3(0, 0.12f, 0));
        yield return rig.OpenBy(0.008f);
        float slip = (rig.InPalm(tube.GripPoint) - p0).magnitude;
        yield return rig.MoveBy(Vector3.up * 0.2f, 0.3f);
        Check(cache.Tube == tube, $"tube: 3 mm off the hole, in the cache ({cache.ControlState}); moved {Mm(slip)} in the pads by the end");

        // 3. the lid, gripped by its handle where it stands open, swung shut
        Quaternion lidRot = c.rotation * Quaternion.AngleAxis(cache.LidDeg, Vector3.right);
        var hr = Quaternion.LookRotation(lidRot * Vector3.down, lidRot * Vector3.right);
        Vector3 hp = cache.HandlePoint;
        if (withArm)
        {
            // an arm on a deck can't get behind and under the open lid to take its handle: closed fingers from above push it past
            // upright from behind, and it falls shut
            Vector3 behind = cache.HingePoint + c.forward * (0.073f + ArmRig.PadWide / 2) + Vector3.up * 0.100f;
            yield return NewRig(behind + Vector3.up * 0.08f, down, 0.002f, false, -c.forward);
            yield return rig.MoveTo(behind, down);
            yield return Shot("lid_push", c, new Vector3(-0.5f, 0.45f, 0.2f), new Vector3(0, 0.15f, 0.05f));
            // round the hinge with it until it goes over by itself, below ~55 deg (the handle's weight sits behind the lid). (Pushed straight along, its top edge rises into the fingers' step and jams there: 100 N down on
            // the back edge of a 1.26 kg box, which on soil levers it up)
            yield return rig.Swing(cache.HingePoint, c.right, -72f);
            string lidLoad = Load;
            yield return rig.Wait(0.5f);
            yield return rig.MoveBy(Vector3.up * 0.08f, 0.2f);
            Check(cache.LidDeg < 1.5f && cache.ControlState == "shut with tube", $"lid: pushed over from behind, it fell shut ({F(cache.LidDeg)} deg, {cache.ControlState}), {lidLoad}");
        }
        else
        {
            yield return NewRig(hp + lidRot * Vector3.up * 0.08f, hr, 0.05f);
            yield return rig.MoveTo(hp, hr);
            yield return rig.Close();
            Held("the lid handle", 0.025f);
            yield return rig.Swing(cache.HingePoint, c.right, -cache.LidDeg);
            Check(cache.LidDeg < 1.5f && cache.ControlState == "shut with tube", $"lid: swung shut by its handle ({F(cache.LidDeg)} deg, {cache.ControlState}), {Load}");
            yield return rig.OpenBy(0.012f);
            yield return rig.MoveBy(Vector3.up * 0.1f, 0.3f);
        }

        // 4. the lock's wing, from the front, turned a quarter clockwise
        var wr = Quaternion.LookRotation(c.forward, c.right);
        Vector3 wp = cache.WingPoint - c.forward * 0.012f;
        yield return NewRig(wp - c.forward * 0.06f, wr, 0.035f);
        yield return rig.MoveTo(wp, wr);
        yield return rig.Close();
        Held("the lock wing", 0.012f);
        yield return Shot("lock_grip", c, new Vector3(-0.25f, 0.22f, -0.35f), new Vector3(0, 0.08f, -0.05f));
        Trace("lock", () => $"wing {F(cache.LockDeg)} deg, cache {V(c.position * 1000)} tilt {F(Vector3.Angle(c.up, Vector3.up))} turned {F(c.eulerAngles.y)}, {(rig as ArmRig)?.State}");
        yield return rig.Swing(cache.WingPoint, c.forward, -92f);
        yield return Shot("lock_turned", c, new Vector3(-0.45f, 0.3f, -0.55f), new Vector3(0, 0.08f, -0.05f));
        yield return rig.OpenBy(0.010f);
        yield return rig.MoveBy(-c.forward * 0.1f, 0.3f);
        Check(cache.Locked && cache.ControlState == "locked with tube", $"lock: wing turned {F(cache.LockDeg)} deg ({cache.ControlState}), {Load}");

        // 5. carried by the handle into the drawer
        // square to the box, however it stands: gripped crooked it squares up in the pads on the way, and comes to the drawer as far off the other way
        var top = Quaternion.LookRotation(-c.up, c.right);
        hp = cache.HandlePoint;
        // the arm's base behind the cache as it will stand at the drawer
        yield return NewRig(hp + c.up * 0.08f, top, 0.05f, false, c.rotation * Quaternion.Inverse(drawer.NestRotation) * -drawer.transform.forward);
        yield return rig.MoveTo(hp - c.up * Over, top);
        yield return rig.Close();
        Held("the cache handle", Behind(0.025f));
        p0 = rig.InPalm(cache.HandlePoint);
        yield return rig.MoveBy(Vector3.up * 0.12f);
        Check(cache.Locked && cache.LidDeg < 1.5f, $"cache: {F(cache.Mass)} kg lifted by its handle, the lid holds, {Load}");
        yield return Shot("cache_lift", c, new Vector3(-0.5f, 0.35f, -0.6f), new Vector3(0, 0.1f, 0));
        Quaternion turn = drawer.NestRotation * Quaternion.Inverse(c.rotation);      // lengthwise
        Vector3 arm = turn * (rig.TargetPos - c.position);
        Quaternion tr = turn * rig.TargetRot;
        Vector3 floor = drawer.PocketFloor + drawer.transform.right * 0.004f - drawer.transform.forward * 0.004f;   // 5.7 mm off
        yield return rig.MoveTo(new Vector3(rig.TargetPos.x, floor.y + 0.28f + arm.y, rig.TargetPos.z), rig.TargetRot, 0.4f);
        Vector3 over2 = floor + Vector3.up * 0.28f + arm;
        // round the lander to its drawer's side (81 m on the URC site)
        Vector3 via = over2 - drawer.transform.forward * 0.9f;
        yield return rig.MoveTo(via, tr, Mathf.Max(0.4f, Vector3.Distance(rig.TargetPos, via) / 30f));
        yield return rig.MoveTo(over2, tr, 0.4f);
        yield return Shot("cache_over_drawer", drawer.transform, new Vector3(-0.7f, 0.6f, -0.9f), new Vector3(0, 0.1f, -0.15f));
        rig.ResetPeaks();
        Trace("cache", () => V((c.position - drawer.PocketFloor) * 1000) + $" tilt {F(Vector3.Angle(Vector3.up, c.up))} drawer {Mm(drawer.Open)}");
        yield return rig.MoveTo(floor + Vector3.up * 0.006f + arm, tr, 0.08f);
        float push = rig.PeakForce; slip = (rig.InPalm(cache.HandlePoint) - p0).magnitude;
        yield return rig.OpenBy(0.012f);
        yield return rig.MoveBy(Vector3.up * 0.25f, 0.3f);
        yield return rig.Wait(0.3f);
        Check(drawer.ControlState == "open with cache", $"cache: set down 5.7 mm off, the nest led it in ({drawer.ControlState}); {F(push)} N at the wrist (it weighs {F(cache.Mass * 9.81f)}), slipped {Mm(slip)} on the way");
        yield return Shot("cache_in_drawer", drawer.transform, new Vector3(-0.45f, 0.6f, -0.6f), new Vector3(0, 0, -0.18f));

        // 6. shut: closed fingers push on the front
        Vector3 into = drawer.transform.forward;
        var fr = Quaternion.LookRotation(into, drawer.transform.right);
        Vector3 at = drawer.transform.position - into * (drawer.Open + 0.012f + TipAhead + 0.01f) + drawer.transform.up * 0.04f;
        yield return NewRig(at - into * 0.05f, fr, 0.004f);
        yield return rig.MoveTo(at, fr);
        rig.ResetPeaks();
        yield return rig.MoveBy(into * (drawer.Open + 0.02f), 0.15f, () => drawer.Open < 0.0005f);
        yield return rig.MoveBy(-into * 0.1f, 0.3f);
        Check(drawer.ControlState == "closed with cache", $"drawer: pushed shut ({drawer.ControlState}, {Mm(drawer.Open)}), {Load}");
        Check(cache.ControlState == "locked with tube", $"the cache is still {cache.ControlState} inside");
        yield return Shot("drawer_shut", drawer.transform, new Vector3(-0.6f, 0.55f, -0.75f), Vector3.zero);
        rig.Destroy();
    }

    // ---- 7 ---------------------------------------------------------------------------------------------------------------
    IEnumerator Panel()
    {
        Transform t = panel.transform;
        var rot = Quaternion.LookRotation(t.forward, t.right);      // pads above and below the lever
        Vector3 g = panel.LeverMid - t.forward * 0.008f;
        yield return NewRig(g - t.forward * 0.07f, rot, 0.04f);
        yield return rig.MoveTo(g, rot);
        yield return rig.Close();
        Held("the panel's latch lever", 0.018f);
        yield return Shot("panel_grip", t, new Vector3(0.45f, 0.25f, -0.5f), new Vector3(0.1f, 0, -0.03f));
        // dragged along the door nothing may move (pulled outward the bar just swings); then the lever out, then the door
        yield return rig.MoveBy(t.right * 0.02f, 0.02f, () => rig.PeakForce > 35f);
        Check(panel.OpenDeg < 0.5f && panel.LatchDeg < 5f, $"panel: latched, dragged sideways with {F(rig.PeakForce)} N: holds (door {F(panel.OpenDeg)}, latch {F(panel.LatchDeg)} deg)");
        yield return rig.MoveTo(g, rot); rig.ResetPeaks();
        yield return rig.Swing(panel.LeverPivot, -panel.HingeAxis, 45f);
        Check(panel.Latched && panel.OpenDeg < 0.5f, $"panel: lever pulled half out ({F(panel.LatchDeg)} deg): the door still holds ({F(panel.OpenDeg)} deg), {Load}");
        yield return rig.Swing(panel.LeverPivot, -panel.HingeAxis, 45f);
        Check(!panel.Latched, $"panel: lever pulled out to {F(panel.LatchDeg)} deg ({panel.ControlState}), {Load}");
        yield return Shot("panel_unlatched", t, new Vector3(0.45f, 0.25f, -0.5f), new Vector3(0.1f, 0, -0.03f));
        rig.ResetPeaks();
        yield return rig.Swing(panel.HingePoint, panel.HingeAxis, 92f, 30f);
        Check(panel.ControlState == "open", $"panel: pulled open by the lever, {F(panel.OpenDeg)} deg, {Load}");
        yield return rig.OpenBy(0.012f);
        yield return rig.MoveBy(-(rig.TargetRot * Vector3.forward) * 0.1f, 0.3f);
        yield return rig.Wait(0.5f);
        Check(panel.ControlState == "open", $"panel: let go, it stays open ({F(panel.OpenDeg)} deg)");
        yield return Shot("panel_open", t, new Vector3(0.45f, 0.35f, -1.1f), new Vector3(-0.1f, 0, -0.05f));
        rig.Destroy();
    }

    /// <summary>The pads on the coupler's two lugs, from above. The arm leans its hand 35 deg back over the hose: upright, its wrist
    /// touches the keyboard over the inlet (which costs points) and knocks the coupler askew.</summary>
    Quaternion OnLugs(Vector3 nose, Vector3 up) =>
        withArm ? Quaternion.LookRotation(-up * 0.819f + nose * 0.574f, nose * 0.819f + up * 0.574f) : Quaternion.LookRotation(-up, nose);

    // ---- 8 ---------------------------------------------------------------------------------------------------------------
    IEnumerator Hose()
    {
        Transform c = hose.Coupler.transform;
        // the pads on the two arm lugs, from above
        Vector3 fwd = Vector3.ProjectOnPlane(c.forward, Vector3.up).normalized;
        var rot = OnLugs(fwd, Vector3.up);
        Vector3 g = c.TransformPoint(0, 0, -0.027f);
        Info($"coupler on the ground: lugs {F(Mathf.Asin(Mathf.Clamp(c.right.y, -1, 1)) * Mathf.Rad2Deg)} deg off level, nose {F(Mathf.Asin(Mathf.Clamp(c.forward.y, -1, 1)) * Mathf.Rad2Deg)} deg up, {F(Vector3.Distance(c.position, inlet.transform.position))} m from the inlet");
        yield return NewRig(g + Vector3.up * 0.1f, rot, 0.11f, false, -fwd);
        yield return rig.MoveTo(g, rot);
        yield return rig.Close();
        Held("the coupler", CamLock.LugHalf * 2);
        Vector3 p0 = rig.InPalm(g);
        yield return Shot("hose_grip", c, new Vector3(0.35f, 0.35f, 0.35f), new Vector3(0, 0, -0.05f));
        yield return rig.MoveBy(Vector3.up * 0.25f, 0.15f);
        Check(c.position.y > g.y + 0.2f, $"hose: coupler gripped ({F(rig.Squeeze)} N) and lifted, {Load}");

        // in front of the inlet, facing it, 1.5 mm off
        Vector3 outward = inlet.transform.forward;
        void Aim(float gap, Vector3 error, out Vector3 p, out Quaternion q)
        {
            Quaternion want = Quaternion.LookRotation(-outward, Vector3.up), turn = want * Quaternion.Inverse(c.rotation);
            p = inlet.transform.position + outward * gap + error + turn * (rig.TargetPos - c.position);
            q = turn * rig.TargetRot;
        }
        Vector3 err = (inlet.transform.right + Vector3.up) * (0.0015f * 0.7071f);      // 2 mm goes on too, but at up to 61 N (sweep)
        Aim(0.25f, Vector3.zero, out var p1, out var q1);
        yield return rig.MoveTo(new Vector3(rig.TargetPos.x, p1.y, rig.TargetPos.z), rig.TargetRot, 0.3f);
        yield return rig.MoveTo(p1, q1, 0.3f);
        // twice: the hose pulls on the springy wrist, so look where the coupler ended up and correct, as an operator would
        for (int look = 0; look < 2; look++)
        {
            Aim(0.03f, err, out p1, out q1);
            yield return rig.MoveTo(p1, q1, 0.15f);
        }
        yield return Shot("hose_aligned", inlet.transform, new Vector3(0.28f, 0.2f, 0.35f), new Vector3(0, 0, 0.03f));
        var m = inlet.transform.InverseTransformPoint(c.position);
        Info($"coupler before the push: {Mm(m.z)} out, {Mm(new Vector2(m.x, m.y).magnitude)} off the axis, {F(Vector3.Angle(c.forward, -outward))} deg tilt; {Load}");
        rig.ResetPeaks();
        Trace("coupler", () => { var q = inlet.transform.InverseTransformPoint(c.position) * 1000; return V(q) + $" tilt {F(Vector3.Angle(c.forward, -outward))}"; });
        yield return rig.MoveBy(-outward * 0.075f, 0.05f, () => inlet.Depth > CamLock.Seat - 0.0005f || rig.PeakForce > 70f);
        // jammed: back off and try again a little higher, as an operator would (held high it slides on, see the sweep)
        int tries = 1;
        for (; !inlet.Connected && tries < 3; tries++)
        {
            Info($"hose: try {tries} jammed {Mm(inlet.Depth)} deep, {F(inlet.TiltDeg)} deg tilt, {Load}");
            yield return rig.MoveBy(outward * 0.06f, 0.1f);
            err = Vector3.up * (0.002f * tries);
            for (int look = 0; look < 2; look++) { Aim(0.03f, err, out p1, out q1); yield return rig.MoveTo(p1, q1, 0.15f); }
            rig.ResetPeaks();
            yield return rig.MoveBy(-outward * 0.075f, 0.05f, () => inlet.Depth > CamLock.Seat - 0.0005f || rig.PeakForce > 70f);
        }
        Check(inlet.Connected, $"hose: pushed on at try {tries}, {Mm(inlet.Depth)} deep of {Mm(CamLock.Seat)} ({inlet.ControlState}), {Mm(inlet.OffsetMm / 1000)} off, {F(inlet.TiltDeg)} deg tilt, {Load}");
        Info($"the coupler moved {Mm((rig.InPalm(c.TransformPoint(0, 0, -0.027f)) - p0).magnitude)} in the pads since the grip");
        yield return Shot("hose_on", inlet.transform, new Vector3(0.28f, 0.2f, 0.35f), new Vector3(0, 0, 0.03f));
        yield return rig.OpenBy(0.015f);
        yield return rig.MoveBy(Vector3.up * 0.12f, 0.3f);
        yield return rig.Wait(2f);
        Check(inlet.Connected, $"hose: let go, it stays on for 2 s ({inlet.ControlState}, {Mm(inlet.Depth)} deep, droops {F(inlet.TiltDeg)} deg)");
        yield return Shot("hose_let_go", inlet.transform, new Vector3(0.9f, 0.5f, 1.4f), new Vector3(0, -0.25f, 0.4f));

        g = c.TransformPoint(0, 0, -0.027f);
        rot = OnLugs(c.forward, c.up);       // square to how it hangs: the hose rolls it a little on the round plug
        yield return rig.MoveTo(g, rot);
        yield return rig.Close();
        Held("the coupler on the plug", CamLock.LugHalf * 2);
        yield return rig.MoveBy(outward * 0.10f, 0.05f);
        Check(inlet.ControlState == "free", $"hose: pulled off again ({inlet.ControlState}), {Load}");
        rig.Destroy();
    }

    // ---- friction (only when named) ------------------------------------------------------------------------------------------
    /// <summary>What the grip really holds: the shut drawer's bar taken by the pads and pulled along itself, up, or turned, until it slides 2 mm.
    /// Friction 1.0 on both sides of ~37 N should hold ~70 N.</summary>
    IEnumerator FrictionProbe()
    {
        Vector3 into = drawer.transform.forward;
        foreach (var (name, dir) in new[] { ("along the bar", drawer.transform.right), ("along the bar, the other way", -drawer.transform.right) })
        {
            var rot = Quaternion.LookRotation(into, drawer.transform.right);
            Vector3 bar = drawer.PullPoint;
            yield return NewRig(bar - into * 0.08f, rot, 0.05f);
            yield return rig.MoveTo(bar, rot);
            yield return rig.Close();
            Vector3 p0 = rig.InPalm(drawer.PullPoint); float most = 0, at05 = 0;
            Trace("friction", () => $"slid {V((rig.InPalm(drawer.PullPoint) - p0) * 1000)}, {(rig as ArmRig)?.State}; {(rig as ArmRig)?.Touching(drawer.Part)}");
            rig.ResetPeaks();
            yield return rig.MoveBy(dir * 0.08f, 0.01f, () =>
            {
                float s = (rig.InPalm(drawer.PullPoint) - p0).magnitude;
                if (s < 0.0005f) at05 = rig.PeakForce;
                most = rig.PeakForce; return s > 0.002f;
            });
            Info($"friction, pulled {name}: {F(at05)} N at 0.5 mm of slide, {F(most)} N at 2 mm; squeeze {F(rig.Squeeze)} N a finger");
            yield return rig.OpenBy(0.015f);
            yield return rig.MoveBy(-into * 0.08f, 0.3f);
        }
        rig.Destroy(); rig = null;
        yield return new WaitForFixedUpdate();
    }

    // ---- sweep (only when named) ---------------------------------------------------------------------------------------------
    /// <summary>How far off can the coupler be and still go on? Grips it once, then tries offsets and tilts.</summary>
    IEnumerator Sweep()
    {
        Transform c = hose.Coupler.transform;
        Vector3 outward = inlet.transform.forward;
        // offsets from eight directions each (round the axis, 45 deg apart), the arm (slower) from four; then tilts
        var tries = new List<(float mm, float round, float deg)>();
        foreach (float mm in withArm ? new[] { 1f, 2f, 3f, 4f, 5f } : new[] { 0.5f, 1f, 1.5f, 2f, 2.5f }) for (int k = 0; k < 8; k += withArm ? 2 : 1) tries.Add((mm, 45 * k, 0));
        foreach (float deg in withArm ? new[] { 2f, 4f, 6f, 8f } : new[] { 2f, 4f, 6f }) tries.Add((0, 0, deg));
        tries.Add((1, 0, 2)); tries.Add((2, 0, 2));
        // one try per player ("--sweep-try mm,round,deg"): with the arm a try that jams can leave the hose or the arm out of place for the next
        var args = System.Environment.GetCommandLineArgs(); int at = System.Array.IndexOf(args, "--sweep-try");
        if (at >= 0)
        {
            var v = args[at + 1].Split(',').Select(x => float.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
            tries.Clear(); tries.Add((v[0], v[1], v[2]));
        }
        Vector3 held = default;
        Vector3 Grip() => c.TransformPoint(0, 0, -0.027f);
        var score = new SortedDictionary<float, (int on, int n, float worst)>();
        foreach (var (mm, round, deg) in tries)
        {
            Vector3 dir = Quaternion.AngleAxis(round, outward) * Vector3.up;
            Vector3 g = c.TransformPoint(0, 0, -0.027f);
            var rot = OnLugs(Vector3.ProjectOnPlane(c.forward, Vector3.up).normalized, Vector3.up);
            if (rig == null || rig.Squeeze < 5)
            {
                yield return NewRig(g + Vector3.up * 0.1f, rot, 0.11f, false, Vector3.ProjectOnPlane(-c.forward, Vector3.up));
                yield return rig.MoveTo(g, rot); yield return rig.Close(); held = rig.InPalm(Grip()); yield return rig.MoveBy(Vector3.up * 0.25f, 0.2f);
            }
            Quaternion want = Quaternion.LookRotation(-outward, Vector3.up) * Quaternion.Euler(-deg, 0, 0);
            for (int pass = 0; pass < 3; pass++)
            {
                Quaternion turn = want * Quaternion.Inverse(c.rotation);
                if (pass == 0 && Vector3.Angle(c.forward, -outward) > 20f)      // fresh off the ground: turn it round well clear of the lander
                {
                    Vector3 q = inlet.transform.position + outward * 1.1f + rig.TargetPos - c.position;
                    yield return rig.MoveTo(new Vector3(rig.TargetPos.x, q.y, rig.TargetPos.z), rig.TargetRot, 0.3f);
                    yield return rig.MoveTo(q, rig.TargetRot, 0.3f);
                    yield return rig.MoveTo(inlet.transform.position + outward * 1.1f + turn * (rig.TargetPos - c.position), turn * rig.TargetRot, 0.25f);
                    turn = want * Quaternion.Inverse(c.rotation);
                }
                Vector3 p = inlet.transform.position + outward * (pass == 0 ? 0.2f : 0.02f) + dir * (mm * 0.001f) + turn * (rig.TargetPos - c.position);
                yield return rig.MoveTo(p, turn * rig.TargetRot, 0.25f);
            }
            rig.ResetPeaks();
            yield return rig.MoveBy(-outward * 0.065f, 0.05f, () => inlet.Depth > CamLock.Seat - 0.0005f || rig.PeakForce > 70f);
            Info($"sweep: {F(mm)} mm off toward {F(round)} deg, {F(deg)} deg nose up: {(inlet.Connected ? "goes on" : "JAMS")} ({Mm(inlet.Depth)} deep), {Load}; {(rig as ArmRig)?.Touched}");
            if (deg == 0)
            {
                score.TryGetValue(mm, out var s);
                score[mm] = (s.on + (inlet.Connected ? 1 : 0), s.n + 1, Mathf.Max(s.worst, rig.PeakForce));
            }
            yield return rig.MoveBy(outward * 0.12f, 0.15f);
            if (withArm && (rig.InPalm(Grip()) - held).magnitude > 0.0015f)      // it shifted in the pads: put it down and take it afresh
            {
                yield return rig.MoveBy(outward * 0.15f, 0.3f);
                yield return rig.OpenBy(0.02f); rig.Destroy(); rig = null;
                for (int i = 0; i < 400; i++) yield return new WaitForFixedUpdate();
            }
        }
        foreach (var kv in score) Info($"sweep: {F(kv.Key)} mm off: on {kv.Value.on} of {kv.Value.n}, up to {F(kv.Value.worst)} N");
        rig?.Destroy(); rig = null;
        yield return new WaitForFixedUpdate();
    }

    // ---- soil (arm only, on a world with soil) ---------------------------------------------------------------------------------
    SoilPushChecks PushChecks(string soil, GroundSpec spec) => new SoilPushChecks(rig, ((ArmRig)rig).Arm, spec, soil, ArmRig.Strength > 2, Check, Info);

    /// <summary>The closed fingers pushed into the ground: they go in as deep as 60 N push them in that soil, stay there and come out again.
    /// (<c>--no-soil-push</c>, and on rock: as deep as the hard layer under the soil is, <see cref="ArmInSoil"/>, then that holds.)</summary>
    IEnumerator Soil()
    {
        var w = SoilWorld.Instance; var spots = SoilSpots();
        foreach (var kv in spots)
        {
            Vector3 p = kv.Value.p; var spec = ((SoilTerrain)w.FindBase(p.x, p.z)).SpecAt(p.x, p.z);
            float top = w.SurfaceHeight(p), want = Mathf.Max(ArmInSoil.Sinkage(spec), top - ((SoilTerrain)w.FindBase(p.x, p.z)).BaseHeight(p.x, p.z) + 0.002f);
            var down = Quaternion.LookRotation(Vector3.down, Vector3.forward);
            yield return NewRig(new Vector3(p.x, top + 0.12f, p.z), down, 0, false, Vector3.right);
            if (SoilTools.PushBack && SoilTools.On && spec.deformable)
            {
                var push = PushChecks("soil " + kv.Key, spec);
                Trace("soil", () => $"tips {Mm(push.Deep)} under the surface, {(rig as ArmRig)?.State}");
                yield return push.In(p);
                yield return Shot("soil_" + kv.Key, ((ArmRig)rig).Arm.Joint(5).transform, new Vector3(0.5f, 0.1f, -0.5f), new Vector3(0, -0.15f, 0));
                yield return push.Out(); push.Unbroken("pushing it in");
                continue;
            }
            Info($"soil {kv.Key}: {(rig is ArmRig q ? q.Arm.GetComponent<ArmInSoil>().Depth * 1000 : 0):0.0} mm to the hard layer; the surface is {Mm(top - ((SoilTerrain)w.FindBase(p.x, p.z)).BaseHeight(p.x, p.z))} above it");
            Trace("soil", () => $"tips {Mm(top - (rig.PalmPos.y - TipAhead))} under the surface, {(rig as ArmRig)?.State}");
            rig.ResetPeaks();
            yield return rig.MoveBy(Vector3.down * (0.12f + want + 0.06f), 0.05f, () => rig.PeakForce > 60f);
            float deep = top - (rig.PalmPos.y - TipAhead), force = rig.PeakForce;
            yield return Shot("soil_" + kv.Key, rig is ArmRig ar ? ar.Arm.Joint(5).transform : drawer.transform, new Vector3(0.5f, 0.1f, -0.5f), new Vector3(0, -0.15f, 0));
            yield return rig.MoveBy(Vector3.up * 0.15f, 0.2f);
            Check(force > 60f && Mathf.Abs(deep - want) < 0.02f, $"soil {kv.Key}: the fingertips went {Mm(deep)} under the surface before it held ({F(force)} N); worked out for this soil {Mm(want)}");
        }
        rig.Destroy(); rig = null;
        yield return new WaitForFixedUpdate();
    }

    Dictionary<string, (Vector3 p, float flat)> SoilSpots()
    {
        var w = SoilWorld.Instance; Vector3 o = drawer.GetComponentInParent<LanderRos>().transform.position;
        var spots = new Dictionary<string, (Vector3 p, float flat)>();
        for (int i = 0; i < 40000; i++)
        {
            // the flattest spot of every soil within 200 m of the lander, 3 m or more from it, in the open
            float r = 4 + 196 * Mathf.Sqrt(i / 40000f), a = i * 2.39996f; var p = o + new Vector3(r * Mathf.Cos(a), 0, r * Mathf.Sin(a));
            if (!(w.FindBase(p.x, p.z) is SoilTerrain t)) continue;
            var s = t.SpecAt(p.x, p.z); if (s == null) continue;
            float h = t.BaseHeight(p.x, p.z), tilt = 0;
            for (int k = 0; k < 4; k++) tilt = Mathf.Max(tilt, Mathf.Abs(t.BaseHeight(p.x + (k % 2 == 0 ? k - 1 : 0) * 0.8f, p.z + (k % 2 == 1 ? k - 2 : 0) * 0.8f) - h));
            if (spots.TryGetValue(s.name, out var was) && was.flat <= tilt) continue;
            p.y = h;
            if (Physics.OverlapSphere(p + Vector3.up * 0.9f, 1.0f, ~0, QueryTriggerInteraction.Ignore).Any(c => !(c is TerrainCollider))) continue;
            spots[s.name] = (p, tilt);
        }
        return spots;
    }

    /// <summary>The closed fingers 5 cm into wash sand and 20 cm through it: a furrow, a heap at its end, and all the sand still there. Where the soil
    /// pushes back, its force too: first without a push down on the fingers, then beside it still pressed down as hard as getting there took.</summary>
    IEnumerator SoilDrag()
    {
        var w = SoilWorld.Instance; Vector3 p = SoilSpots()["Mdrs_WashSand"].p; float top = w.SurfaceHeight(p);
        var mark = new GameObject("spot").transform; mark.position = new Vector3(p.x, top, p.z);
        var look = FindObjectOfType<SoilRenderer>(); if (look != null) look.target = mark;       // (the drawn window follows the rover, which is elsewhere)
        yield return NewRig(mark.position + new Vector3(-0.1f, 0.12f, 0), Quaternion.LookRotation(Vector3.down, Vector3.forward), 0, false, Vector3.forward);
        double Sum() { double s = 0; foreach (var t in w.Field.Tiles) foreach (float d in t.d) s += d; return s * w.Field.cell * w.Field.cell; }
        double v0 = Sum(), c0 = SoilTools.Get().Soil.Compacted;
        var push = SoilTools.PushBack && SoilTools.On ? PushChecks("soil drag", ((SoilTerrain)w.FindBase(p.x, p.z)).SpecAt(p.x, p.z)) : null;
        Trace("drag", () => push != null ? $"tips {Mm(push.Deep)} under the surface, {(rig as ArmRig)?.State}" : (rig as ArmRig)?.State);
        var trace = rig.OnStep;
        if (push != null) yield return push.Down(mark.position + Vector3.left * 0.1f, Vector3.right * 0.2f, SoilPushChecks.DragDepth, 180, true);
        else yield return rig.MoveBy(Vector3.down * (0.12f - TipAhead + 0.045f), 0.05f, () => rig.PeakForce > 80);
        long t0 = SoilTools.Ticks; int n = 0; rig.ResetPeaks(); rig.OnStep = () => { n++; trace?.Invoke(); };
        if (push != null) yield return push.Along(Vector3.right, 0.2f); else yield return rig.MoveBy(Vector3.right * 0.2f, 0.05f);
        rig.OnStep = trace; float ms = (float)((SoilTools.Ticks - t0) * 1000.0 / System.Diagnostics.Stopwatch.Frequency) / n, force = rig.PeakForce;
        yield return Shot("soildrag_in", mark, new Vector3(0.3f, 0.3f, -0.35f), Vector3.zero);
        if (push != null) yield return push.Out(0.2f, 12); else yield return rig.MoveBy(Vector3.up * 0.25f, 0.15f);
        yield return rig.Wait(0.5f);
        yield return Shot("soildrag", mark, new Vector3(0.3f, 0.3f, -0.35f), Vector3.zero);
        float deep = 0, heap = 0; var f = w.Field;
        for (float x = -0.05f; x <= 0.051f; x += 0.01f) deep += (Undisturbed(x) - f.PeekHeight(p.x + x, p.z)) / 11;
        for (float x = 0.1f; x <= 0.18f; x += 0.01f) heap = Mathf.Max(heap, f.PeekHeight(p.x + x, p.z) - Undisturbed(x));
        float Undisturbed(float x) { var t = (SoilTerrain)w.FindBase(p.x + x, p.z); t.Roughness(p.x + x, p.z, out float a, out float b); return t.BaseHeight(p.x + x, p.z) + SoilNoise.Relief(p.x + x, p.z, a, b); }
        double err = (Sum() - v0 + SoilTools.Get().Soil.Compacted - c0) * 1e6;
        Check(deep > 0.01f && heap > 0.01f && Math.Abs(err) < 1, $"soil drag: a furrow {Mm(deep)} deep, the heap at its end {Mm(heap)} high, {err:+0.00;-0.00} cm3 gained or lost ({F(force)} N, {ms:0.000} ms per physics step)");
        if (push != null)
        {
            Vector3 beside = mark.position + new Vector3(-0.1f, 0, 0.25f);
            yield return rig.MoveTo(beside + Vector3.up * 0.12f, rig.TargetRot, 0.15f);
            var pressed = PushChecks("soil drag, pressed down", ((SoilTerrain)w.FindBase(p.x, p.z)).SpecAt(p.x, p.z));
            yield return pressed.Down(beside, Vector3.right * 0.2f, SoilPushChecks.DragDepth, 180, false);
            yield return pressed.Along(Vector3.right, 0.2f);
            yield return pressed.Out();
        }
        rig.Destroy(); rig = null; Destroy(mark.gameObject);
        yield return new WaitForFixedUpdate();
    }

    /// <summary>Open, 25 mm into every soil and closed there, as round an object.</summary>
    IEnumerator SoilGrip()
    {
        if (!SoilTools.PushBack || !SoilTools.On) { Info("soilgrip: the soil doesn't push back (--no-soil-push), nothing to check"); yield break; }
        var w = SoilWorld.Instance;
        foreach (var kv in SoilSpots())
        {
            Vector3 p = kv.Value.p; var spec = ((SoilTerrain)w.FindBase(p.x, p.z)).SpecAt(p.x, p.z);
            if (!spec.deformable) continue;
            yield return NewRig(new Vector3(p.x, w.SurfaceHeight(p) + 0.12f, p.z), Quaternion.LookRotation(Vector3.down, Vector3.forward), 0.03f, false, Vector3.forward);
            var push = PushChecks("soil grip " + kv.Key, spec);
            Trace("grip", () => $"tips {Mm(push.Deep)} under the surface, {Mm(rig.Gap)} apart, {(rig as ArmRig)?.State}");
            yield return push.CloseIn(p, 0.02f);
            yield return push.Out();
        }
        rig.Destroy(); rig = null;
        yield return new WaitForFixedUpdate();
    }

    /// <summary>Soil quality Off: the arm stands on the terrain's own collider, as everything else does.</summary>
    IEnumerator SoilOff()
    {
        var w = SoilWorld.Instance; Vector3 p = open + new Vector3(1.5f, 0, 0);       // beside the sample station: open, flat
        if (!(w.FindBase(p.x, p.z) is SoilTerrain t)) { Check(false, "soil off: no terrain here"); yield break; }
        float top = t.BaseHeight(p.x, p.z);
        yield return NewRig(new Vector3(p.x, top + 0.12f, p.z), Quaternion.LookRotation(Vector3.down, Vector3.forward), 0, false, Vector3.right);
        rig.ResetPeaks();
        yield return rig.MoveBy(Vector3.down * 0.18f, 0.05f, () => rig.PeakForce > 60f);
        float deep = top - (rig.PalmPos.y - TipAhead), force = rig.PeakForce;
        yield return rig.MoveBy(Vector3.up * 0.15f, 0.2f);
        Check(force > 60f && Mathf.Abs(deep) < 0.01f, $"soil off: the fingertips stopped {Mm(deep)} under the terrain ({F(force)} N)");
        rig.Destroy(); rig = null;
        yield return new WaitForFixedUpdate();
    }

    // ---- 9 ---------------------------------------------------------------------------------------------------------------
    IEnumerator Lifts()
    {
        Vector3 at = open;      // where the cache started: nothing overhead
        foreach (var (kg, slippery) in new[] { (4.9f, false), (0f, true) })
        {
            var slab = GameObject.CreatePrimitive(PrimitiveType.Cube);
            slab.transform.localScale = new Vector3(0.5f, 0.05f, 0.5f); slab.transform.position = at + new Vector3(0, 0.8f, 0);
            var go = new GameObject("test cache"); go.SetActive(false);
            go.transform.position = slab.transform.position + Vector3.up * 0.027f;
            var c = go.AddComponent<CacheContainer>(); c.totalMass = kg; c.startLocked = true; c.controlName = "test_cache";
            go.SetActive(true);
            for (int i = 0; i < 100; i++) yield return new WaitForFixedUpdate();
            var rot = Quaternion.LookRotation(Vector3.down, c.transform.right);
            Vector3 hp = c.HandlePoint; float y0 = c.transform.position.y;
            yield return NewRig(hp + Vector3.up * 0.08f, rot, 0.05f, slippery);
            // (without friction the step of the arm's strips would still hook the handle: the control holds it with the strips)
            yield return rig.MoveTo(hp + Vector3.down * (slippery ? 0 : Over), rot);
            yield return rig.Close();
            Held("the handle", slippery ? 0.025f : Behind(0.025f));
            Vector3 p0 = rig.InPalm(c.HandlePoint);
            Trace("lift", () => $"up {Mm(c.transform.position.y - y0)}, palm up {Mm(rig.PalmPos.y - hp.y)}, force {V((rig as ArmRig)?.Force ?? default)}, grip on handle {V((rig.InPalm(c.HandlePoint) - p0) * 1000)}, com {V(rig.InPalm(c.Body.worldCenterOfMass) * 1000)}, {(rig as ArmRig)?.Touching(c.Lid)}");
            yield return rig.MoveBy(Vector3.up * 0.2f, 0.15f);
            yield return rig.Wait(1f);
            yield return Shot("lift_" + F(c.Mass), slab.transform, new Vector3(-0.6f, 0.45f, -0.8f), new Vector3(0, 0.2f, 0));
            float up = c.transform.position.y - y0, slip = (rig.InPalm(c.HandlePoint) - p0).magnitude;
            if (slippery) Check(up < 0.01f, $"cache: control, {F(c.Mass)} kg, pads with no friction: it stays down (up {Mm(up)})");
            else Check(up > 0.18f && slip < 0.005f, $"cache: {F(c.Mass)} kg (the rules: under 5) lifted {Mm(up)} and held 1 s, slipped {Mm(slip)}, {Load}");
            rig.Destroy(); Destroy(go); Destroy(slab);
            yield return new WaitForFixedUpdate();
        }
    }

    // ---- 10 --------------------------------------------------------------------------------------------------------------
    IEnumerator Controls()
    {
        Transform root = drawer.GetComponentInParent<LanderRos>().transform;
        RotaryControl Named(string n) => root.GetComponentsInChildren<RotaryControl>().FirstOrDefault(x => x.controlName == n);
        var valve = Named("valve");
        Transform t = valve.transform, lever = valve.Part.transform;
        // closed, the lever stands up: pads left and right of it
        var rot = Quaternion.LookRotation(t.forward, t.up);
        Vector3 g = lever.TransformPoint(0, 0.085f, -0.016f) + t.forward * Deeper;
        Info($"valve before: {F(valve.Position)} deg ({valve.ControlState}), lever {V(lever.up)}");
        yield return NewRig(g - t.forward * 0.06f, rot, 0.05f);
        Trace("valve", () => $"lever {V(lever.up)} {F(valve.Position)} deg, palm {V(t.InverseTransformPoint(rig.PalmPos) * 1000)} gap {Mm(rig.Gap)}");
        yield return rig.MoveTo(g, rot);
        yield return rig.Close();
        Held("the valve lever", 0.023f);
        yield return rig.Swing(t.position, t.forward, 91f);
        Check(valve.ControlState == "open", $"valve: lever gripped and turned: {valve.ControlState} ({F(valve.Position)} deg), {Load}");
        yield return rig.OpenBy(0.01f);
        yield return rig.MoveBy(-t.forward * 0.08f, 0.3f);

        var sel = Named("selector");
        t = sel.transform;
        rot = Quaternion.LookRotation(t.forward, sel.Part.transform.up);
        g = t.position - t.forward * (0.032f - Deeper);
        yield return NewRig(g - t.forward * 0.05f, rot, 0.035f);
        Trace("selector", () => $"{F(sel.Position)} deg, palm {V(t.InverseTransformPoint(rig.PalmPos) * 1000)} gap {Mm(rig.Gap)}");
        yield return rig.MoveTo(g, rot);
        yield return rig.Close();
        Held("the selector bar", sel.diameter * 0.000225f);
        yield return rig.Swing(t.position, t.forward, -90f);
        yield return rig.OpenBy(0.01f);
        yield return rig.MoveBy(-t.forward * 0.06f, 0.3f);
        Check(sel.Detent == 2, $"selector: bar gripped and turned two steps ({sel.ControlState}, {F(sel.Position)} deg), {Load}");

        var handle = Named("handle");
        t = handle.transform;
        Transform arm = handle.Part.transform;
        rot = Quaternion.LookRotation(t.forward, arm.up);       // pads either side of the arm
        g = arm.TransformPoint(0, withArm ? 0.046f : 0.036f, -0.031f - 0.010f);       // the arm's strips are 55 mm wide: further out, clear of the hub
        yield return NewRig(g - t.forward * 0.05f, rot, 0.035f);
        yield return rig.MoveTo(g, rot);
        yield return rig.Close();
        Held("the L-handle", 0.014f);
        yield return Shot("lhandle_grip", t, new Vector3(0.3f, 0.2f, -0.35f), new Vector3(0, 0, -0.03f));
        yield return rig.Swing(t.position, t.forward, -90f);
        yield return Shot("lhandle_turned", t, new Vector3(0.45f, 0.3f, -0.5f), new Vector3(0, 0, -0.03f));
        yield return rig.OpenBy(0.01f);
        yield return rig.MoveBy(-t.forward * 0.06f, 0.3f);
        Check(handle.Detent == 1, $"L-handle: gripped and turned a quarter ({handle.ControlState}, {F(handle.Position)} deg), {Load}");

        // closed fingers push a button in and a toggle up
        var button = root.GetComponentsInChildren<PushButton>().First(x => x.ControlName == "button_green");
        var toggle = root.GetComponentsInChildren<ToggleSwitch>().First(x => x.ControlName == "switch_5");
        t = button.transform;
        rot = Quaternion.LookRotation(t.forward, t.right);
        g = t.position - t.forward * (0.05f - Deeper);
        yield return NewRig(g - t.forward * 0.03f, rot, 0);
        int before = button.Presses; float deepest = 0;
        rig.OnStep = () => deepest = Mathf.Max(deepest, button.TravelMm);
        rig.ResetPeaks();
        yield return rig.MoveBy(t.forward * 0.06f, 0.03f, () => button.Down && rig.PeakForce > 8f);
        bool down = button.Down; string load = Load;
        yield return Shot("button_pushed", t, new Vector3(0.3f, 0.15f, -0.3f), new Vector3(0, 0, -0.03f));
        yield return rig.MoveBy(-t.forward * 0.06f, 0.1f);
        Check(down && button.Presses == before + 1 && !button.Down, $"button: pushed by the fingertips ({F(deepest)} mm of {F(button.travel)}), pressed {button.Presses - before} time(s), {load}");

        // a guarded switch: the cover keeps the lever off; flip it up from below, then the lever
        t = toggle.transform; bool was = toggle.On;
        rot = Poke(t, out float half);
        Check(toggle.CoverDeg < 2f && !was, $"switch cover: shut ({F(toggle.CoverDeg)} deg), switch {toggle.ControlState}");
        if (withArm)
        {
            // The arm's fingertips have rounded corners: under the lip they push the cover shut, not up. It pinches the cover by its
            // sides instead, as a hand does, and goes round with it; the cover turns between the pads.
            Vector3 side = toggle.CoverLip + t.up * 0.010f - t.forward * 0.006f;
            yield return NewRig(side - t.forward * 0.05f, rot, 0.032f);
            yield return rig.MoveTo(side, rot);
            yield return rig.Close();
            Held("the switch cover's sides", 0.020f);
            yield return Shot("cover_pinch", t, new Vector3(0.3f, 0.05f, -0.25f), new Vector3(0, 0, -0.02f));
            yield return Arc(toggle.CoverHinge, t.right, 75f, () => toggle.CoverDeg > 70f);
            load = Load;
            yield return rig.OpenBy(0.004f);
            yield return Shot("cover_up", t, new Vector3(0.3f, 0.05f, -0.3f), new Vector3(0, 0, -0.02f));
            yield return rig.MoveBy(-t.forward * 0.08f, 0.2f);
            yield return rig.Wait(0.3f);
            Check(toggle.CoverDeg > toggle.coverOpen - 5f && toggle.On == was, $"switch cover: pinched by its sides and lifted, stays up ({F(toggle.CoverDeg)} deg), {load}");
        }
        else
        {
        Vector3 lip = toggle.CoverLip - t.forward * (TipAhead + 0.006f) - t.up * (half + 0.004f);
        yield return NewRig(lip - t.forward * 0.05f, rot, 0);
        yield return rig.MoveTo(lip, rot);
        yield return Shot("cover_lip", t, new Vector3(0.3f, 0.05f, -0.25f), new Vector3(0, 0, -0.02f));
        rig.ResetPeaks();
        Trace("cover", () => $"{F(toggle.CoverDeg)} deg, palm {V(t.InverseTransformPoint(rig.PalmPos) * 1000)}");
        // along the cover's own arc: pushed straight up, rubber pads wedge against the lip (100 N)
        yield return Arc(toggle.CoverHinge, t.right, 70f, () => toggle.CoverDeg > 60f);
        load = Load;
        yield return Shot("cover_up", t, new Vector3(0.25f, 0.12f, -0.3f), new Vector3(0, 0, -0.02f));
        yield return rig.MoveBy(-t.forward * 0.08f, 0.2f);
        yield return rig.Wait(0.3f);
        Check(toggle.CoverDeg > toggle.coverOpen - 5f && toggle.On == was, $"switch cover: flipped up by the fingertips, stays up ({F(toggle.CoverDeg)} deg), {load}");
        }
        Vector3 under = t.position - t.forward * (TipAhead + 0.012f) - t.up * ((was ? -1 : 1) * (0.033f + half));
        yield return NewRig(under - t.forward * 0.05f, rot, 0);
        yield return rig.MoveTo(under, rot);
        yield return Shot("toggle_under", t, new Vector3(0.3f, 0.05f, -0.25f), new Vector3(0, 0, -0.02f));
        rig.ResetPeaks();
        Trace("toggle", () => $"{F(toggle.AngleDeg)} deg, palm {V(t.InverseTransformPoint(rig.PalmPos) * 1000)}, force {F(rig.PeakForce)}");
        yield return rig.MoveBy(t.up * (was ? -0.045f : 0.045f), 0.05f, () => toggle.On != was);
        load = Load; float flip = rig.PeakForce, spring = toggle.flipTorque / (toggle.leverLength * 0.001f);
        yield return rig.MoveBy(-t.forward * 0.08f, 0.2f);
        yield return rig.Wait(0.2f);
        Check(toggle.On != was && flip > 0.5f * spring && flip < 40f, $"toggle: pushed over by the fingertips ({(was ? "on" : "off")} -> {toggle.ControlState}; its spring gives {F(spring)} N at the tip), {load}");
        // the cover pushed down on a switch that is on: switches it off
        Vector3 above = toggle.CoverHinge - t.forward * (0.016f + TipAhead) + t.up * (0.046f + half);
        yield return NewRig(above + (withArm ? t.up * 0.03f : Vector3.zero), rot, 0);
        yield return Shot("cover_above", t, new Vector3(0.3f, 0.12f, -0.25f), new Vector3(0, 0.03f, -0.02f));
        if (withArm) yield return rig.MoveTo(above, rot);
        Trace("cover shut", () => $"{F(toggle.CoverDeg)} deg, palm {V(t.InverseTransformPoint(rig.PalmPos) * 1000)}, {(rig as ArmRig)?.State}");
        rig.ResetPeaks();
        if (withArm)
        {   // its tips stand 55 mm high: straight down on the open cover, then its face pushed in
            yield return rig.MoveBy(-t.up * 0.065f, 0.06f, () => toggle.CoverDeg < 5f);
            yield return rig.MoveBy(-t.forward * 0.03f, 0.1f);
            yield return rig.MoveBy(-t.up * 0.015f, 0.1f);
            yield return rig.MoveBy(t.forward * 0.035f, 0.05f, () => toggle.CoverDeg < 2f || rig.PeakForce > 40f);
        }
        else yield return Arc(toggle.CoverHinge, t.right, -95f, () => toggle.CoverDeg < 5f);
        yield return Shot("cover_down", t, new Vector3(0.3f, 0.12f, -0.25f), new Vector3(0, 0.03f, -0.02f));
        load = Load;
        yield return rig.MoveBy(-t.forward * 0.08f, 0.2f);
        yield return rig.Wait(0.3f);
        Check(toggle.CoverDeg < 2f && !toggle.On, $"switch cover: pushed down on the switch: {F(toggle.CoverDeg)} deg, switch {toggle.ControlState}, {load}");
        rig.Destroy();
    }

    /// <summary>Carry the fingers round an axis without turning them, until <paramref name="stop"/>.</summary>
    IEnumerator Arc(Vector3 about, Vector3 axis, float deg, Func<bool> stop)
    {
        Vector3 r = rig.TargetPos - about;
        for (int i = 1; i <= 20 && !stop(); i++)
            yield return rig.MoveBy(about + Quaternion.AngleAxis(deg * i / 20, axis) * r - rig.TargetPos, 0.06f, stop);
    }

    // ---- the photos ------------------------------------------------------------------------------------------------------------
    /// <summary>The lander as the two photos it was measured on saw it (claude/servicing.md): their solved cameras, for laying the
    /// pictures over the photos. Poses in the lander's frame; vertical field of view; the photo's size.</summary>
    IEnumerator Photos(Transform lander)
    {
        if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) yield break;
        foreach (var (name, at, fwd, up, fov, w, h) in new[]
        {
            ("photo2025", new Vector3(5.9051f, 1.3984f, -1.3788f), new Vector3(-0.89697f, -0.06786f, 0.43685f), new Vector3(-0.06102f, 0.99769f, 0.0297f), 32.049f, 1318, 922),
            ("photo2022", new Vector3(-5.5943f, 1.2385f, -0.6086f), new Vector3(0.99648f, -0.08059f, -0.02296f), new Vector3(0.08043f, 0.99673f, -0.00781f), 23.012f, 1001, 667),
        })
        {
            yield return new WaitForEndOfFrame();
            Camera_();
            float near = cam.nearClipPlane, f0 = cam.fieldOfView;
            cam.nearClipPlane = 4.2f; cam.fieldOfView = fov;       // past the drum and the bench
            cam.transform.SetPositionAndRotation(lander.TransformPoint(at), lander.rotation * Quaternion.LookRotation(fwd, up));
            Save(name, w, h);
            cam.nearClipPlane = near; cam.fieldOfView = f0;
        }
    }

    // ---- pictures ----------------------------------------------------------------------------------------------------------
    IEnumerator Shot(string name, Transform frame, Vector3 from, Vector3 at)
    {
        if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) yield break;
        yield return new WaitForEndOfFrame();
        Camera_();
        var yaw = Quaternion.LookRotation(Vector3.ProjectOnPlane(frame.forward, Vector3.up), Vector3.up);
        cam.transform.position = frame.position + yaw * from;
        cam.transform.LookAt(frame.position + yaw * at, Vector3.up);
        Save(name, 1280, 800);
    }

    void Camera_()
    {
        if (cam != null) return;
        cam = new GameObject("Servicing test camera").AddComponent<Camera>();
        cam.enabled = false; cam.nearClipPlane = 0.02f; cam.farClipPlane = 2000; cam.fieldOfView = 45;
        if (Camera.main != null) { cam.clearFlags = Camera.main.clearFlags; cam.backgroundColor = Camera.main.backgroundColor; }
    }

    void Save(string name, int w, int h)
    {
        var rt = new RenderTexture(w, h, 24) { antiAliasing = 4 };
        var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
        cam.targetTexture = rt; cam.Render();
        RenderTexture.active = rt; tex.ReadPixels(new Rect(0, 0, w, h), 0, 0); tex.Apply(); RenderTexture.active = null;
        File.WriteAllBytes(Path.Combine(dir, $"svc_{++shots:00}_{name}.jpg"), tex.EncodeToJPG(90));
        cam.targetTexture = null; rt.Release(); Destroy(tex);
    }
}
