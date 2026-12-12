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
///   8. hose: coupler picked off the ground, pushed onto the fuel inlet 2 mm off, let go (must stay), pulled off again;
///   9. the rules' heaviest cache (under 5 kg) lifted; a cache lifted with frictionless pads (must stay: the control);
///  10. the older controls by contact: the valve and the selector gripped and turned, a button and a toggle pushed.
/// Logs [ServicingTest] lines with the peak wrist force and torque each job took; exit code 1 if a check fails.
/// <c>--servicing-only drawer,hose</c> runs some parts (drawer, cache = 1-6, panel, hose, lift, controls; sweep = how far off the
/// coupler still goes on, only when named); <c>--servicing-trace</c> logs the insertions step by step.
/// </summary>
[DefaultExecutionOrder(-30)]
public class ServicingTestRunner : MonoBehaviour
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
    GripRig rig;

    void Check(bool ok, string what)
    {
        Debug.Log($"[ServicingTest] {(ok ? "ok  " : "FAIL")} {what}");
        if (!ok) failures.Add(what);
    }
    /// <summary><c>--servicing-trace</c>: a line every 0.1 s while the current rig moves.</summary>
    void Trace(string what, Func<string> line)
    {
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "--servicing-trace") < 0) return;
        int n = 0;
        rig.OnStep = () => { if (n++ % 20 == 0) Debug.Log($"[ServicingTest]      . {what} {line()} | squeeze {F(rig.Squeeze)}, wrist {F((rig.Target.position - rig.Palm.position).magnitude * 1000)} mm {V((rig.Target.position - rig.Palm.position) * 1000)}, {F(Quaternion.Angle(rig.Target.rotation, rig.Palm.rotation))} deg"); };
    }
    static string V(Vector3 v) => $"({F(v.x)}, {F(v.y)}, {F(v.z)})";
    static void Info(string s) => Debug.Log("[ServicingTest]      " + s);
    bool Do(string part) => only == null || only.Contains(part);
    string Load => $"wrist {F(rig.PeakForce)} N, {F(rig.PeakTorque)} N m";

    IEnumerator Start()
    {
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;
        dir = Arg("--servicing-test"); Directory.CreateDirectory(dir);
        only = Arg("--servicing-only")?.Split(',');
        for (int i = 0; i < 400; i++) yield return new WaitForFixedUpdate();
        hose = FindObjectOfType<FuelHose>(); cache = FindObjectOfType<CacheContainer>(); tube = FindObjectOfType<SampleTube>();
        // the lander of this course (the URC site may have another by the C2): the one nearest the hose
        Vector3 near = hose != null ? hose.transform.position : Vector3.zero;
        T Nearest<T>() where T : Component => FindObjectsOfType<T>().OrderBy(x => (x.transform.position - near).sqrMagnitude).FirstOrDefault();
        drawer = Nearest<LanderDrawer>(); panel = Nearest<LatchedPanel>(); inlet = Nearest<FuelInlet>();
        if (drawer == null || panel == null || inlet == null || hose == null || cache == null || tube == null)
        { Debug.LogError("[ServicingTest] props missing in this world"); Application.Quit(1); yield break; }

        open = cache.transform.position;
        Rest();
        yield return Shot("start_lander", panel.transform, new Vector3(-0.9f, 0.5f, -1.9f), new Vector3(-0.35f, 0.15f, 0));
        yield return Shot("start_station", cache.transform, new Vector3(-0.35f, 0.4f, -0.55f), new Vector3(-0.15f, 0.06f, 0));
        yield return Shot("start_hose", inlet.transform, new Vector3(1.6f, 1.2f, 2.8f), new Vector3(0, -0.45f, 1.0f));

        if (Do("drawer") || Do("cache")) yield return Drawer();
        if (Do("cache")) yield return Cache();
        if (Do("panel")) yield return Panel();
        if (Do("hose")) yield return Hose();
        if (only != null && Do("sweep")) yield return Sweep();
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

    IEnumerator NewRig(Vector3 at, Quaternion rot, float gap, bool slippery = false)
    {
        rig?.Destroy();
        rig = new GripRig(at, rot, gap, slippery);
        yield return rig.Wait(0.1f);
    }

    /// <summary>The pads must sit on the part, not in it: the gap between them against how thick it really is.</summary>
    void Held(string what, float thick, float within = 0.001f)
    {
        Check(Mathf.Abs(rig.Gap - thick) < within && rig.Squeeze > 30f, $"grip on {what}: pads {Mm(rig.Gap)} apart on {Mm(thick)}, {F(rig.Squeeze)} N a finger");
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
            yield return rig.MoveBy(back * (drawer.travel - 0.01f), 0.15f);
            float slip = (rig.InPalm(drawer.PullPoint) - p0).magnitude;
            if (slippery) Check(drawer.Open < 0.003f, $"drawer: control, pads with no friction squeezing {F(sq)} N pull away: it stays shut ({Mm(drawer.Open)})");
            else
            {
                Check(drawer.Open > 0.32f && drawer.ControlState == "open", $"drawer: gripped ({F(sq)} N a finger) and pulled: open {Mm(drawer.Open)}, {Load}");
                Check(slip < 0.004f, $"drawer: the bar slipped {Mm(slip)} in the pads");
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
        yield return rig.MoveBy(Vector3.up * 0.16f);
        Check(tube.transform.position.y > c.position.y + 0.12f, $"tube: lifted out of the rack, {Load}");
        yield return Shot("tube_lift", c, new Vector3(-0.3f, 0.4f, -0.5f), new Vector3(-0.1f, 0.15f, 0));
        Vector3 off = rig.Target.position - tube.transform.position;
        Vector3 over = cache.HoleTop + off; over.y = rig.Target.position.y;
        yield return rig.MoveTo(over + c.right * 0.003f, down);           // 3 mm off: the foam's lead-in has to take it
        Trace("tube", () => V(c.InverseTransformPoint(tube.transform.position) * 1000) + $" tilt {F(Vector3.Angle(tube.transform.up, c.up))}");
        Vector3 to = cache.HoleTop + off + c.right * 0.003f; to.y = c.position.y + 0.008f + off.y;
        yield return rig.MoveTo(to, down, 0.08f);
        yield return rig.OpenBy(0.008f);
        float slip = (rig.InPalm(tube.GripPoint) - p0).magnitude;
        yield return rig.MoveBy(Vector3.up * 0.2f, 0.3f);
        Check(cache.Tube == tube, $"tube: 3 mm off the hole, in the cache ({cache.ControlState}); moved {Mm(slip)} in the pads by the end");

        // 3. the lid, gripped by its handle where it stands open, swung shut
        Quaternion lidRot = c.rotation * Quaternion.AngleAxis(cache.LidDeg, Vector3.right);
        var hr = Quaternion.LookRotation(lidRot * Vector3.down, lidRot * Vector3.right);
        Vector3 hp = cache.HandlePoint;
        yield return NewRig(hp + lidRot * Vector3.up * 0.08f, hr, 0.05f);
        yield return rig.MoveTo(hp, hr);
        yield return rig.Close();
        Held("the lid handle", 0.025f);
        yield return rig.Swing(cache.HingePoint, c.right, -cache.LidDeg);
        Check(cache.LidDeg < 1.5f && cache.ControlState == "shut with tube", $"lid: swung shut by its handle ({F(cache.LidDeg)} deg, {cache.ControlState}), {Load}");
        yield return rig.OpenBy(0.012f);
        yield return rig.MoveBy(Vector3.up * 0.1f, 0.3f);

        // 4. the lock's wing, from the front, turned a quarter clockwise
        var wr = Quaternion.LookRotation(c.forward, c.right);
        Vector3 wp = cache.WingPoint - c.forward * 0.012f;
        yield return NewRig(wp - c.forward * 0.06f, wr, 0.035f);
        yield return rig.MoveTo(wp, wr);
        yield return rig.Close();
        Held("the lock wing", 0.012f);
        yield return Shot("lock_grip", c, new Vector3(-0.25f, 0.22f, -0.35f), new Vector3(0, 0.08f, -0.05f));
        yield return rig.Swing(cache.WingPoint, c.forward, -92f);
        yield return rig.OpenBy(0.010f);
        yield return rig.MoveBy(-c.forward * 0.1f, 0.3f);
        Check(cache.Locked && cache.ControlState == "locked with tube", $"lock: wing turned {F(cache.LockDeg)} deg ({cache.ControlState}), {Load}");

        // 5. carried by the handle into the drawer
        var top = Quaternion.LookRotation(Vector3.down, c.right);
        hp = cache.HandlePoint;
        yield return NewRig(hp + Vector3.up * 0.08f, top, 0.05f);
        yield return rig.MoveTo(hp, top);
        yield return rig.Close();
        Held("the cache handle", 0.025f);
        p0 = rig.InPalm(cache.HandlePoint);
        yield return rig.MoveBy(Vector3.up * 0.12f);
        Check(cache.Locked && cache.LidDeg < 1.5f, $"cache: {F(cache.Mass)} kg lifted by its handle, the lid holds, {Load}");
        yield return Shot("cache_lift", c, new Vector3(-0.5f, 0.35f, -0.6f), new Vector3(0, 0.1f, 0));
        Quaternion turn = drawer.transform.rotation * Quaternion.Inverse(c.rotation);
        Vector3 arm = turn * (rig.Target.position - c.position);
        Quaternion tr = turn * rig.Target.rotation;
        Vector3 floor = drawer.PocketFloor + drawer.transform.right * 0.004f - drawer.transform.forward * 0.004f;   // 5.7 mm off
        yield return rig.MoveTo(new Vector3(rig.Target.position.x, floor.y + 0.28f + arm.y, rig.Target.position.z), rig.Target.rotation, 0.4f);
        Vector3 over2 = floor + Vector3.up * 0.28f + arm;
        yield return rig.MoveTo(over2, tr, Mathf.Max(0.4f, Vector3.Distance(rig.Target.position, over2) / 30f));    // 81 m on the URC site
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
        Vector3 at = drawer.transform.position - into * (drawer.Open + 0.012f + GripRig.PadL / 2 + 0.01f) + drawer.transform.up * 0.04f;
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
        Vector3 g = panel.LeverMid - t.forward * 0.006f;
        yield return NewRig(g - t.forward * 0.07f, rot, 0.04f);
        yield return rig.MoveTo(g, rot);
        yield return rig.Close();
        Held("the panel lever", 0.014f);
        yield return Shot("panel_grip", t, new Vector3(-0.35f, 0.2f, -0.5f), new Vector3(-0.08f, 0, -0.03f));
        yield return rig.MoveBy(-t.forward * 0.02f, 0.02f, () => rig.PeakForce > 35f);
        Check(panel.OpenDeg < 0.5f, $"panel: latched, pulled with {F(rig.PeakForce)} N: holds ({F(panel.OpenDeg)} deg)");
        yield return rig.MoveTo(g, rot); rig.ResetPeaks();
        yield return rig.Swing(panel.LeverPivot, t.forward, -90f);
        Check(!panel.Latched, $"panel: latch turned {F(panel.LatchDeg)} deg ({panel.ControlState}), {Load}");
        rig.ResetPeaks();
        yield return rig.Swing(panel.HingePoint, panel.HingeAxis, 92f, 30f);
        Check(panel.ControlState == "open", $"panel: pulled open by the lever, {F(panel.OpenDeg)} deg, {Load}");
        yield return rig.OpenBy(0.012f);
        yield return rig.MoveBy(-rig.Target.transform.forward * 0.1f, 0.3f);
        yield return rig.Wait(0.5f);
        Check(panel.ControlState == "open", $"panel: let go, it stays open ({F(panel.OpenDeg)} deg)");
        yield return Shot("panel_open", t, new Vector3(-0.55f, 0.35f, -0.9f), new Vector3(0, 0, -0.05f));
        rig.Destroy();
    }

    // ---- 8 ---------------------------------------------------------------------------------------------------------------
    IEnumerator Hose()
    {
        Transform c = hose.Coupler.transform;
        // the pads on the two arm lugs, from above
        Vector3 fwd = Vector3.ProjectOnPlane(c.forward, Vector3.up).normalized;
        var rot = Quaternion.LookRotation(Vector3.down, fwd);
        Vector3 g = c.TransformPoint(0, 0, -0.027f);
        Info($"coupler on the ground: lugs {F(Mathf.Asin(Mathf.Clamp(c.right.y, -1, 1)) * Mathf.Rad2Deg)} deg off level, nose {F(Mathf.Asin(Mathf.Clamp(c.forward.y, -1, 1)) * Mathf.Rad2Deg)} deg up, {F(Vector3.Distance(c.position, inlet.transform.position))} m from the inlet");
        yield return NewRig(g + Vector3.up * 0.1f, rot, 0.11f);
        yield return rig.MoveTo(g, rot);
        yield return rig.Close();
        Held("the coupler", CamLock.LugHalf * 2);
        Vector3 p0 = rig.InPalm(g);
        yield return Shot("hose_grip", c, new Vector3(0.35f, 0.35f, 0.35f), new Vector3(0, 0, -0.05f));
        yield return rig.MoveBy(Vector3.up * 0.25f, 0.15f);
        Check(c.position.y > g.y + 0.2f, $"hose: coupler gripped ({F(rig.Squeeze)} N) and lifted, {Load}");

        // in front of the inlet, facing it, 2 mm off
        Vector3 outward = inlet.transform.forward;
        void Aim(float gap, Vector3 error, out Vector3 p, out Quaternion q)
        {
            Quaternion want = Quaternion.LookRotation(-outward, Vector3.up), turn = want * Quaternion.Inverse(c.rotation);
            p = inlet.transform.position + outward * gap + error + turn * (rig.Target.position - c.position);
            q = turn * rig.Target.rotation;
        }
        Vector3 err = inlet.transform.right * 0.0014f + Vector3.up * 0.0014f;
        Aim(0.25f, Vector3.zero, out var p1, out var q1);
        yield return rig.MoveTo(new Vector3(rig.Target.position.x, p1.y, rig.Target.position.z), rig.Target.rotation, 0.3f);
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
        Check(inlet.Connected, $"hose: pushed on, {Mm(inlet.Depth)} deep of {Mm(CamLock.Seat)} ({inlet.ControlState}), {Mm(inlet.OffsetMm / 1000)} off, {F(inlet.TiltDeg)} deg tilt, {Load}");
        Info($"the coupler moved {Mm((rig.InPalm(c.TransformPoint(0, 0, -0.027f)) - p0).magnitude)} in the pads since the grip");
        yield return Shot("hose_on", inlet.transform, new Vector3(0.28f, 0.2f, 0.35f), new Vector3(0, 0, 0.03f));
        yield return rig.OpenBy(0.015f);
        yield return rig.MoveBy(Vector3.up * 0.12f, 0.3f);
        yield return rig.Wait(2f);
        Check(inlet.Connected, $"hose: let go, it stays on for 2 s ({inlet.ControlState}, {Mm(inlet.Depth)} deep, droops {F(inlet.TiltDeg)} deg)");
        yield return Shot("hose_let_go", inlet.transform, new Vector3(0.9f, 0.5f, 1.4f), new Vector3(0, -0.25f, 0.4f));

        g = c.TransformPoint(0, 0, -0.027f);
        rot = Quaternion.LookRotation(-c.up, c.forward);       // square to how it hangs: the hose rolls it a little on the round plug
        yield return rig.MoveTo(g, rot);
        yield return rig.Close();
        Held("the coupler on the plug", CamLock.LugHalf * 2);
        yield return rig.MoveBy(outward * 0.10f, 0.05f);
        Check(inlet.ControlState == "free", $"hose: pulled off again ({inlet.ControlState}), {Load}");
        rig.Destroy();
    }

    // ---- sweep (only when named) ---------------------------------------------------------------------------------------------
    /// <summary>How far off can the coupler be and still go on? Grips it once, then tries offsets and tilts.</summary>
    IEnumerator Sweep()
    {
        Transform c = hose.Coupler.transform;
        Vector3 outward = inlet.transform.forward;
        foreach (var (mm, deg) in new[] { (0f, 0f), (1f, 0f), (2f, 0f), (3f, 0f), (4f, 0f), (5f, 0f), (6f, 0f), (7f, 0f), (0f, 2f), (0f, 4f), (0f, 6f), (2f, 2f), (2f, 4f) })
        {
            Vector3 g = c.TransformPoint(0, 0, -0.027f);
            var rot = Quaternion.LookRotation(Vector3.down, Vector3.ProjectOnPlane(c.forward, Vector3.up).normalized);
            if (rig == null || rig.Squeeze < 5)
            {
                yield return NewRig(g + Vector3.up * 0.1f, rot, 0.11f);
                yield return rig.MoveTo(g, rot); yield return rig.Close(); yield return rig.MoveBy(Vector3.up * 0.25f, 0.2f);
            }
            Quaternion want = Quaternion.LookRotation(-outward, Vector3.up) * Quaternion.Euler(-deg, 0, 0);
            for (int pass = 0; pass < 3; pass++)
            {
                Quaternion turn = want * Quaternion.Inverse(c.rotation);
                Vector3 p = inlet.transform.position + outward * (pass == 0 ? 0.2f : 0.02f) + Vector3.up * (mm * 0.001f) + turn * (rig.Target.position - c.position);
                yield return rig.MoveTo(p, turn * rig.Target.rotation, 0.25f);
            }
            rig.ResetPeaks();
            yield return rig.MoveBy(-outward * 0.065f, 0.05f, () => inlet.Depth > CamLock.Seat - 0.0005f || rig.PeakForce > 70f);
            Info($"sweep: {F(mm)} mm up, {F(deg)} deg nose up: {(inlet.Connected ? "goes on" : "JAMS")} ({Mm(inlet.Depth)} deep), {Load}");
            yield return rig.MoveBy(outward * 0.12f, 0.15f);
        }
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
            yield return rig.MoveTo(hp, rot);
            yield return rig.Close();
            Held("the handle", 0.025f);
            Vector3 p0 = rig.InPalm(c.HandlePoint);
            Trace("lift", () => $"up {Mm(c.transform.position.y - y0)}, palm up {Mm(rig.Palm.position.y - hp.y)}");
            yield return rig.MoveBy(Vector3.up * 0.2f, 0.15f);
            yield return rig.Wait(1f);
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
        Vector3 g = lever.TransformPoint(0, 0.085f, -0.016f);
        Info($"valve before: {F(valve.Position)} deg ({valve.ControlState}), lever {V(lever.up)}");
        yield return NewRig(g - t.forward * 0.06f, rot, 0.05f);
        Trace("valve", () => $"lever {V(lever.up)} {F(valve.Position)} deg, palm {V(t.InverseTransformPoint(rig.Palm.position) * 1000)} gap {Mm(rig.Gap)}");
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
        g = t.position - t.forward * 0.032f;
        yield return NewRig(g - t.forward * 0.05f, rot, 0.035f);
        Trace("selector", () => $"{F(sel.Position)} deg, palm {V(t.InverseTransformPoint(rig.Palm.position) * 1000)} gap {Mm(rig.Gap)}");
        yield return rig.MoveTo(g, rot);
        yield return rig.Close();
        Held("the selector bar", sel.diameter * 0.000225f);
        yield return rig.Swing(t.position, t.forward, -90f);
        yield return rig.OpenBy(0.01f);
        yield return rig.MoveBy(-t.forward * 0.06f, 0.3f);
        Check(sel.Detent == 2, $"selector: bar gripped and turned two steps ({sel.ControlState}, {F(sel.Position)} deg), {Load}");

        // closed fingers push a button in and a toggle up
        var button = root.GetComponentsInChildren<PushButton>().First(x => x.ControlName == "button_green");
        var toggle = root.GetComponentsInChildren<ToggleSwitch>().First(x => x.ControlName == "switch_1");
        t = button.transform;
        rot = Quaternion.LookRotation(t.forward, t.right);
        g = t.position - t.forward * 0.05f;
        yield return NewRig(g - t.forward * 0.03f, rot, 0);
        int before = button.Presses; float deepest = 0;
        rig.OnStep = () => deepest = Mathf.Max(deepest, button.TravelMm);
        rig.ResetPeaks();
        yield return rig.MoveBy(t.forward * 0.06f, 0.03f, () => button.Down && rig.PeakForce > 8f);
        bool down = button.Down; string load = Load;
        yield return rig.MoveBy(-t.forward * 0.06f, 0.1f);
        Check(down && button.Presses == before + 1 && !button.Down, $"button: pushed by the fingertips ({F(deepest)} mm of {F(button.travel)}), pressed {button.Presses - before} time(s), {load}");

        t = toggle.transform; bool was = toggle.On;
        rot = Quaternion.LookRotation(t.forward, t.right);
        Vector3 under = t.position - t.forward * (GripRig.PadL / 2 + 0.012f) - t.up * (toggle.On ? -0.045f : 0.045f);
        yield return NewRig(under - t.forward * 0.05f, rot, 0);
        yield return rig.MoveTo(under, rot);
        rig.ResetPeaks();
        yield return rig.MoveBy(t.up * (was ? -0.045f : 0.045f), 0.05f, () => toggle.On != was);
        load = Load;
        yield return rig.MoveBy(-t.forward * 0.08f, 0.2f);
        yield return rig.Wait(0.2f);
        Check(toggle.On != was, $"toggle: pushed over by the fingertips ({(was ? "on" : "off")} -> {toggle.ControlState}), {load}");
        rig.Destroy();
    }

    // ---- pictures ----------------------------------------------------------------------------------------------------------
    IEnumerator Shot(string name, Transform frame, Vector3 from, Vector3 at)
    {
        if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) yield break;
        yield return new WaitForEndOfFrame();
        if (cam == null)
        {
            cam = new GameObject("Servicing test camera").AddComponent<Camera>();
            cam.enabled = false; cam.nearClipPlane = 0.02f; cam.farClipPlane = 2000; cam.fieldOfView = 45;
            if (Camera.main != null) { cam.clearFlags = Camera.main.clearFlags; cam.backgroundColor = Camera.main.backgroundColor; }
        }
        var yaw = Quaternion.LookRotation(Vector3.ProjectOnPlane(frame.forward, Vector3.up), Vector3.up);
        cam.transform.position = frame.position + yaw * from;
        cam.transform.LookAt(frame.position + yaw * at, Vector3.up);
        const int w = 1280, h = 800;
        var rt = new RenderTexture(w, h, 24) { antiAliasing = 4 };
        var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
        cam.targetTexture = rt; cam.Render();
        RenderTexture.active = rt; tex.ReadPixels(new Rect(0, 0, w, h), 0, 0); tex.Apply(); RenderTexture.active = null;
        File.WriteAllBytes(Path.Combine(dir, $"svc_{++shots:00}_{name}.jpg"), tex.EncodeToJPG(90));
        cam.targetTexture = null; rt.Release(); Destroy(tex);
    }
}
