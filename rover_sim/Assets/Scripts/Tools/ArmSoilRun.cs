using System;
using System.Collections;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEngine;

/// <summary>
/// The rover's own arm moving soil, with pictures: closed fingers pushed in and pulled out, dragged through it, and opened, put in
/// and closed as for picking something up. Starts itself when a player runs with
///   rover_sim.x86_64 -batchmode --world SoilYard --rover chassis2026 --rover-config arm --rosbridge-url ws://192.0.2.1:9 --arm-soil &lt;dir&gt;
///     [--arm-soil-at x,z] [--arm-soil-depth 0.04] [--arm-soil-film 10]
/// (-nographics: numbers only). It starts where the world puts the rover (the sand lane in SoilYard); --arm-soil-at puts it elsewhere
/// first (the other lanes: x = -12 hardpack, 0 bentonite, 12 gravel, 24 slickrock). --arm-soil-film: that many pictures a second of it all.
/// Where the soil pushes back (not with <c>--no-soil-push</c>), how hard, too: <see cref="SoilPushChecks"/>.
/// Logs PASS / FAIL lines; exit code 1 if any failed.
/// Multiplayer (<c>--net-host ... --arm-soil-net</c>): waits for a client, measures the soil tiles sent (idle, while dragging), skips the
/// last part (soil quality changes, breaking, FIX ARM) and writes the soil round the spot and where the props lie to
/// <c>dir/net_soil_host.txt</c>, then stays until the client has left; the client compares (<see cref="NetTestRunner"/>, <c>--net-test-soil dir</c>).
/// </summary>
public class ArmSoilRun : MonoBehaviour
{
    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static float F(string n, float def) => float.TryParse(Arg(n), NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ? v : def;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot() { if (Arg("--arm-soil") != null) TitleScreen.DeferIfTitle(() => new GameObject("Arm in soil run").AddComponent<ArmSoilRun>()); }

    static readonly bool Net = Array.IndexOf(Environment.GetCommandLineArgs(), "--arm-soil-net") >= 0;
    Vector3 hammerAt = new Vector3(float.NaN, 0, 0), furrowAt;
    string dir; Camera cam; int shots, frames, fails; float radius = 0.6f; MountedRig rig; Vector3 spot; Quaternion view; float filmNext, film;
    static void Info(string s) => Debug.Log("[ArmSoil]      " + s);
    void Check(bool ok, string s) { if (!ok) fails++; Debug.Log($"[ArmSoil] {(ok ? "ok  " : "FAIL")} {s}"); }
    static string Mm(float m) => (m * 1000).ToString("0.0", CultureInfo.InvariantCulture) + " mm";

    IEnumerator Start()
    {
        dir = Arg("--arm-soil"); Directory.CreateDirectory(dir);
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;
        yield return null; yield return null;
        var mc = FindObjectOfType<MotorController>(); var w = SoilWorld.Instance;
        if (mc == null || w == null) { Debug.LogError("[ArmSoil] no rover or no soil in this world"); Application.Quit(1); yield break; }
        var body = mc.GetComponentsInChildren<ArticulationBody>().First(b => b.isRoot);
        var toHeading = Quaternion.Inverse(Quaternion.Inverse(mc.transform.root.rotation) * body.transform.rotation);
        if (Arg("--arm-soil-at") != null)
        {
            // before it has driven, when TeleportRoot is safe
            var xz = Arg("--arm-soil-at").Split(',').Select(v => float.Parse(v, CultureInfo.InvariantCulture)).ToArray();
            Vector3 p = body.transform.position; float up = p.y - w.FindBase(p.x, p.z).BaseHeight(p.x, p.z);
            body.TeleportRoot(new Vector3(xz[0], w.FindBase(xz[0], xz[1]).BaseHeight(xz[0], xz[1]) + up + 0.1f, xz[1]), body.transform.rotation);
            body.velocity = body.angularVelocity = Vector3.zero;
        }
        yield return ArmRig.Measure();
        for (int i = 0; i < 800; i++) yield return new WaitForFixedUpdate();      // the rover settles
        if (Net) yield return NetJoined();
        var payload = mc.GetComponentInParent<RoverPayload>() ?? mc.GetComponentInChildren<RoverPayload>() ?? FindObjectOfType<RoverPayload>();
        var arm = payload != null && payload.Arm != null ? payload.Arm.GetComponent<ArmController>() : null;
        if (arm == null) { Debug.LogError("[ArmSoil] this rover has no arm (--rover chassis2026 --rover-config arm)"); Application.Quit(1); yield break; }
        Quaternion heading = Quaternion.Euler(0, (body.transform.rotation * toHeading).eulerAngles.y, 0);
        rig = new MountedRig(arm); film = F("--arm-soil-film", 0);
        rig.OnStep = () => { if (film > 0 && Time.fixedTime >= filmNext) { filmNext = Time.fixedTime + 1 / film; Save($"film_{++frames:0000}", 960, 600); } };

        // a spot ahead of the rover it can work at, pads pointing down
        Transform baseT = arm.GetComponentsInChildren<ArticulationBody>().First(b => b.name == "link_0").transform;
        // where the soil pushes back the arm gives: to push with 80 N, or drag 5 cm deep, it is sent 2-3 cm further down than it gets
        double[] q = null; string how = ""; float deepest = 0.04f; float depth = F("--arm-soil-depth", 0.04f); Vector3 drag = default; Quaternion down = default;
        bool mixed = false;       // only if there is no spot with one kind of soil (the URC site, from where the rover starts)
        foreach (var (any, sent, ahead, across) in new[] { false, true }.SelectMany(any => (SoilTools.PushBack ? new[] { 0.08f, 0.06f, 0.04f } : new[] { 0.04f }).SelectMany(s => new[] { 0f, -0.1f, 0.1f, -0.2f, 0.2f }.SelectMany(x => new[] { 0.65f, 0.6f, 0.7f, 0.55f }.Select(z => (any, s, z, x))))))
        {
            deepest = sent;
            foreach (int turn in new[] { 0, 90 })
            {
                q = null;
                spot = baseT.position + heading * new Vector3(across, 0, ahead); spot.y = w.SurfaceHeight(spot);
                // no stones where it goes into the ground
                var lies = new[] { (0f, 0f), (0f, 0.1f), (0.13f, 0f), (-0.1f, -0.11f), (-0.03f, -0.11f), (0.04f, -0.11f), (0.11f, -0.11f) }
                    .SelectMany(o => Physics.OverlapSphere(spot + heading * new Vector3(o.Item1, 0, o.Item2), 0.05f, ~0, QueryTriggerInteraction.Ignore))
                    .FirstOrDefault(c => !(c is TerrainCollider) && c.GetComponentInParent<RoverPayload>() == null && c.gameObject.layer != 14);
                if (lies != null) { how = $"{lies.name} lies there"; continue; }
                // one kind of soil (where two meet is fine for the arm, not for comparing numbers)
                var one = w.FindBase(spot.x, spot.z).SpecAt(spot.x, spot.z);
                if (new[] { (0.16f, 0.14f), (-0.14f, 0.14f), (0.16f, -0.15f), (-0.14f, -0.15f), (0f, -0.15f) }.Any(o => { Vector3 c = spot + heading * new Vector3(o.Item1, 0, o.Item2); return w.FindBase(c.x, c.z)?.SpecAt(c.x, c.z) != one; })) { how = "two soils meet there"; if (!any) continue; mixed = true; } else mixed = false;
                // the grip frame: z down, x (the way the fingers close) across the rover, or along it
                down = Quaternion.LookRotation(Vector3.down, heading * (turn == 0 ? Vector3.forward : Vector3.right));
                q = rig.Plan(spot + Vector3.up * 0.12f, down, spot.y, out how);
                // and everywhere else it will be sent: the furrow nearer the rover, the pick-up further out, the pokes beside it
                foreach (var (x, z, h) in new[] { (-0.1f, -0.11f, -sent), (0.1f, -0.11f, -sent), (0f, 0f, -sent), (0.2f, -0.11f, 0.2f), (0f, 0.1f, -0.03f), (0f, 0.1f, 0.12f), (0.13f, 0f, 0.14f), (0.13f, 0f, -0.04f) })
                    if (q != null && rig.Plan(spot + heading * new Vector3(x, h, z), down, spot.y + Mathf.Min(0, h + 0.04f), out how) == null) q = null;
                if (q != null) break;
            }
            if (q != null) { Info($"{mc.transform.root.name} on {w.FindBase(spot.x, spot.z).SpecAt(spot.x, spot.z)?.name}, the arm's base {Mm(baseT.position.y - spot.y)} over the ground, works {ahead:0.00} m ahead of it, {across:0.00} to the right, down to {Mm(deepest)} under the ground: {how}"); break; }
        }
        if (q == null) { Check(false, "the arm reaches no spot on the ground ahead of the rover: " + how); Finish(); yield break; }
        view = heading; drag = down * Vector3.right; if (Vector3.Dot(drag, heading * Vector3.right) < 0) drag = -drag;
        var spec = w.FindBase(spot.x, spot.z).SpecAt(spot.x, spot.z);

        yield return Shot("rover", spot + view * new Vector3(1.9f, 1.1f, 0.9f), spot + view * new Vector3(0, 0.25f, -0.45f));
        yield return rig.Go(q);
        yield return rig.Close();
        float tipOff = ArmRig.TipAhead;
        Vector3 Above(float x, float h) => spot + drag * x + Vector3.up * (h + tipOff);
        yield return rig.MoveTo(Above(0, 0.06f), down, 0.1f); rig.Tare();
        Info($"pads {Mm(rig.Off)} from where they were sent");
        var parts = arm.GetComponent<ArmInSoil>().Parts;
        Info("parts: " + string.Join(", ", parts.Select(p => $"{p.name} {p.Tool?.Points ?? 0} points")) + $", made in {SoilTools.MakeTicks * 1e3 / System.Diagnostics.Stopwatch.Frequency:0.0} ms");
        // only what the gripper moves: the wheels, settling into their ruts, stay outside
        float wheel = mc.GetComponentsInChildren<DriveWheel>().Min(d => Vector3.ProjectOnPlane(d.transform.position - spot, Vector3.up).magnitude);
        radius = Mathf.Min(0.6f, wheel - 0.15f);
        Info($"rover at {body.transform.position.ToString("F2")}, spot {spot.ToString("F2")}, nearest wheel {wheel:0.00} m away: soil counted within {radius:0.00} m");
        double v0 = Volume(), c0 = SoilTools.Get().Soil.Compacted;
        yield return Shot("over_it", Cam(0, 0.42f), spot + Vector3.up * 0.03f);

        {
            Vector3 b0 = baseT.position; float rock = 0; var was = rig.OnStep; rig.OnStep = () => { was(); rock = Mathf.Max(rock, (baseT.position - b0).magnitude); };
            yield return rig.Wait(2f); rig.OnStep = was;
            Info($"hovering for 2 s, the arm's base moves {rock * 1000:0.000} mm (the rover on its wheels)");
        }
        // 1. pushed in and pulled out
        bool gives = spec != null && spec.deformable, pushes = gives && SoilTools.PushBack && SoilTools.On;
        var push = new SoilPushChecks(rig, arm, spec, spec != null ? spec.name : "ground", false, Check, Info) { Mixed = mixed };
        if (mixed) Info("two soils meet where it works: the drag is only logged");
        rig.ResetPeaks();
        if (pushes) yield return push.In(spot); else yield return rig.MoveTo(Above(0, -depth), down, 0.05f, () => rig.PeakForce > 80);
        float deep = spot.y - Lowest(parts), peak = rig.PeakForce;
        Info($"pushed {Mm(deep)} in, {peak:0} N; {string.Join(", ", parts.Where(p => p.Tool != null && p.Tool.Soil.inSoil).Select(p => $"{p.name} {Mm(p.Tool.Soil.Depth)} deep"))}");
        yield return Shot("in", Cam(0, 0.42f), spot + Vector3.up * 0.02f);
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "--arm-soil-toggle") >= 0) yield return Toggle(arm, gives);
        if (pushes) { yield return push.Out(0.08f); push.Unbroken("pushing it in"); } else yield return rig.MoveTo(Above(0, 0.08f), down, 0.08f);
        yield return Shot("print", Cam(0, 0.4f), spot);
        float dent = Dent(spot, 0.06f, out float rim);
        Check(!gives || deep < 0.008f || dent > 0.4f * deep, $"the print: {Mm(dent)} deep, rim {Mm(rim)} high, after going {Mm(deep)} in");

        // 2. dragged 20 cm, beside it
        const float len = 0.2f; Vector3 fwd = heading * Vector3.forward * 0.11f;
        Vector3 At(float x, float h) => Above(x, h) - fwd;
        yield return rig.MoveTo(At(-len / 2, 0.06f), down, 0.1f);
        rig.ResetPeaks();
        if (pushes) yield return push.Down(At(-len / 2, 0), drag * len, SoilPushChecks.DragDepth, spec != null && spec.name.Contains("Sand") ? 110 : SoilPushChecks.Push, false);
        else
        {
            yield return rig.MoveTo(At(-len / 2, -depth * 0.85f), down, 0.05f, () => rig.PeakForce > 60);
            // no push back: off the hard layer under the soil. Dragged along pressed onto that, its friction stalls the base motor
            if (rig.Force.y > 20) yield return rig.MoveTo(rig.PalmPos + Vector3.up * 0.002f, down, 0.02f);
        }
        long t0 = SoilTools.Ticks, n0 = SoilTools.Steps, all0 = SoilWorld.SoilTicks; float from = Time.fixedTime; rig.ResetPeaks();
        float went = 0; int wentN = 0;      // how deep the tips really are in the middle of it
        var film0 = rig.OnStep; var path = new System.Text.StringBuilder(); int every = 0; var ais = arm.GetComponent<ArmInSoil>();
        rig.OnStep = () =>
        {
            film0();
            float along = Vector3.Dot(rig.PalmPos - spot, drag), l = Lowest(parts);
            if (along > -0.03f && along < 0.05f && !float.IsInfinity(l)) { went += spot.y - l; wentN++; }
            if (every++ % 200 == 0) path.Append($" [{Vector3.Dot(rig.TargetPos - spot, drag) * 1000:0}/{Vector3.Dot(rig.PalmPos - spot, drag) * 1000:0}: aim {(spot.y - rig.TargetPos.y + tipOff) * 1000:0} tips {(spot.y - rig.PalmPos.y + tipOff) * 1000:0} hard {ais.Depth * 1000:0} mm, {rig.Force.ToString("0")} N, lost {string.Join(",", Enumerable.Range(0, 6).Select(i => arm.Drive(i).lostSteps))}]");
        };
        long soil0 = SoilBytes; float real0 = Time.realtimeSinceStartup;
        if (pushes) yield return push.Along(drag, len); else yield return rig.MoveBy(drag * len, 0.05f);        // as deep as it got
        if (Net) Info($"net: soil tiles sent while dragging: {(SoilBytes - soil0) / 1024.0 / Mathf.Max(0.01f, Time.realtimeSinceStartup - real0):0.00} KB/s ({(SoilBytes - soil0) / 1024.0:0.0} kB in {Time.realtimeSinceStartup - real0:0.0} s real, {Time.fixedTime - from:0.0} s sim)");
        furrowAt = spot - fwd;
        rig.OnStep = film0; went /= Mathf.Max(1, wentN);
        Info("along the drag, wanted/real mm:" + path);
        float ms = (float)((SoilTools.Ticks - t0) * 1000.0 / System.Diagnostics.Stopwatch.Frequency), steps = (Time.fixedTime - from) / Time.fixedDeltaTime;
        Info($"dragged 20 cm, {rig.PeakForce:0} N at most; moving the soil took {ms / steps:0.000} ms per physics step ({ms / Math.Max(1, SoilTools.Steps - n0):0.000} per soil step), wheels {(float)((SoilWorld.SoilTicks - all0) * 1000.0 / System.Diagnostics.Stopwatch.Frequency) / steps - ms / steps:0.000}");
        yield return Shot("dragged", Cam(0, 0.5f) - fwd, spot - fwd);
        if (pushes) yield return push.Out(0.1f, 12); else yield return rig.MoveTo(At(len / 2, 0.1f), down, 0.08f);
        yield return rig.MoveTo(At(len / 2 + 0.1f, 0.2f), down, 0.15f);
        yield return Shot("furrow", Cam(0, 0.5f) - fwd, spot - fwd);
        yield return Shot("furrow_top", spot - fwd + Vector3.up * 0.55f - heading * Vector3.forward * 0.12f, spot - fwd);
        float low = 0, high = 0; for (float x = -0.03f; x <= 0.05f; x += 0.01f) { low += Dent(spot - fwd + drag * x, 0.012f, out _) / 9; }
        Dent(spot - fwd + drag * (len / 2 + 0.03f), 0.06f, out high);
        Check(!gives || (deep < 0.008f || wentN > 0 && (went < 0.008f || low > 0.4f * went && high > 0.3f * went)), $"the furrow: {Mm(low)} deep in the middle after tips {Mm(went)} deep, the heap at its end {Mm(high)} high");

        // 3. open, in, closed, out: as round an object
        Vector3 side = heading * Vector3.forward * 0.1f;
        yield return rig.MoveTo(Above(0, 0.08f) + side, down, 0.12f);
        Check(rig.Off < 0.015f, $"over the pick-up, {Mm(rig.Off)} from where it was sent");
        yield return rig.OpenBy(0.04f);
        rig.ResetPeaks();
        yield return rig.MoveTo(Above(0, -0.025f) + side, down, 0.05f, () => rig.PeakForce > 80);
        float lowest = spot.y - Lowest(parts);
        yield return Shot("open", Cam(0, 0.4f) + side, spot + side);
        yield return rig.Close();
        yield return Shot("closed", Cam(0, 0.4f) + side, spot + side);
        yield return rig.MoveTo(Above(0, 0.1f) + side, down, 0.08f);
        dent = Dent(spot + side, 0.07f, out rim);
        Check(!gives || lowest < 0.008f || dent > 0.4f * lowest, $"where it closed on nothing, {Mm(lowest)} in: {Mm(dent)} deep, {Mm(rim)} high");
        yield return Shot("picked", Cam(0, 0.4f) + side, spot + side);
        yield return rig.MoveTo(Above(0.13f, 0.12f), down, 0.15f);
        yield return Shot("all", spot + view * new Vector3(0.55f, 0.75f, 0.75f), spot);
        yield return rig.Wait(1f);
        double err = (Volume() - v0 + SoilTools.Get().Soil.Compacted - c0) * 1e6;
        Check(Math.Abs(err) < 1, $"all that soil is still there: {err:+0.00;-0.00} cm3 of {SoilTools.Get().Soil.Moved * 1e6:0} moved ({(SoilTools.Get().Soil.Compacted - c0) * 1e6:0.0} cm3 pressed together)");
        Check(!arm.GetComponent<ArmBreakage>().AnyBroken, "nothing broke");
        t0 = SoilTools.Ticks; n0 = SoilTools.Steps; float moved = (float)SoilTools.Get().Soil.Moved; yield return rig.Wait(1f);
        Info($"hovering 12 cm up: {(SoilTools.Ticks - t0) * 1e6 / System.Diagnostics.Stopwatch.Frequency / Math.Max(1, SoilTools.Steps - n0):0.0} us per soil step, {(SoilTools.Get().Soil.Moved - moved) * 1e6:0.0} cm3 still moving");
        if (SoilProp.On && SoilTools.Moves) yield return Hammer(arm, down);
        if (Net) { yield return NetDump(); Finish(); yield break; }
        yield return Changes(arm, down, Above(0.13f, 0.06f));
        Finish();
    }

    /// <summary>The soil quality changed, a finger broken off, a new arm: does the gripper still leave marks?</summary>
    IEnumerator Changes(ArmController arm, Quaternion down, Vector3 over)
    {
        var w = SoilWorld.Instance; var was = w.quality; float tipOff = ArmRig.TipAhead;
        IEnumerator Poke(string what, Vector3 at)
        {
            yield return rig.MoveTo(at + Vector3.up * 0.06f, down, 0.15f);
            if (rig.Off > 0.015f) { Check(false, $"{what}: the arm is {Mm(rig.Off)} from where it was sent"); yield break; }
            double m0 = SoilTools.Get().Soil.Moved; rig.ResetPeaks(); float low = float.MaxValue, ground = SoilPushChecks.Ground(at);
            rig.OnStep = () => low = Mathf.Min(low, Lowest(arm.GetComponent<ArmInSoil>().Parts));
            // down until it is 2 cm in, or the ground holds it (the wrist may have lost steps: how far down that is isn't known)
            yield return rig.MoveTo(new Vector3(at.x, spot.y + tipOff - 0.08f, at.z), down, 0.05f, () => rig.PeakForce > 60 || ground - low > 0.02f);
            rig.OnStep = null;
            float tips = rig.PalmPos.y - tipOff - ground;
            // no push back, firm ground (gravel): the hard layer holds it before the tips are in the soil at all
            bool held = !SoilTools.PushBack && low > ground + 0.01f && rig.PeakForce > 60 && Mathf.Abs(tips) < 0.015f;
            if (held) low = ground;
            yield return rig.MoveTo(at + Vector3.up * 0.06f, down, 0.15f);
            float dent = Dent(at, 0.05f, out _);
            float cm3 = (float)(SoilTools.Get().Soil.Moved - m0) * 1e6f;
            Check(low < ground + 0.01f && (ground - low < Mathf.Max(0.008f, w.Field.cell / 2) || cm3 > 0 && dent > 0.3f * (ground - low)), $"{what}: {w.Field.cell * 1000:0} mm cells, {string.Join(" + ", arm.GetComponent<ArmInSoil>().Parts.Select(p => $"{p.name} {p.Tool?.Points ?? 0}"))} points, in {Mm(ground - low)} {(held ? $", held at the surface (tips {Mm(tips)} over it)" : "")}, dent {Mm(dent)}, {cm3:0} cm3 moved");
        }
        yield return rig.Close();
        // pushed against firm ground its motors lost steps and it drifted into another posture: start from a fresh plan
        var plan = rig.Plan(over + Vector3.up * 0.06f, down, spot.y, out string how, true);
        if (plan == null) { Check(false, "no posture for the last part: " + how); yield break; }
        yield return rig.Go(plan);
        yield return rig.Wait(0.5f); rig.Tare();        // (what the joints feel depends on the posture)
        Info("for the last part: " + how);
        foreach (var q in new[] { SoilQuality.Low, SoilQuality.Medium, SoilQuality.High })
        {
            w.SetQuality(q); yield return rig.Wait(0.5f);
            yield return Poke("soil quality " + q, over);
        }
        w.SetQuality(was); yield return rig.Wait(0.5f);
        // the rover lifted 5 cm and dropped with the gripper in the soil, as FIX CHASSIS does: that is no motion through the soil
        var arms = arm.GetComponent<ArmBreakage>(); var root = ArticulationMemory.Root(arm.Joint(0)); float most = 0;
        yield return rig.MoveTo(over + Vector3.up * 0.06f, down, 0.15f);
        rig.ResetPeaks(); yield return rig.MoveTo(new Vector3(over.x, spot.y + tipOff - 0.06f, over.z), down, 0.03f, () => arm.GetComponent<ArmInSoil>().SoilForce.magnitude > 40);
        float before = arm.GetComponent<ArmInSoil>().SoilForce.magnitude; arms.ResetPeaks();
        root.TeleportRoot(root.transform.position + Vector3.up * 0.06f, root.transform.rotation); root.velocity = root.angularVelocity = Vector3.zero; arms.Moved();
        rig.OnStep = () => most = Mathf.Max(most, arm.GetComponent<ArmInSoil>().SoilForce.magnitude);
        yield return rig.Wait(1.5f); rig.OnStep = null;
        Check(!arms.AnyBroken, $"the rover lifted 6 cm and dropped with the gripper in the soil: {before:0} N before, {most:0} N at most as it lands, nothing breaks (most loaded {arms.links.Max(l => l.peak) * 100:0} %)");
        // a finger breaks off with the arm bent and the gripper pushed into the soil: the rest of it holds, in the soil too
        var b = arm.GetComponent<ArmBreakage>(); int Parts(Component a) => a.GetComponent<ArmInSoil>().Parts.Count;
        yield return rig.MoveTo(over + Vector3.up * 0.06f, down, 0.15f);
        rig.ResetPeaks(); yield return rig.MoveTo(new Vector3(over.x, spot.y + tipOff - 0.06f, over.z), down, 0.03f, () => arm.GetComponent<ArmInSoil>().SoilForce.magnitude > 40);
        Vector3 was0 = rig.PalmPos; float force = arm.GetComponent<ArmInSoil>().SoilForce.magnitude;
        b.Break(b.links.First(l => l.name == "finger_left"));
        yield return rig.Wait(1.5f);
        Check(b.links.Count(l => l.broken) == 1 && (rig.PalmPos - was0).magnitude < 0.03f, $"a finger broken off while {force:0} N push on the gripper: {b.links.Count(l => l.broken)} part(s) off, the hand moved {Mm((rig.PalmPos - was0).magnitude)}, the soil now gives {arm.GetComponent<ArmInSoil>().SoilForce.magnitude:0} N");
        Check(Parts(b) == 3 && !b.GetComponent<ArmInSoil>().Parts.Any(p => p.name == "finger_left"), $"the soil works with {string.Join(", ", b.GetComponent<ArmInSoil>().Parts.Select(p => p.name))}");
        yield return rig.MoveTo(over + Vector3.up * 0.1f, down, 0.1f);
        var fresh = b.Repair();
        for (int i = 0; i < 300; i++) yield return new WaitForFixedUpdate();
        Check(fresh.gameObject != arm && Parts(fresh) == 4 && SoilTools.Get().Count <= 4 && !fresh.AnyBroken, $"after FIX ARM: {Parts(fresh)} parts on the new arm, {SoilTools.Get().Count} in the soil's list (the old arm's are gone)");
    }

    /// <summary>The rock pick hammer lies on the ground, 10 cm further out: the rover's own arm picks it up by the shank, the fingertips 2 cm in the soil, and lays it down.</summary>
    IEnumerator Hammer(ArmController arm, Quaternion down)
    {
        Vector3 ahead = view * Vector3.forward, g = spot + ahead * 0.1f, close = down * Vector3.right, along = Vector3.Cross(close, Vector3.up).normalized;
        if (Vector3.Dot(along, ahead) < 0) along = -along;      // its head away from the rover
        const float up = 0.19f;                                 // m up the handle: the shank, near its centre of mass
        float yaw = Vector3.SignedAngle(Vector3.ProjectOnPlane(RockPickHammer.Lying(0) * Vector3.up, Vector3.up), along, Vector3.up);
        // pushed against firm ground its motors lost steps and it drifted into another posture: start from a fresh plan (as in Changes)
        var plan = rig.Plan(g + Vector3.up * (0.12f + ArmRig.TipAhead), down, g.y, out string how, true);
        if (plan == null) { Check(false, "no posture for the hammer: " + how); yield break; }
        yield return rig.Go(plan); yield return rig.Wait(0.5f); rig.Tare();
        // somebody stands by and watches
        var who = FindObjectOfType<AstronautController>();
        if (who != null)
        {
            Vector3 at = spot + view * new Vector3(-1.15f, 0, 0.55f), look = g - at; at.y = SoilWorld.Instance.SurfaceHeight(at) + 0.02f;
            who.Teleport(at, Mathf.Atan2(look.x, look.z) * Mathf.Rad2Deg);
            int i = who.Hotbar != null ? who.Hotbar.items.FindIndex(it => it is CommandDeviceItem) : -1; if (i >= 0) who.Hotbar.Select(i);
        }
        var rot = RockPickHammer.Lying(yaw); g.y = SoilWorld.Instance.SurfaceHeight(g); hammerAt = g;
        var h = HammerItem.Make("Hammer (for the rover's arm)", g - rot * Vector3.up * up + Vector3.up * (RockPickHammer.LyingHeight + 0.01f), rot);
        for (int i = 0; i < 10 && (i < 2 || !h.Body.IsSleeping()); i++) yield return rig.Wait(0.5f);
        var sp = h.GetComponent<SoilProp>();
        Vector3 Grip() => h.transform.TransformPoint(0, up, 0);
        Check(h.Body.IsSleeping() && h.OnGround && !h.Lifted, $"the hammer lies there, asleep {h.Body.IsSleeping()} ({h.Body.velocity.magnitude * 1000:0.0} mm/s, presses with {sp?.Load ?? 0:0.0} N, the soil carries {sp?.Carries ?? 0:0.0})");
        yield return Shot("hammer_lies", Cam(0, 0.6f) + ahead * 0.1f, g);
        yield return rig.OpenBy(Mathf.Max(0, 0.04f - rig.Gap / 2));
        rig.ResetPeaks(); var arms = arm.GetComponent<ArmBreakage>(); arms.ResetPeaks();
        Vector3 p = Grip(); float ground = g.y;
        // 2 cm in, or onto firm ground: no harder than it takes to know that it is (leaning on it the motors lose steps and the fingers come down beside the balance point)
        yield return rig.MoveTo(new Vector3(p.x, ground - 0.02f + ArmRig.TipAhead, p.z), down, 0.05f, () => rig.PeakForce > (rig.PalmPos.y - ArmRig.TipAhead > ground - 0.005f ? 25 : 80));
        float inBy = ground - (rig.PalmPos.y - ArmRig.TipAhead), pushed = rig.PeakForce;
        // off the ground's push before the fingers close: pressed onto hardpack with 60 N their friction there takes the squeeze
        yield return rig.MoveTo(rig.PalmPos + Vector3.up * 0.0015f, down, 0.01f); yield return rig.Wait(0.2f);
        yield return rig.Close();
        float squeeze = rig.Squeeze, off = rig.Off;
        Vector3 held = rig.InPalm(Grip()), from = h.Body.worldCenterOfMass;
        yield return Shot("hammer_closed", Cam(0, 0.6f) + ahead * 0.1f, g);
        yield return rig.MoveTo(g + Vector3.up * (0.12f + ArmRig.TipAhead), down, 0.08f);
        yield return rig.Wait(1f);
        float slip = (rig.InPalm(Grip()) - held).magnitude, rose = h.Body.worldCenterOfMass.y - from.y;
        Check(rose > 0.09f && slip < 0.008f && h.Lifted && !h.OnGround, $"the rover picks the hammer up: tips {Mm(inBy)} in ({pushed:0} N), {squeeze:0} N a finger on the shank ({Mm(off)} from where it was sent), {Mm(rose)} up, slipped {Mm(slip)}, Lifted {h.Lifted}");
        Check(!arms.AnyBroken, $"nothing broke (most loaded {arms.links.OrderByDescending(l => l.peak).Select(l => $"{l.name} {l.peak * 100:0} %").First()})");
        yield return Shot("hammer_up", Cam(0, 0.8f) + ahead * 0.1f, g + Vector3.up * 0.06f);
        yield return Shot("hammer_all", spot + view * new Vector3(1.9f, 1.25f, 2.4f), spot + view * new Vector3(-0.35f, 0.8f, -0.1f));
        yield return Shot("hammer_all2", spot + view * new Vector3(1.0f, 0.8f, 3.0f), spot + view * new Vector3(-0.45f, 0.8f, 0));
        // down again
        yield return rig.MoveTo(g + Vector3.up * (0.03f + ArmRig.TipAhead), down, 0.08f);
        yield return rig.OpenBy(0.03f); yield return rig.MoveTo(g + Vector3.up * (0.12f + ArmRig.TipAhead), down, 0.15f); yield return rig.Wait(1.5f);
        Check(!h.Lifted && h.OnGround && h.Body.velocity.magnitude < 0.005f, $"laid down again: on the ground {h.OnGround}, {h.Body.velocity.magnitude * 1000:0.0} mm/s");
        Destroy(h.gameObject); yield return rig.Close();
    }

    // ---- multiplayer --------------------------------------------------------------------------------------------------------------
    static long SoilBytes { get { var t = SimFlake.Net.NetSession.Instance?.Traffic; return t != null ? t.SentBytes[SimFlake.Net.NetProtocol.SoilTile] : 0; } }
    float startReal;

    /// <summary>Host: wait for a client, let its join burst go out, then measure what the soil sends while the arm is still.</summary>
    IEnumerator NetJoined()
    {
        float t0 = Time.realtimeSinceStartup;
        while (SimFlake.Net.NetSession.Instance == null || SimFlake.Net.NetSession.Instance.ClientCount == 0)
        {
            if (Time.realtimeSinceStartup - t0 > 600) { Check(false, "net: no client joined in 600 s"); Finish(); yield break; }
            yield return null;
        }
        Info($"net: a client joined after {Time.realtimeSinceStartup - t0:0.0} s");
        long j0 = SoilBytes; float r0 = Time.realtimeSinceStartup;
        yield return new WaitForSecondsRealtime(5);
        Info($"net: soil tiles in the 5 s after joining: {(SoilBytes - j0) / 1024.0:0.0} kB");
        j0 = SoilBytes; r0 = Time.realtimeSinceStartup;
        yield return new WaitForSecondsRealtime(5);
        Info($"net: soil tiles sent idle (rover parked, arm still): {(SoilBytes - j0) / 1024.0 / (Time.realtimeSinceStartup - r0):0.00} KB/s");
        startReal = Time.realtimeSinceStartup; startBytes = SoilBytes;
    }
    long startBytes;

    /// <summary>Host: the soil round where the arm worked (every cell, 0.1 mm), the regions to compare and where the props lie, for the client.</summary>
    IEnumerator NetDump()
    {
        Info($"net: soil tiles sent over the whole arm run: {(SoilBytes - startBytes) / 1024.0 / Mathf.Max(0.01f, Time.realtimeSinceStartup - startReal):0.00} KB/s ({(SoilBytes - startBytes) / 1024.0:0.0} kB in {Time.realtimeSinceStartup - startReal:0} s real)");
        yield return rig.Wait(1f); yield return new WaitForSecondsRealtime(2);      // the last tiles go out
        var f = SoilWorld.Instance.Field; var sb = new System.Text.StringBuilder(); var ic = CultureInfo.InvariantCulture;
        sb.AppendLine(string.Format(ic, "cell\t{0:R}", f.cell));
        sb.AppendLine(string.Format(ic, "region\tprint\t{0:R}\t{1:R}\t0.06", spot.x, spot.z));
        sb.AppendLine(string.Format(ic, "region\tfurrow\t{0:R}\t{1:R}\t0.16", furrowAt.x, furrowAt.z));
        if (!float.IsNaN(hammerAt.x)) sb.AppendLine(string.Format(ic, "region\thammer\t{0:R}\t{1:R}\t0.22", hammerAt.x, hammerAt.z));
        sb.AppendLine(string.Format(ic, "region\tall\t{0:R}\t{1:R}\t0.8", spot.x, spot.z));
        int cells = 0;
        foreach (var t in f.Tiles) for (int k = 0; k < t.d.Length; k++)
        {
            float x = (t.tx * SoilField.TileSize + k % SoilField.TileSize + 0.5f) * f.cell - spot.x, z = (t.tz * SoilField.TileSize + k / SoilField.TileSize + 0.5f) * f.cell - spot.z;
            if (x * x + z * z > 0.8f * 0.8f) continue;
            sb.AppendLine(string.Format(ic, "c\t{0}\t{1}\t{2}\t{3:R}\t{4}", t.tx, t.tz, k, t.d[k], SoilField.IsRock(t.sy[k]) ? 1 : 0)); cells++;
        }
        foreach (var t in f.Tiles) sb.AppendLine(string.Format(ic, "t\t{0}\t{1}\t{2}", t.tx, t.tz, t.touched ? 1 : 0));      // tiles there are (changed or not)
        int props = 0;
        foreach (var p in SoilProp.All)
            if (p != null && p.Body != null && p.gameObject.scene.IsValid()) { var b = p.Body.position; sb.AppendLine(string.Format(ic, "p\t{0}\t{1:R}\t{2:R}\t{3:R}\t{4}", SimFlake.Net.NetPaths.Of(p.Body.transform), b.x, b.y, b.z, p.OnSoil)); props++; }
        string file = Path.Combine(dir, "net_soil_host.txt");
        File.WriteAllText(file + ".tmp", sb.ToString()); if (File.Exists(file)) File.Delete(file); File.Move(file + ".tmp", file);
        Info($"net: wrote {cells} cells and {props} props to {file}; waiting for the client to leave");
        float t0 = Time.realtimeSinceStartup;
        while (SimFlake.Net.NetSession.Instance != null && SimFlake.Net.NetSession.Instance.ClientCount > 0 && Time.realtimeSinceStartup - t0 < 300) yield return rig.Wait(0.5f);
    }

    // --arm-soil-toggle: Esc > SOIL "ARM AND PROPS MOVE SOIL" off and on again with the gripper pressed into the soil (SoilTools.ArmAndProps). The hand must
    // not drop or jump: the hard layer comes up under the gripper where it is, and goes down again only once the soil holds every part.
    IEnumerator Toggle(ArmController arm, bool gives)
    {
        var ais = arm.GetComponent<ArmInSoil>();
        float Tips() { float y = float.MaxValue; foreach (var p in ais.Parts) foreach (var c in p.colliders) if (c != null) y = Mathf.Min(y, c.ClosestPoint(c.bounds.center + Vector3.down * 10).y); return y; }
        foreach (bool on in new[] { false, true })
        {
            Vector3 p0 = rig.PalmPos, last = p0; float most = 0, step = 0, tips0 = Tips(), f0 = rig.Force.magnitude; var was = rig.OnStep;
            rig.OnStep = () => { was?.Invoke(); Vector3 p = rig.PalmPos; most = Mathf.Max(most, (p - p0).magnitude); step = Mathf.Max(step, (p - last).magnitude); last = p; };
            SoilTools.ArmAndProps = on;
            yield return rig.Wait(1.5f);
            rig.OnStep = was;
            Vector3 d = rig.PalmPos - p0;
            string line = $"arm and props move soil {(on ? "ON again" : "OFF")} with the gripper {Mm(spot.y - tips0)} in, pressed with {f0:0} N: in 1.5 s the hand moved {Mm(most)} at most " +
                          $"({(d * 1000).ToString("F1")} mm at the end, {Mm(step)} in one physics step), the tips {Mm(Tips() - tips0)} up; hard layer {Mm(ais.Depth)} under the surface, the wrist feels {rig.Force.magnitude:0} N, the soil gives {ais.SoilForce.magnitude:0} N";
            Check(!gives || most < 0.004f && step < 0.001f, line);
            yield return Shot(on ? "toggle_on" : "toggle_off", Cam(0, 0.42f), spot + Vector3.up * 0.02f);
        }
    }

    void Finish() { Debug.Log($"[ArmSoil] done: {(fails == 0 ? "PASS" : fails + " FAILED")} ({dir})"); Application.Quit(fails == 0 ? 0 : 1); }

    static float Lowest(System.Collections.Generic.IReadOnlyList<SoilTools.Part> parts) => parts.Where(p => p.Tool != null && p.Tool.Soil.inSoil).Select(p => p.Tool.Soil.lowest).DefaultIfEmpty(float.PositiveInfinity).Min();
    Vector3 Cam(float x, float far) => spot + view * new Vector3(x + 0.55f * far, 0.62f * far, 0.75f * far);

    /// <summary>How far the soil near p is under, and over, what it was (m).</summary>
    static float Dent(Vector3 p, float r, out float rim)
    {
        var f = SoilWorld.Instance.Field; float lo = 0, hi = 0;
        foreach (var t in f.Tiles) for (int k = 0; k < t.d.Length; k++)
        {
            float x = (t.tx * SoilField.TileSize + k % SoilField.TileSize + 0.5f) * f.cell - p.x, z = (t.tz * SoilField.TileSize + k / SoilField.TileSize + 0.5f) * f.cell - p.z;
            if (x * x + z * z > r * r || SoilField.IsRock(t.sy[k])) continue;
            lo = Mathf.Min(lo, t.d[k]); hi = Mathf.Max(hi, t.d[k]);
        }
        rim = hi; return -lo;
    }

    /// <summary>All soil within <see cref="radius"/> of the spot, over the undisturbed ground, m³.</summary>
    double Volume()
    {
        var f = SoilWorld.Instance.Field; double s = 0;
        foreach (var t in f.Tiles) for (int k = 0; k < t.d.Length; k++)
        {
            float x = (t.tx * SoilField.TileSize + k % SoilField.TileSize + 0.5f) * f.cell - spot.x, z = (t.tz * SoilField.TileSize + k / SoilField.TileSize + 0.5f) * f.cell - spot.z;
            if (x * x + z * z < radius * radius) s += t.d[k];
        }
        return s * f.cell * f.cell;
    }

    IEnumerator Shot(string name, Vector3 from, Vector3 at)
    {
        if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) yield break;
        // two frames: the soil's texture takes what changed at the end of a frame
        yield return new WaitForEndOfFrame(); yield return new WaitForEndOfFrame();
        Camera_(); cam.transform.position = from; cam.transform.LookAt(at, Vector3.up);
        Save($"{++shots:00}_{name}", 1280, 800);
    }

    void Camera_()
    {
        if (cam != null) return;
        cam = new GameObject("Arm in soil camera").AddComponent<Camera>();
        cam.enabled = false; cam.nearClipPlane = 0.02f; cam.farClipPlane = 2000; cam.fieldOfView = 45;
    }

    RenderTexture rt; Texture2D tex;
    void Save(string name, int w, int h)
    {
        if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null || cam == null) return;
        if (rt == null || rt.width != w) { if (rt != null) { rt.Release(); Destroy(tex); } rt = new RenderTexture(w, h, 24) { antiAliasing = 4 }; tex = new Texture2D(w, h, TextureFormat.RGB24, false); }
        cam.targetTexture = rt; cam.Render();
        RenderTexture.active = rt; tex.ReadPixels(new Rect(0, 0, w, h), 0, 0); tex.Apply(); RenderTexture.active = null;
        File.WriteAllBytes(Path.Combine(dir, name + ".jpg"), tex.EncodeToJPG(90));
        cam.targetTexture = null;
    }
}
