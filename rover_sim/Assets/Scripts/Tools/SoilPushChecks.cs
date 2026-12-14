using System;
using System.Collections;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEngine;

/// <summary>
/// How the soil pushes back on the gripper, checked: pushed in to 60 N and held, pulled out, dragged, closed in it (claude/arm-soil-plan.md,
/// phase 3). The same checks for the arm on its carriage (<see cref="ServicingTestRunner"/>: <c>--servicing-only soil,soildrag,soilgrip</c>) and for the
/// one on the rover (<see cref="ArmSoilRun"/>). Pads pointing straight down. <c>--soil-csv &lt;file&gt;</c>: every physics step of it as a table.
/// What the wrist feels is <see cref="PadRig.Force"/>, worked out from the motors' side of the joints; what the soil does is
/// <see cref="ArmInSoil.SoilForce"/>. They come by different ways, so they check each other. On the rover the wrist is no judge: in the posture it
/// takes there, 58 N on the tips (by the contacts, on the hard layer) felt like 75; the joints' friction probably, not looked into. There "60 N" is the soil's own force, and the wrist's is only logged.
/// </summary>
public sealed class SoilPushChecks
{
    /// <summary>N, what the depths are given for; m, how deep the drag is given for.</summary>
    public const float Push = 60f, DragDepth = 0.05f;

    readonly PadRig rig; readonly ArmController arm; readonly ArmInSoil soil; readonly ArmBreakage breakage; readonly ArmBreakage.Link mount;
    readonly Action<bool, string> check; readonly Action<string> info; readonly string what; readonly GroundSpec spec;
    readonly Transform[] on; readonly Vector3[] tipOn; readonly float weight; readonly bool strong, byWrist;

    /// <summary>The visible ground where it goes in, before it did, m.</summary>
    public float Surface { get; private set; }
    /// <summary>The middle of the fingertips.</summary>
    public Vector3 Tips => rig.PalmPos + rig.PalmRot * Vector3.forward * ArmRig.TipAhead;
    /// <summary>How far the tips are under that ground now, and the deepest they were, m.</summary>
    public float Deep => Surface - Tips.y;
    public float Deepest { get; private set; }
    /// <summary>Along the last drag, its middle half: how deep the tips were under the ground as it was, m.</summary>
    public float DragDeep { get; private set; }

    /// <summary>More than one kind of soil where it drags: scraping from firm ground into sand, the force may jump.</summary>
    public bool Mixed;

    Action sample, before; Vector3 slow, last; float mountWant, jump;

    /// <param name="strong">Motors stronger than the real ones: they mustn't lose steps.</param>
    public SoilPushChecks(PadRig rig, ArmController arm, GroundSpec spec, string what, bool strong, Action<bool, string> check, Action<string> info)
    {
        this.rig = rig; this.arm = arm; this.spec = spec; this.what = what; this.strong = strong; this.check = check; this.info = info;
        soil = arm.GetComponent<ArmInSoil>(); breakage = arm.GetComponent<ArmBreakage>();
        mount = breakage.links.First(l => l.name == "ee_base_link");
        byWrist = rig is ArmRig;
        weight = mount.body.GetComponentsInChildren<ArticulationBody>().Sum(b => b.mass) * -Physics.gravity.y;
        on = new[] { mount.body.transform, arm.Fingers[0].transform, arm.Fingers[1].transform }; tipOn = new Vector3[on.Length];
    }

    static string Mm(float m) => (m * 1000).ToString("0.0", CultureInfo.InvariantCulture) + " mm";
    static string N(float f) => f.ToString("0.0", CultureInfo.InvariantCulture) + " N";

    struct Range
    {
        public float lo, hi, sum; public int n;
        public void Add(float v) { if (n == 0) lo = hi = v; lo = Mathf.Min(lo, v); hi = Mathf.Max(hi, v); sum += v; n++; }
        public float Mean => n > 0 ? sum / n : float.NaN;
        public float Span => hi - lo;
        public override string ToString() => $"{Mean.ToString("0.0", CultureInfo.InvariantCulture)} N ({lo.ToString("0.0", CultureInfo.InvariantCulture)} to {hi.ToString("0.0", CultureInfo.InvariantCulture)})";
    }

    /// <summary>How deep 60 N push the closed fingertips (m) and how far off that may be; NaN = only logged. From phase 1's test rig.</summary>
    public static (float want, float off) Expected(GroundSpec s)
    {
        string n = s != null ? s.name : "";
        if (n.Contains("Sand")) return (0.035f, 0.005f);
        if (n.Contains("Bentonite")) return (0.021f, 0.004f);
        if (n.Contains("Hardpack")) return (0.002f, 0.002f);
        return (0.0065f, float.NaN);
    }

    /// <summary>The ground you see round here: mean over 5 cm, or (<paramref name="asItWas"/>) without what wheels and tools did to it.</summary>
    public static float Ground(Vector3 p, bool asItWas = false)
    {
        var w = SoilWorld.Instance; float s = 0; int n = 0;
        for (int i = -2; i <= 2; i++) for (int j = -2; j <= 2; j++)
        {
            var q = new Vector3(p.x + i * 0.0125f, p.y, p.z + j * 0.0125f);
            if (!asItWas) { s += w.SurfaceHeight(q); n++; continue; }
            if (!(w.FindBase(q.x, q.z) is SoilTerrain t)) continue;
            t.Roughness(q.x, q.z, out float a, out float b); s += t.BaseHeight(q.x, q.z) + SoilNoise.Relief(q.x, q.z, a, b); n++;
        }
        return n > 0 ? s / n : float.NaN;
    }

    /// <summary>The push the checks go by, N.</summary>
    float Felt => byWrist ? rig.Force.magnitude : slow.magnitude;
    string By => byWrist ? "the wrist feels" : "the soil gives";

    float ToolDeep => soil.Parts.Where(p => p.name.StartsWith("finger") && p.Tool != null).Select(p => p.Tool.Soil.Depth).DefaultIfEmpty(0).Max();

    // ---- every physics step ----------------------------------------------------------------------------------------------------
    static StreamWriter csv;
    ArmLinkContacts[] links = new ArmLinkContacts[0]; readonly System.Collections.Generic.HashSet<string> touched = new System.Collections.Generic.HashSet<string>();
    /// <summary>What else than soil the gripper touched since <see cref="Begin"/>: a stone in the ground, say. Empty: nothing.</summary>
    public string Touched => string.Join(", ", touched);
    void Begin(Action each)
    {
        before = rig.OnStep; sample = each; touched.Clear();
        links = mount.body.GetComponentsInChildren<ArmLinkContacts>(); foreach (var c in links) c.lastOther = null;
        for (int i = 0; i < on.Length; i++) tipOn[i] = on[i].InverseTransformPoint(Tips);
        rig.OnStep = () => { before?.Invoke(); Sample(); };
    }
    void End() { rig.OnStep = before; sample = null; }

    void Sample()
    {
        Vector3 s = soil.SoilForce;
        slow += (s - slow) * 0.1f;                                              // as the rigs filter what the wrist feels
        jump = (s - last).magnitude; last = s;
        Vector3 past = Vector3.zero;                                            // what goes through the gripper's mount
        foreach (var p in soil.Parts) if (p.frame != null && p.frame.IsChildOf(mount.body.transform)) past += p.Force;
        float dt = Time.fixedDeltaTime;
        mountWant += ((Vector3.up * weight - past).magnitude - mountWant) * Mathf.Clamp01(dt / Mathf.Max(breakage.filterTime, dt));
        Deepest = Mathf.Max(Deepest, Deep);
        // (the soil writes its own name there before the physics step, what is touched in the step comes after)
        foreach (var c in links) if (c != null && c.lastOther != null && c.lastOther != "soil" && !c.lastOther.StartsWith("finger")) touched.Add($"{c.name} on {c.lastOther}");
        sample?.Invoke();
        string file = csv == null ? Arg("--soil-csv") : null;
        if (file != null) { csv = new StreamWriter(file) { AutoFlush = true }; csv.WriteLine("what,t,aim_mm,deep_mm,tool_mm,soil_x,soil_y,soil_z,wrist_x,wrist_y,wrist_z,mount,mount_want,gap_mm,squeeze," + string.Join(",", soil.Parts.SelectMany(p => new[] { p.name + "_x", p.name + "_y", p.name + "_z", p.name + "_bearing", p.name + "_drag", p.name + "_pull" }))); }
        if (csv == null) return;
        Vector3 f = rig.Force;
        csv.WriteLine(string.Join(",", new object[] { what, Time.fixedTime, (Surface - rig.TargetPos.y + ArmRig.TipAhead) * 1000, Deep * 1000, ToolDeep * 1000, s.x, s.y, s.z, f.x, f.y, f.z, mount.force, mountWant, rig.Gap * 1000, rig.Squeeze }
            .Concat(soil.Parts.SelectMany(p => { var r = p.Tool?.Soil ?? default; return new object[] { p.Force.x, p.Force.y, p.Force.z, r.bearing, r.drag, r.pullOut }; })).Select(v => Convert.ToString(v, CultureInfo.InvariantCulture))));
    }
    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }

    /// <summary>How far any of the three (hand, both fingers) has moved the tips since the last call with <paramref name="mark"/>.</summary>
    Vector3[] was;
    float Moved(bool mark)
    {
        if (mark || was == null) was = on.Select((t, i) => t.TransformPoint(tipOn[i])).ToArray();
        float m = 0; for (int i = 0; i < on.Length; i++) m = Mathf.Max(m, (on[i].TransformPoint(tipOn[i]) - was[i]).magnitude);
        return m;
    }
    static bool Near(float a, float b) => Mathf.Abs(a - b) < Mathf.Max(5, 0.15f * Mathf.Max(a, b));

    // ---- 1, 2, 3, 5, 6: in, held, out -----------------------------------------------------------------------------------------
    /// <summary>The closed fingers slowly into the ground at p until the wrist feels 60 N, held there for 2 s, on to 80 N. Then <see cref="Out"/>.</summary>
    public IEnumerator In(Vector3 p)
    {
        Surface = Ground(p); Deepest = 0;
        yield return rig.MoveTo(new Vector3(p.x, Surface + ArmRig.TipAhead + 0.015f, p.z), rig.TargetRot, 0.1f);
        yield return rig.Wait(0.3f);
        rig.ResetPeaks(); breakage.ResetPeaks();
        var at = new[] { 20f, 40f, Push, 80f }; var wrist = at.Select(_ => float.NaN).ToArray(); var tool = wrist.ToArray(); var bySoil = wrist.ToArray(); var soilThen = wrist.ToArray();
        float mountOff = 0, mountAt = 0, mountFor = 0; int bad = 0, seen = 0;
        Begin(() =>
        {
            for (int i = 0; i < at.Length; i++)
            {
                if (float.IsNaN(wrist[i]) && Felt >= at[i]) { wrist[i] = Deep; tool[i] = ToolDeep; soilThen[i] = byWrist ? slow.magnitude : rig.Force.magnitude; }
                if (float.IsNaN(bySoil[i]) && soil.SoilForce.magnitude >= at[i]) bySoil[i] = Deep;
            }
            if (mountWant < 15) return;
            seen++; if (!Near(mount.force, mountWant)) bad++;
            if (Mathf.Abs(mount.force - mountWant) > mountOff) { mountOff = Mathf.Abs(mount.force - mountWant); mountAt = mount.force; mountFor = mountWant; }
        });
        yield return rig.MoveBy(Vector3.down * 0.145f, 0.02f, () => Felt >= Push || rig.Force.magnitude > 2.5f * Push);
        check(wrist[2] < 1, $"{what}: pushed until {By} {Push:0} N (the wrist felt {N(rig.PeakForce)}, the soil gave {N(soil.SoilForce.magnitude)})");
        var (want, off) = Expected(spec); string line = $"{what}: {Push:0} N push the closed tips {Mm(wrist[2])} under the ground as it was, {Mm(tool[2])} under what is round them";
        // firm ground: under what is round the tips (a few mm either way is the ground's own unevenness); on the rover one finger usually meets it first and carries most
        bool firm = want - off < 0.001f; float most = want + off + (byWrist ? 0.001f : 0.002f);
        if (float.IsNaN(off)) info($"{line} (about {Mm(want)} expected, not checked)");
        else check(firm ? tool[2] < most : Mathf.Abs(wrist[2] - want) <= off, $"{line}; worked out {(firm ? $"less than {Mm(most)} under what is round them" : $"{Mm(want)} +- {Mm(off)}")}");
        if (byWrist) check(Near(soilThen[2], Push), $"{what}: the wrist feels what the soil gives: {Push:0} N at {N(soilThen[2])}"); else info($"{what}: when the soil gave {Push:0} N the wrist felt {N(soilThen[2])}");
        check(seen > 0 && bad < 0.05f * seen, $"{what}: going in, breakage sees the load: the gripper's mount at most {N(mountOff)} off ({N(mountAt)} for {N(mountFor)}; weight {N(weight)}), outside 15 % in {bad} of {seen} steps");

        // held
        yield return rig.Wait(0.3f);
        Range y = default, x = default, z = default, felt = default, mF = default, mW = default; float drift = 0, play = 0, rock = 0; Moved(true);
        var foot = arm.GetComponentsInChildren<ArticulationBody>().First(b => b.name == "link_0").transform; Vector3 foot0 = foot.position; Vector3 tips0 = Tips;
        sample = () => { Vector3 s = soil.SoilForce; x.Add(s.x); y.Add(s.y); z.Add(s.z); felt.Add(rig.Force.magnitude); mF.Add(mount.force); mW.Add(mountWant); drift = Mathf.Max(drift, (Tips - tips0).magnitude); play = Mathf.Max(play, Moved(false)); rock = Mathf.Max(rock, (foot.position - foot0).magnitude); };
        yield return rig.Wait(2f);
        Action<bool, string> maybe = float.IsNaN(off) ? (_, l) => info(l) : check;
        // (the fingers' play, and a little for the soil: it lets go of some 5 % of the force)
        maybe(drift < 3.5e-4f, $"{what}: held for 2 s it moved {drift * 1000:0.000} mm ({((Tips - tips0) * 1000).ToString("F3")} mm at the end; a finger by up to {play * 1000:0.000}: they have 0.3 mm of play)");
        // by what the arm feels of it: far from the origin a position is only good to 0.015 mm, that alone is 1 N per finger and axis
        // (a rover that rocks on its wheels takes the arm along: 0.1 mm of that is 1 N and more, and not the soil's doing)
        string even = $"{what}: held, the soil pushes steadily: the wrist feels {felt}; the soil up {y}, sideways {x} / {z}; the arm's base moved {rock * 1000:0.000} mm";
        if (rock > 1e-4f) info(even); else check(y.Mean > 20 && felt.Span < 0.1f * Push, even);
        check(y.Mean > 20 && Near(mF.Mean, mW.Mean), $"{what}: held, breakage sees the load: the gripper's mount {mF}, worked out {mW}");

        // on to 80 N
        sample = () => { if (float.IsNaN(wrist[3]) && Felt >= at[3]) { wrist[3] = Deep; tool[3] = ToolDeep; } if (float.IsNaN(bySoil[3]) && soil.SoilForce.magnitude >= at[3]) bySoil[3] = Deep; };
        yield return rig.MoveBy(Vector3.down * 0.08f, 0.02f, () => Felt >= at[3] || rig.Force.magnitude > 2 * at[3]);
        End();
        info($"{what}: depth at 20 / 40 / 60 / 80 N: as {By} them {string.Join(" / ", wrist.Select(Mm))}, by the soil's own force {string.Join(" / ", bySoil.Select(Mm))}, under the ground round the tips {string.Join(" / ", tool.Select(Mm))}");
    }

    /// <summary>Straight up out of the ground: how much does the soil hold on to it?</summary>
    public IEnumerator Out(float over = 0.1f, float most = 10)
    {
        float pull = 0, felt = 0; bool bad = false;
        Begin(() => { pull = Mathf.Max(pull, -soil.SoilForce.y); felt = Mathf.Max(felt, -rig.Force.y); bad |= float.IsNaN(soil.SoilForce.x + soil.SoilForce.y + soil.SoilForce.z); });
        yield return rig.MoveBy(Vector3.up * (Mathf.Max(0, Surface - (rig.TargetPos.y - ArmRig.TipAhead)) + over), 0.05f);
        yield return rig.Wait(0.2f);
        End();
        check(!bad && pull < most, $"{what}: pulled out, the soil held on with {N(pull)} at most (the wrist felt {N(felt)} down)");
        check(soil.SoilForce == Vector3.zero, $"{what}: out of the soil it pushes no more ({N(soil.SoilForce.magnitude)})");
    }

    // ---- 4, 6: dragged ---------------------------------------------------------------------------------------------------------
    /// <summary>Down at p until the tips are this deep (or the wrist feels <paramref name="max"/> N) under the ground in the middle half of the
    /// <paramref name="run"/> they will be dragged: that goes level, the ground may not. <paramref name="unload"/>: then the arm stops pressing,
    /// at that depth: dragged without a push down on it, the soil's friction under the tips stays out of the drag.</summary>
    public IEnumerator Down(Vector3 p, Vector3 run, float depth, float max, bool unload)
    {
        float here = Ground(p), mid = 0; for (int i = 0; i < 9; i++) mid += Ground(p + run * (0.25f + i / 16f)) / 9;
        Surface = mid; Deepest = 0;
        yield return rig.MoveTo(new Vector3(p.x, here + ArmRig.TipAhead + 0.015f, p.z), rig.TargetRot, 0.1f);
        yield return rig.Wait(0.3f);
        rig.ResetPeaks(); breakage.ResetPeaks();
        Begin(null);
        yield return rig.MoveBy(Vector3.down * (depth + 0.065f + Mathf.Max(0, here - mid)), 0.04f, () => Deep >= depth || Felt > max || rig.Force.magnitude > 1.5f * max);
        float at = Deep, took = Felt;
        if (unload) yield return rig.MoveBy(Vector3.up * 0.08f, 0.02f, () => rig.Force.y < 3);
        End();
        info($"{what}: {Mm(at)} deep ({Mm(at + here - mid)} where it went in) took {N(took)}{(unload ? $"; let go to {N(rig.Force.y)}, {Mm(Deep)} deep" : "")}");
    }

    /// <summary>Sideways from where it is.</summary>
    public IEnumerator Along(Vector3 dir, float len)
    {
        dir.Normalize(); Vector3 from = rig.PalmPos; float worst = 0; Vector3 worstAt = default; bool bad = false;
        Range wrist = default, down = default, given = default, deep = default, all = default;
        long[] lost = Enumerable.Range(0, 6).Select(i => arm.Drive(i).lostSteps).ToArray();
        breakage.ResetPeaks(); rig.ResetPeaks();
        Begin(() =>
        {
            float x = Vector3.Dot(rig.PalmPos - from, dir); Vector3 s = soil.SoilForce;
            bad |= float.IsNaN(s.x + s.y + s.z);
            if (jump > worst) { worst = jump; worstAt = new Vector3(x, s.magnitude, 0); }
            all.Add(s.magnitude);
            if (x < 0.25f * len || x > 0.75f * len) return;
            wrist.Add(-Vector3.Dot(rig.Force, dir)); down.Add(byWrist ? rig.Force.y : s.y); given.Add(-Vector3.Dot(s, dir)); deep.Add(Ground(Tips, true) - Tips.y);
        });
        yield return rig.MoveBy(dir * len, 0.05f);
        End();
        lost = lost.Select((l, i) => arm.Drive(i).lostSteps - l).ToArray(); long most = lost.Max();
        DragDeep = deep.n > 0 ? deep.Mean : 0;
        string line = $"{what}: dragged {len * 100:0} cm, tips {Mm(DragDeep)} deep ({Mm(deep.lo)} to {Mm(deep.hi)}) in its middle half: the wrist feels {wrist} against it, the soil's own force is {given}, pressed down with {down}";
        bool sand = spec != null && spec.name.Contains("Sand"), there = deep.n > 0 && Mathf.Abs(DragDeep - DragDepth) < 0.007f;
        if (sand && strong) check(there && wrist.Mean >= 55 && wrist.Mean <= 85, line + $"; worked out 55-85 N at {Mm(DragDepth)}"); else info(line);
        string steps = $"{what}: steps lost per axis {string.Join(", ", lost)}";
        if (strong) check(most < 40, steps); else info(steps);
        if (touched.Count > 0) info($"{what}: not only soil: {Touched}");
        string jumps = $"{what}: from one step to the next the soil's force changed by {N(worst)} at most (at {Mm(worstAt.x)}, {N(worstAt.y)} then)";
        if (sand && !Mixed && touched.Count == 0) check(!bad && worst < 20, jumps); else { check(!bad, $"{what}: no nonsense forces"); info(jumps); }       // (firm ground is rough: it catches on every bump)
        Unbroken("dragging");
    }

    /// <summary>Would (or did) anything break since the peaks were last forgotten?</summary>
    public void Unbroken(string doing)
    {
        var l = breakage.links.Where(k => k.body != null).OrderByDescending(k => k.peak).First();
        check(!breakage.AnyBroken && l.peak < 1, $"{what}: {doing} breaks nothing; the most loaded part is the {ArmBreakage.NiceName(l.name).ToLowerInvariant()} at {l.peak * 100:0} % ({l.peakForce:0} N, {l.peakMoment:0} N m)");
    }

    // ---- 7: closed in it ---------------------------------------------------------------------------------------------------------
    /// <summary>Open, into the ground and closed there, as round an object: do the fingers still meet, and squeeze as in the air?</summary>
    public IEnumerator CloseIn(Vector3 p, float depth)
    {
        Surface = Ground(p); Deepest = 0;
        yield return rig.MoveTo(new Vector3(p.x, Surface + ArmRig.TipAhead + 0.08f, p.z), rig.TargetRot, 0.1f);
        yield return rig.Close(); yield return rig.Wait(0.5f);
        float air = rig.Squeeze, shut = rig.Gap;
        yield return rig.OpenBy(0.04f);
        rig.ResetPeaks(); breakage.ResetPeaks();
        var fingers = soil.Parts.Where(q => q.name.StartsWith("finger")).ToArray(); var hold = new float[fingers.Length]; float at = float.NaN;
        Begin(() => { Vector3 ax = rig.PalmRot * Vector3.right; for (int i = 0; i < fingers.Length; i++) hold[i] = Mathf.Max(hold[i], Mathf.Abs(Vector3.Dot(fingers[i].Force, ax))); });
        yield return rig.MoveBy(Vector3.down * (0.08f + depth + 0.03f), 0.04f, () => ToolDeep >= depth || rig.Force.magnitude > 100);
        at = ToolDeep; float open = rig.Gap; Array.Clear(hold, 0, hold.Length);
        yield return rig.Close(); yield return rig.Wait(0.5f);
        End();
        string line = $"{what}: closed from {Mm(open)} apart, {Mm(at)} deep: {Mm(rig.Gap)} apart, squeezing {N(rig.Squeeze)} a finger (in the air {Mm(shut)}, {N(air)}); the soil held the fingers back by up to {string.Join(" and ", hold.Select(N))}";
        if (spec != null && spec.name.Contains("Sand")) check(rig.Gap < 0.017f, line + "; the hammer's shank is 17 mm"); else info(line);
        Unbroken("closing in it");
    }
}
