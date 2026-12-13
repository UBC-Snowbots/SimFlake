using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEngine;
using Debug = UnityEngine.Debug;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// Test rig for tools moving soil (<see cref="ToolSoil"/>), without PhysX: a finger pushed into flat ground, dragged 20 cm, lifted out;
    /// a pair of them; a pickup. The same cases as the reference <c>tools/soil/arm_soil_proto.py</c>, whose numbers are in <see cref="Cases"/>
    /// (rerun it and copy them when the rules change), then the stepper arm's own fingers.
    ///   Unity -batchmode -nographics -projectPath rover_sim -executeMethod SimFlake.EditorTools.ToolRig.RunFromCommandLine [-releaseCodeOptimization]
    /// Exit code 1 if anything is more than 10 % (or 1.5 mm / 1.5 N) off, soil was lost, or it is too slow.
    /// </summary>
    public static class ToolRig
    {
        const float Dt = 0.005f;
        static readonly Vector3 Finger = new Vector3(0.0145f, 0.08f, 0.055f);
        const string ArmPrefab = "Assets/Robots/Arm/Arm.prefab";

        struct Case
        {
            public string name, ground; public float cell, speed, depth, tilt, yaw, spacing; public int fingers, every;
            public float push, heap, drag, dent, top;       // what the reference gives: N, mm, N, mm, mm (NaN = it doesn't say)
        }

        static Case C(string name, string ground, float push, float heap, float drag, float dent, float top, float cell = 0.01f, float speed = 0.05f, float depth = 0.05f, float tilt = 0, float yaw = 0, float spacing = 0.003f, int fingers = 1, int every = 1)
            => new Case { name = name, ground = ground, cell = cell, speed = speed, depth = depth, tilt = tilt, yaw = yaw, spacing = spacing > 0 ? spacing : ToolSoil.Spacing(cell), fingers = fingers, every = every, push = push, heap = heap, drag = drag, dent = dent, top = top };

        // push N, heap mm, drag N, dent mm, top mm: from arm_soil_proto.py, 2026-12-13
        static readonly Case[] Cases =
        {
            C("sand, 1 cm cells (High)", "Utah_LooseSand", 46, 38, 68, 28.4f, 19.0f),
            C("sand, 5 mm cells (Ultra)", "Utah_LooseSand", 46, 41, 74, 27.8f, 21.6f, cell: 0.005f, spacing: 0.002f),
            C("sand, 1.5 cm cells (Medium)", "Utah_LooseSand", 46, 35, 64, 29.0f, 20.1f, cell: 0.015f),
            C("sand, 2.5 cm cells (Low)", "Utah_LooseSand", 35, 20, 44, 24.0f, 23.2f, cell: 0.025f),
            C("sand, 0.3 m/s", "Utah_LooseSand", 46, 40, 70, 29.1f, 19.7f, speed: 0.3f),
            C("sand, 2 cm deep", "Utah_LooseSand", 16, 29, 23, 18.1f, 20.4f, depth: 0.02f),
            C("sand, finger leaning 25 deg", "Utah_LooseSand", 67, 44, 80, 30.6f, 25.5f, tilt: 25),
            C("sand, turned 30 deg", "Utah_LooseSand", 49, 36, 65, 28.7f, 21.9f, yaw: 30),
            C("bentonite, 2.5 cm deep", "Utah_BentoniteCrust", 43, 35, 43, 23.1f, 23.3f, depth: 0.025f),
            C("hardpack, 8 mm deep", "Utah_Hardpack", 222, 19, 15, 6.4f, 17.7f, depth: 0.008f),
            C("sand, both fingers closed", "Utah_LooseSand", 87, float.NaN, 75, 48.5f, 51.9f, fingers: 2),
            // as the sim runs it: its point spacing, the soil every 2nd physics step (the highest point left is one cell's luck: not compared)
            C("sim: sand", "Utah_LooseSand", 46, 38, 68, 28.4f, float.NaN, spacing: 0, every: 2),
            C("sim: 0.3 m/s", "Utah_LooseSand", 46, 40, 70, 29.1f, float.NaN, speed: 0.3f, spacing: 0, every: 2),
            C("sim: both fingers", "Utah_LooseSand", 87, float.NaN, 75, 48.5f, float.NaN, spacing: 0, fingers: 2, every: 2),
            C("sim: both, bentonite 2.5 cm", "Utah_BentoniteCrust", float.NaN, float.NaN, float.NaN, float.NaN, float.NaN, depth: 0.025f, spacing: 0, fingers: 2, every: 2),
        };

        static int fails;
        static readonly StringBuilder sb = new StringBuilder();
        static GroundSpec Ground(string n) => AssetDatabase.LoadAssetAtPath<GroundSpec>($"{DrivetrainSetup.Root}/Grounds/{n}.asset");

        [MenuItem("SimFlake/Soil/Run Tool Test Rig (gripper fingers in soil)", priority = 262)]
        public static void RunMenu() => Run();

        public static void RunFromCommandLine()
        {
            try { Run(); EditorApplication.Exit(fails == 0 ? 0 : 1); }
            catch (Exception e) { Debug.LogException(e); EditorApplication.Exit(1); }
        }

        static void Run()
        {
            fails = 0; sb.Clear();
            sb.AppendLine("[ToolRig] finger 5 cm deep, dragged 20 cm (want = arm_soil_proto.py)");
            sb.AppendLine($"  {"",-32}{"volume cm3",11}{"compact",9}{"push N",13}{"heap mm",13}{"drag N",13}{"sd",6}{"jump",6}{"dent mm",15}{"top mm",15}{"passes",8}{"us/step",9}{"worst",8}");
            foreach (var c in Cases) Drag(c);
            Pickup();
            OffAxis();
            Mixed();
            Arm();
            sb.AppendLine(fails == 0 ? "[ToolRig] PASS" : $"[ToolRig] {fails} FAILED");
            Debug.Log(sb.ToString());
        }

        static void Check(bool ok, string what) { if (!ok) fails++; sb.AppendLine($"  {(ok ? "ok  " : "FAIL")} {what}"); }

        static string Cmp(float got, float want, string f, bool[] ok)
        {
            if (float.IsNaN(want)) return got.ToString(f, CultureInfo.InvariantCulture);
            bool good = Mathf.Abs(got - want) <= Mathf.Max(0.1f * Mathf.Abs(want), 1.5f);
            if (!good) ok[0] = false;
            return $"{got.ToString(f, CultureInfo.InvariantCulture)} ({want.ToString(f, CultureInfo.InvariantCulture)}){(good ? "" : "!")}";
        }

        /// <summary>Soil, tools and a clock.</summary>
        sealed class Bed
        {
            public readonly SoilField field; public readonly ToolSoil soil = new ToolSoil(); public readonly List<SoilTool> tools = new List<SoilTool>();
            public double ticks, worst; public int steps, passes;
            readonly float y0;
            public Bed(GroundSpec g, float cell, float height = 0, float slopeX = 0) { var flat = new FlatSoil { spec = g, height = height, slopeX = slopeX }; field = new SoilField(cell, (x, z) => flat); y0 = height; }
            public void Step(float dt = Dt)
            {
                long t = Stopwatch.GetTimestamp();
                soil.Step(field, tools, dt);
                double us = (Stopwatch.GetTimestamp() - t) * 1e6 / Stopwatch.Frequency;
                if (++steps > 20) { ticks += us; worst = Math.Max(worst, us); }       // (the first ones are compiled, and make tiles)
                passes += soil.Passes;
            }
            public double Mean => ticks / Math.Max(1, steps - 20);
            /// <summary>cm³ gained or lost, compaction accounted for.</summary>
            public double Volume() { double s = 0; foreach (var t in field.Tiles) foreach (float d in t.d) s += d; return (s * field.cell * field.cell + soil.Compacted) * 1e6; }
            public (float lo, float hi) Range() { float a = 0, b = 0; foreach (var t in field.Tiles) foreach (float d in t.d) { a = Mathf.Min(a, d); b = Mathf.Max(b, d); } return (a, b); }
        }

        static (float mean, float sd, float jump) Stats(List<float> v)
        {
            float m = v.Average(), j = 0;
            for (int i = 1; i < v.Count; i++) j = Mathf.Max(j, Mathf.Abs(v[i] - v[i - 1]));
            return (m, Mathf.Sqrt(v.Sum(x => (x - m) * (x - m)) / v.Count), j);
        }

        static void Drag(Case c)
        {
            var bed = new Bed(Ground(c.ground), c.cell);
            for (int i = 0; i < c.fingers; i++) bed.tools.Add(SoilTool.Box("finger " + i, Finger, new Vector3(c.fingers == 1 ? 0 : (i - 0.5f) * Finger.x, 0, 0), c.spacing));
            var rot = Quaternion.Euler(0, 0, c.tilt) * Quaternion.Euler(0, c.yaw, 0);
            var p = new Vector3(c.fingers == 1 ? -0.15f : -0.1f, 0.02f, 0);
            var heap = new List<float>(); var drag = new List<float>(); float push = 0;
            foreach (var t in bed.tools) t.SetPose(p, rot);
            void Go(Vector3 v, float seconds)
            {
                for (int i = 0, n = Mathf.RoundToInt(seconds / Dt); i < n; i++)
                {
                    p += v * Dt;
                    if (i % c.every != c.every - 1) continue;
                    foreach (var t in bed.tools) t.SetPose(p, rot);
                    bed.Step(Dt * c.every);
                    heap.Add(bed.tools.Max(t => t.Soil.ahead) * 1000); drag.Add(bed.tools.Sum(t => t.Soil.drag)); push = bed.tools.Sum(t => t.Soil.bearing);
                }
            }
            Go(Vector3.down * 0.05f, (0.02f + c.depth) / 0.05f);
            float pushed = push; int a = drag.Count;
            Go(Vector3.right * c.speed, 0.2f / c.speed);
            int half = a + (drag.Count - a) / 2, count = drag.Count - half;
            if (c.fingers == 1) { Go(Vector3.up * 0.05f, (0.05f + c.depth) / 0.05f); Go(Vector3.zero, 0.5f); }
            var (m, sd, jump) = Stats(drag.GetRange(half, count)); var (lo, hi) = bed.Range(); double vol = bed.Volume();
            var ok = new[] { Math.Abs(vol) < 0.01 };
            string row = $"  {c.name,-32}{vol,11:+0.0000;-0.0000}{bed.soil.Compacted * 1e6,9:0.0}{Cmp(pushed, c.push, "0", ok),13}{Cmp(heap.GetRange(half, count).Average(), c.heap, "0", ok),13}{Cmp(m, c.drag, "0", ok),13}{sd,6:0.0}{jump,6:0.0}" +
                         $"{Cmp(-lo * 1000, c.dent, "0.0", ok),15}{Cmp(hi * 1000, c.top, "0.0", ok),15}{(float)bed.passes / bed.steps,8:0.0}{bed.Mean,9:0}{bed.worst,8:0}{(ok[0] ? "" : "  FAIL")}";
            if (!ok[0]) fails++;
            sb.AppendLine(row);
        }

        /// <summary>Two fingers, 80 mm open, tips 25 mm in, close on a 17 mm bar lying on the sand and lift it.</summary>
        static void Pickup()
        {
            var bed = new Bed(Ground("Utah_LooseSand"), 0.01f);
            var l = SoilTool.Box("left", Finger, Vector3.zero, ToolSoil.Spacing(0.01f)); var r = SoilTool.Box("right", Finger, Vector3.zero, ToolSoil.Spacing(0.01f));
            var bar = SoilTool.Box("bar", new Vector3(0.017f, 0.017f, 0.18f), Vector3.zero, ToolSoil.Spacing(0.01f));
            bed.tools.Add(l); bed.tools.Add(r); bed.tools.Add(bar);
            float gap = 0.08f, y = 0.03f, by = -0.003f;
            void Run(float seconds, float gap1, float y1, float by1)
            {
                float g0 = gap, y0 = y, b0 = by;
                for (int i = 0, n = Mathf.RoundToInt(seconds / Dt); i < n; i++)
                {
                    float u = (i + 1f) / n; gap = Mathf.Lerp(g0, gap1, u); y = Mathf.Lerp(y0, y1, u); by = Mathf.Lerp(b0, by1, u);
                    l.SetPose(new Vector3(-gap / 2 - Finger.x / 2, y, 0), Quaternion.identity); r.SetPose(new Vector3(gap / 2 + Finger.x / 2, y, 0), Quaternion.identity); bar.SetPose(new Vector3(0, by, 0), Quaternion.identity);
                    bed.Step();
                }
            }
            Run(0.5f, 0.08f, -0.025f, -0.003f); Run(1.2f, 0.017f, -0.025f, -0.003f);
            double us = bed.Mean;
            Run(1.5f, 0.017f, 0.1f, 0.122f); Run(0.5f, 0.017f, 0.1f, 0.122f);
            var (lo, hi) = bed.Range();
            Check(Math.Abs(bed.Volume()) < 0.01 && Mathf.Abs(-lo * 1000 - 17) < 3 && Mathf.Abs(hi * 1000 - 11) < 3, $"pickup of a bar: volume {bed.Volume():+0.0000;-0.0000} cm3, dent {-lo * 1000:0} mm (17), rim {hi * 1000:0} mm (10); {us:0} us per step while closing (worst {bed.worst:0})");
            Check(!bed.soil.Busy, "half a second after the lift nothing moves any more");
        }

        /// <summary>The result must not depend on which way the grid lies, how high the world is, or on tile borders.</summary>
        static void OffAxis()
        {
            float[] drag = new float[4], dent = new float[4]; double vol = 0;
            for (int k = 0; k < 4; k++)
            {
                float high = k == 3 ? 37f : 0;
                var bed = new Bed(Ground("Utah_LooseSand"), 0.01f, high); var t = SoilTool.Box("finger", Finger, Vector3.zero, ToolSoil.Spacing(0.01f)); bed.tools.Add(t);
                var dir = k == 0 ? Vector3.right : k == 1 ? Vector3.back : k == 2 ? new Vector3(0.6f, 0, 0.8f) : Vector3.left;
                var rot = Quaternion.FromToRotation(Vector3.right, dir); if (k == 3) rot = Quaternion.Euler(0, 180, 0);
                var p = new Vector3(63.97f, high + 0.02f, -25.61f); t.SetPose(p, rot);
                var d = new List<float>();
                for (int i = 0; i < 280; i++) { p += Vector3.down * 0.05f * Dt; t.SetPose(p, rot); bed.Step(); }
                for (int i = 0; i < 800; i++) { p += dir * 0.05f * Dt; t.SetPose(p, rot); bed.Step(); if (i >= 400) d.Add(t.Soil.drag); }
                drag[k] = d.Average(); dent[k] = -bed.Range().lo * 1000; vol = Math.Max(vol, Math.Abs(bed.Volume()));
            }
            Check(drag.Max() - drag.Min() < 0.12f * drag.Average() && vol < (0.5f), $"dragged along +x, -z, 53 deg and -x (37 m up), 64 m from the origin, across tiles: drag {string.Join(" / ", drag.Select(v => v.ToString("0")))} N, largest volume error {vol:0.000} cm3 (float rounding)");
        }

        /// <summary>Things around it: a stone in the grid, rock, a slope steeper than sand can hold, spoil that is moved again and again.</summary>
        static void Mixed()
        {
            // pushed back and forth 10 times: the same soil isn't compacted over and over
            var bed = new Bed(Ground("Utah_LooseSand"), 0.01f); var t = SoilTool.Box("finger", Finger, Vector3.zero, ToolSoil.Spacing(0.01f)); bed.tools.Add(t);
            var p = new Vector3(0, 0.02f, 0); t.SetPose(p, Quaternion.identity);
            void Go(Bed b, SoilTool s, Vector3 to, float speed) { int n = Mathf.Max(1, Mathf.RoundToInt(Vector3.Distance(p, to) / speed / Dt)); Vector3 d = (to - p) / n; for (int i = 0; i < n; i++) { p += d; s.SetPose(p, Quaternion.identity); b.Step(); } }
            Go(bed, t, new Vector3(0, -0.03f, 0), 0.1f); double first = bed.soil.Compacted * 1e6;
            for (int k = 0; k < 10; k++) { Go(bed, t, new Vector3(0.1f, -0.03f, 0), 0.1f); Go(bed, t, new Vector3(0, -0.03f, 0), 0.1f); }
            Check(bed.soil.Compacted * 1e6 < first * 1.5 + 1 && Math.Abs(bed.Volume()) < 0.02, $"back and forth 10 times: compaction took {bed.soil.Compacted * 1e6:0.0} cm3 in all ({first:0.0} from the first push down), {bed.soil.Moved * 1e6:0} cm3 were moved, volume {bed.Volume():+0.000;-0.000}");

            long mem = GC.GetTotalMemory(true);
            for (int k = 0; k < 10; k++) { Go(bed, t, new Vector3(0.1f, -0.03f, 0), 0.1f); Go(bed, t, new Vector3(0, -0.03f, 0), 0.1f); }
            long more = GC.GetTotalMemory(false) - mem;
            Check(more < 100000, $"garbage: {more / 1000f:0.0} kB in 4000 steps");

            // into soil that was dug before: softer than untouched hardpack
            float Press(string ground, float depth, float loose)
            {
                var b = new Bed(Ground(ground), 0.01f); var f = SoilTool.Box("finger", Finger, Vector3.zero, ToolSoil.Spacing(0.01f)); b.tools.Add(f);
                if (loose > 0)
                {
                    // a bed of spoil that deep, 40 cm square, as left by digging: back at its old level, the floor below
                    var pt = new SoilField.Patch { withFloor = true };
                    b.field.Fetch(pt, -20, -20, 40, 40);
                    for (int k = 0; k < 1600; k++) { pt.fl[k] = pt.h[k] - loose; pt.mark[k] = 1; pt.sy[k] = 0; }
                    b.field.Store(pt);
                }
                p = new Vector3(0, 0.02f, 0); f.SetPose(p, Quaternion.identity);
                Go(b, f, new Vector3(0, -depth, 0), 0.05f);
                return f.Soil.bearing;
            }
            float fresh = Press("Utah_Hardpack", 0.01f, 0), dug = Press("Utah_Hardpack", 0.01f, 0.03f), bottom = Press("Utah_Hardpack", 0.034f, 0.03f), sandF = Press("Utah_LooseSand", 0.03f, 0), sandD = Press("Utah_LooseSand", 0.03f, 0.05f);
            Check(dug < 0.1f * fresh && bottom > 5 * dug && Mathf.Abs(sandF - sandD) < 0.05f * sandF, $"hardpack: {fresh:0} N to go 10 mm in, {dug:0} N where it was dug up 30 mm deep before, {bottom:0} N once 4 mm into the firm bottom; sand 30 mm: {sandF:0} N fresh, {sandD:0} N dug up");

            // sandstone gives nothing, and nothing happens to it
            bed = new Bed(Ground("Utah_Slickrock"), 0.01f); t = SoilTool.Box("finger", Finger, Vector3.zero, ToolSoil.Spacing(0.01f)); bed.tools.Add(t); p = new Vector3(0, 0.02f, 0); t.SetPose(p, Quaternion.identity);
            Go(bed, t, new Vector3(0, -0.02f, 0), 0.1f);
            Check(!t.Soil.inSoil && bed.Range() == (0f, 0f), "slickrock stays as it is");

            // a 40 deg sand slope (steeper than it can hold): one touch must not set the whole hill going
            var g = Ground("Utah_LooseSand"); bed = new Bed(g, 0.01f, 0, Mathf.Tan(40 * Mathf.Deg2Rad)); t = SoilTool.Box("finger", Finger, Vector3.zero, ToolSoil.Spacing(0.01f)); bed.tools.Add(t); p = new Vector3(0, 0.02f, 0); t.SetPose(p, Quaternion.identity);
            Go(bed, t, new Vector3(0, -0.03f, 0), 0.1f); Go(bed, t, new Vector3(0, 0.1f, 0), 0.1f);
            for (int i = 0; i < 600; i++) bed.Step();
            int far = 0; foreach (var tile in bed.field.Tiles) for (int k = 0; k < tile.d.Length; k++) if (Mathf.Abs(tile.d[k]) > 1e-4f && Mathf.Abs(tile.tx * 64 + k % 64) > 60) far++;
            Check(!bed.soil.Busy && far == 0, $"a 40 deg slope: {(bed.soil.Busy ? "still moving" : "at rest")} 3 s after one touch, {far} cells changed more than 60 cm away");

            // a stone in the finger's way stays, with its cells
            var stone = GameObject.CreatePrimitive(PrimitiveType.Sphere); stone.transform.localScale = Vector3.one * 0.06f; stone.transform.position = new Vector3(0.08f, 0, 0); Physics.SyncTransforms();
            try
            {
                bed = new Bed(g, 0.01f); bed.field.AddRock(stone.GetComponent<Collider>()); var pt = new SoilField.Patch(); bed.field.Height(0, 0, pt); bed.field.AddRock(stone.GetComponent<Collider>());
                float before = bed.field.Height(0.08f, 0, pt);
                t = SoilTool.Box("finger", Finger, Vector3.zero, ToolSoil.Spacing(0.01f)); bed.tools.Add(t); p = new Vector3(0, 0.02f, 0); t.SetPose(p, Quaternion.identity);
                Go(bed, t, new Vector3(0, -0.03f, 0), 0.1f); Go(bed, t, new Vector3(0.12f, -0.03f, 0), 0.1f); Go(bed, t, new Vector3(0.12f, 0.05f, 0), 0.1f);
                float after = bed.field.Height(0.08f, 0, pt);
                Check(before > 0.025f && Mathf.Abs(after - before) < 1e-4f, $"a stone in the way keeps its cells: its top {before * 1000:0.0} mm before, {after * 1000:0.0} mm after");
            }
            finally { UnityEngine.Object.DestroyImmediate(stone); }
        }

        /// <summary>The stepper arm's own fingers (Arm.prefab), closed, pointing down.</summary>
        static void Arm()
        {
            var go = (GameObject)PrefabUtility.InstantiatePrefab(AssetDatabase.LoadAssetAtPath<GameObject>(ArmPrefab));
            try
            {
                Physics.SyncTransforms();
                var bodies = go.GetComponentsInChildren<ArticulationBody>();
                var hand = bodies.First(b => b.name == "link_6");
                var tools = new List<SoilTool>(); var at = new List<(Vector3 p, Quaternion r)>();
                // pointing down: the hand's approach (+y of link_6) turned to -y, the tips on one level; closed: each finger slid until the pads meet
                var turn = Quaternion.FromToRotation(hand.transform.up, Vector3.down);
                var fingers = bodies.Where(b => b.name == "finger_left" || b.name == "finger_right").ToArray();
                var slide = (fingers[0].transform.rotation * fingers[0].anchorRotation * Vector3.right).normalized;
                var sw = Stopwatch.StartNew();
                var mid = new Vector3[2]; var half = new float[2]; var tip = new float[2];
                for (int i = 0; i < 2; i++)
                {
                    var cols = fingers[i].GetComponentsInChildren<Collider>();
                    tools.Add(SoilTool.FromColliders(fingers[i].name, cols, fingers[i].transform, ToolSoil.Spacing(0.01f)));
                    var pads = cols.Where(c => c.sharedMaterial != null).ToArray();
                    float Reach(Collider[] cs, Vector3 d) => cs.Max(c => Vector3.Dot(c.ClosestPoint(hand.transform.position + d * 5), d));
                    float a = Reach(pads, slide), b = -Reach(pads, -slide);
                    mid[i] = slide * ((a + b) / 2); half[i] = (a - b) / 2; tip[i] = Reach(cols, hand.transform.up);
                }
                double built = sw.Elapsed.TotalMilliseconds;
                // the two pads side by side round x = 0
                float s0 = Vector3.Dot(mid[0], slide), s1 = Vector3.Dot(mid[1], slide), meet = (s0 + s1) / 2, sign = Mathf.Sign(s1 - s0);
                var shift = new[] { slide * (meet - sign * half[0] - s0), slide * (meet + sign * half[1] - s1) };
                sb.AppendLine($"  the stepper arm's fingers: {tools[0].Points} + {tools[1].Points} points, made in {built:0} ms; pads {2000 * half[0]:0.0} / {2000 * half[1]:0.0} mm deep along the slide");
                foreach (string ground in new[] { "Mdrs_WashSand", "Mdrs_BentoniteCrust", "Mdrs_GravelLag", "Mdrs_Hardpack" })
                {
                    var bed = new Bed(Ground(ground), 0.01f); bed.tools.AddRange(tools); foreach (var t in tools) t.Reset();
                    Vector3 tipsAt = hand.transform.up * Mathf.Max(tip[0], tip[1]) + slide * meet;
                    Vector3 c = hand.transform.position; c = tipsAt + Vector3.ProjectOnPlane(Vector3.ProjectOnPlane(c, hand.transform.up), slide);
                    Vector3 p = new Vector3(0, 0.02f, 0);
                    void Place() { for (int i = 0; i < 2; i++) { var b = fingers[i].transform; tools[i].SetPose(p + turn * (b.position + shift[i] - c), turn * b.rotation); } }
                    Place();
                    float at60 = float.NaN, at50mm = 0, deep = 0; var along = turn * slide; along.y = 0; along.Normalize();
                    for (int i = 0; i < 280; i++)
                    {
                        p += Vector3.down * 0.05f * Dt; Place(); bed.Step();
                        float N = tools.Sum(t => t.Soil.bearing); deep = -p.y * 1000;
                        if (float.IsNaN(at60) && N >= 60) at60 = deep;
                        at50mm = N;
                    }
                    double before = bed.soil.Moved, pushUs = bed.Mean; bed.ticks = bed.worst = 0; bed.steps = 20;
                    var drag = new List<float>();
                    // dragged as in the sim: the soil every second step
                    if (ground != "Mdrs_Hardpack") for (int i = 0; i < 400; i++) { p += along * 0.1f * Dt; Place(); bed.Step(2 * Dt); if (i >= 200) drag.Add(tools.Sum(t => t.Soil.drag)); }
                    bool fast = bed.Mean / 2 < 150;
                    Check(Math.Abs(bed.Volume()) < 0.02 && fast, $"{ground}: 60 N pushes the closed tips {at60:0.0} mm in, 50 mm take {at50mm:0} N; {(bed.soil.Moved - before) * 1e6 / 400:0.0} cm3 moved per soil step, dragged there the way they close {(drag.Count > 0 ? drag.Average().ToString("0") + " N" : "- ")}; volume {bed.Volume():+0.0000;-0.0000} cm3; us per physics step with the soil every 2nd: {pushUs / 2:0} going in, {bed.Mean / 2:0} dragging (a soil step {bed.Mean:0}, worst {bed.worst:0})");
                }
            }
            finally { UnityEngine.Object.DestroyImmediate(go); }
        }
    }
}
