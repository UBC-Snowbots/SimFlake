using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// The EQUIPMENT SERVICING task (rules 1.d) on the URC site: "operating from the same C2 station on an adjacent course"; the rover
    /// travels "up to 100 m across relatively flat terrain" to a mock-up lander; everything to work on is between the ground and 1.5 m.
    /// URC hasn't published the course, so the lander's place is our choice (claude/servicing.md): the open hardpack plain south of the
    /// autonomy C2, ~90 m out, snapped to the flattest ground clear of shrubs and boulders, in radio view of the mast. The autonomy course
    /// goes east from the same C2; its objects are off in this task.
    ///
    /// What stands on the course:
    ///   - the mock lander (LanderBuilder: the placeholder with the keyboard panel, the locks and key, the valve, buttons, switches,
    ///     knobs; /sim/keyboard/*, /sim/lander/*), its front toward the rover start;
    ///   - STATIC STAND-INS (not working yet) for the rest of 1.d.ii: a drawer and a latched hinged panel on the lander's front, a 1.5"
    ///     cam-lock fuel inlet on its left side, a fuel tank with its hose lying on the ground, and the sample tube (in a rack) and the
    ///     open cache container by the rover start (the rover cases the sample and carries the cache to the lander).
    /// Built with the other tasks (BuildTasks); in place: UpdateTasksFromCommandLine.
    /// </summary>
    public static partial class UrcSiteBuilder
    {
        // ------------------------------------------------------------------ layout (site metres)
        /// <summary>Where the lander goes before the snap: ~90 m south of the C2 on the pale plain (the aerial photo, the lidar: under 1 deg
        /// within 4 m, the lane to it under 5 deg, hardpack all the way, shrubs 6 m or more from the lane).</summary>
        static Vector2 SvcLander = new Vector2(-610, 498);
        const float SvcSnapRadius = 10f, SvcStartFromC2 = 9f;
        static Vector2 SvcStart, SvcStation, SvcAstronaut, SvcCamera;
        static float SvcYaw;        // heading from the start to the lander

        public const string ServicingCourseName = "Equipment servicing course (rules 1.d)";

        /// <summary>The lander's snap, the start, the sample station, astronaut and camera spots. Adds their clear zones.</summary>
        static void SnapServicing()
        {
            var shrubs = Csv(Src + "/shrubs.csv").Select(s => new Vector3(s[0], s[1], s[2])).ToArray();
            var boulders = Csv(Src + "/boulders.csv").Select(s => new Vector3(s[0], s[1], s[2])).ToArray();
            float Gap(Vector2 q, Vector3[] items) => items.Length == 0 ? 1e9f : items.Min(k => new Vector2(k.x - q.x, k.y - q.y).magnitude - k.z);
            // flattest 4 m round the lander (its 1.2 x 0.6 m plinth, the tank and the rover beside it), no shrub within 5 m or boulder within 8 m
            Vector2 best = SvcLander; float bs = float.PositiveInfinity;
            for (float dz = -SvcSnapRadius; dz <= SvcSnapRadius; dz += 2)
            for (float dx = -SvcSnapRadius; dx <= SvcSnapRadius; dx += 2)
            {
                var q = SvcLander + new Vector2(dx, dz);
                if (Gap(q, shrubs) < 5f || Gap(q, boulders) < 8f || SoilAt(q.x, q.y) == Soil.WashSand) continue;
                float s = MaxSlope(q, 4) + 0.1f * new Vector2(dx, dz).magnitude;
                if (s < bs) { bs = s; best = q; }
            }
            if (float.IsPositiveInfinity(bs)) Debug.LogWarning("[UrcSite] servicing: no shrub-free flat spot for the lander near " + SvcLander);
            SvcLander = best;
            Vector2 d = (SvcLander - C2).normalized, right = new Vector2(d.y, -d.x);
            SvcYaw = Mathf.Atan2(d.x, d.y) * Mathf.Rad2Deg;
            // the rover waits beside the C2 facing the lander; the tube and the cache a few metres ahead on its left; the astronaut
            // (a team member) by the C2; the camera off to the side, the C2, the rover, the station and the lane beyond
            SvcStart = C2 + d * SvcStartFromC2;
            SvcStation = SvcStart + d * 3.2f - right * 1.3f;
            SvcAstronaut = C2 + d * 4.5f + right * 2.6f;
            SvcCamera = SvcStart - d * 5f + right * 8f;
            keepClear.Add(new Vector3(SvcLander.x, SvcLander.y, 6f));
            keepClear.Add(new Vector3(SvcStart.x, SvcStart.y, 4f));
            keepClear.Add(new Vector3(SvcStation.x, SvcStation.y, 2.5f));
            report.AppendLine(string.Format(CultureInfo.InvariantCulture,
                "servicing lander ({0:F0}, {1:F0}): {2:F0} m from the start, steepest within 4 m {3:F1} deg, nearest shrub {4:F1} m, boulder {5:F1} m, soil {6}",
                SvcLander.x, SvcLander.y, Vector2.Distance(SvcStart, SvcLander), MaxSlope(SvcLander, 4), Gap(SvcLander, shrubs), Gap(SvcLander, boulders), SoilAt(SvcLander.x, SvcLander.y)));
        }

        /// <summary>The servicing course and its task (markers in site coordinates; no origin: the same C2 as autonomy, the scene as saved).</summary>
        static TaskSite.Task BuildServicingTask()
        {
            var g = new GameObject(ServicingCourseName).transform;
            g.SetParent(root, false);
            Vector2 d = (SvcLander - C2).normalized;
            // the lander's front (its -z) toward the rover start
            Vector2 f = (SvcStart - SvcLander).normalized;
            float yaw = Mathf.Atan2(-f.x, -f.y) * Mathf.Rad2Deg;
            var lg = Group(g, "Lander", OnGround(SvcLander), yaw);
            var lander = LanderOnPlinth(lg, OnGround(SvcLander), yaw);
            LanderStandIns(lander);
            FuelTank(g, lander);
            SampleStation(g, SvcStation, Mathf.Atan2(d.x, d.y) * Mathf.Rad2Deg);     // front (-z) toward the rover start

            LatLon(SvcStart.x, SvcStart.y, out double lat, out double lon);
            var markers = new GameObject("Task markers").transform;
            markers.SetParent(g, false);
            var cam = TaskMarker(markers, "camera", OnGround(SvcCamera, 3.0f), 0);
            cam.LookAt(OnGround(SvcStart + d * 10f, 0.6f));
            return new TaskSite.Task
            {
                id = "servicing",
                roverStart = TaskMarker(markers, "rover start", OnGround(SvcStart), SvcYaw),
                latitude = lat, longitude = lon, altitude = Ground(SvcStart) + Y0,
                astronaut = TaskMarker(markers, "astronaut", OnGround(SvcAstronaut, 0.05f), SvcYaw),
                viewCamera = cam,
                only = new[] { g.gameObject },
            };
        }

        static Transform TaskMarker(Transform parent, string name, Vector3 pos, float yaw)
        {
            var t = new GameObject(name).transform;
            t.SetParent(parent, false);
            t.SetPositionAndRotation(pos, Quaternion.Euler(0, yaw, 0));
            return t;
        }

        /// <summary>The mock lander (LanderBuilder) on a steel plinth sunk into the ground (the ground isn't flat under its 1.2 x 0.6 m),
        /// its front sheet's centre over <paramref name="at3"/>, facing -z of <paramref name="g"/> (whose rotation is <paramref name="yaw"/>).</summary>
        static Transform LanderOnPlinth(Transform g, Vector3 at3, float yaw)
        {
            var rot = Quaternion.Euler(0, yaw, 0);
            Vector2 W(float x, float z) { var v = at3 + rot * new Vector3(x, 0, z); return new Vector2(v.x, v.z); }
            float pw = LanderBuilder.Width + 0.1f, pd = LanderBuilder.Depth + 0.1f, pz = LanderBuilder.Depth / 2;
            float top = Enumerable.Range(0, 9).Max(k => Ground(W((k % 3 - 1) * pw / 2, pz + (k / 3 - 1) * pd / 2)));
            var plinth = Group(g, "Plinth", new Vector3(at3.x, top, at3.z), yaw);
            Prim(PrimitiveType.Cube, plinth, "plinth (steel, sunk into the ground)", new Vector3(0, -0.06f, pz), new Vector3(pw, 0.14f, pd), M("StandSteel", new Color(0.2f, 0.22f, 0.24f), 0.4f, 0.5f));
            return LanderBuilder.Build(g, g, g.InverseTransformPoint(new Vector3(at3.x, top + 0.01f, at3.z)), 0,
                (n, c, metallic, smooth) => M(n, c, smooth, metallic));
        }

        // ------------------------------------------------------------------ static stand-ins (PLACEHOLDERS, nothing moves yet)

        /// <summary>A cylinder from <paramref name="a"/> to <paramref name="b"/> (world), <paramref name="dia"/> across.</summary>
        static GameObject Rod(Transform parent, string name, Vector3 a, Vector3 b, float dia, Material mat, bool collider = false)
        {
            var go = Prim(PrimitiveType.Cylinder, parent, name, Vector3.zero, Vector3.one, mat, default, collider);
            go.transform.SetPositionAndRotation((a + b) * 0.5f, Quaternion.FromToRotation(Vector3.up, b - a));
            go.transform.localScale = new Vector3(dia, Vector3.Distance(a, b) * 0.5f, dia);
            return go;
        }

        // Lander-local places of the stand-ins (origin on the floor under the front sheet's centre, front at z = 0 facing -z, +x right).
        // Free space on the front sheet: under the keyboard panel (it ends at 0.685 m) and under the control plate (0.70 m), between
        // the valve's pipe (x -0.58..-0.22) and the right edge.
        static readonly Vector3 SvcDrawer = new Vector3(0f, 0.42f, 0f), SvcDrawerSize = new Vector3(0.40f, 0.18f, 0.40f);
        static readonly Vector3 SvcPanel = new Vector3(0.40f, 0.34f, 0f), SvcPanelSize = new Vector3(0.30f, 0.30f, 0.30f);
        static readonly Vector3 SvcInlet = new Vector3(-LanderBuilder.Width / 2, 0.55f, 0.30f);
        const float CamLockOD = 0.049f;     // 1-1/2" cam-lock adapter, ~1.94 in across the lip (type A/F, published dimension tables)

        /// <summary>The drawer, the latched hinged panel and the fuel inlet on the lander (1.d.ii; E4, E5, E9 in urc-interactables.md):
        /// static stand-ins, sizes our guesses (the rules give none). The drawer's slot is sized to the cache lying on its side.</summary>
        static void LanderStandIns(Transform lander)
        {
            var g = new GameObject("Static stand-ins (PLACEHOLDERS: drawer, latched panel, fuel inlet)").transform;
            g.SetParent(lander, false);
            var sheet = M("Lander_Sheet", new Color(0.78f, 0.79f, 0.8f), 0.3f, 0.1f);
            var grey = M("Lander_DarkGrey", new Color(0.25f, 0.27f, 0.29f), 0.35f, 0.2f);
            var steel = M("Lander_Steel", new Color(0.66f, 0.67f, 0.68f), 0.55f, 0.8f);
            var alu = M("CamLock_Aluminium", new Color(0.80f, 0.80f, 0.78f), 0.55f, 0.85f);
            var ink = new Color(0.08f, 0.08f, 0.08f);
            Transform L(string name, Vector3 at, Quaternion r = default)
            {
                var t = new GameObject(name).transform; t.SetParent(g, false);
                t.localPosition = at; t.localRotation = r == default ? Quaternion.identity : r;
                return t;
            }

            // drawer (E4): a housing behind the sheet, the front on it with a bar pull; closed, as the task starts
            var dr = L("Drawer (E4, static: closed)", SvcDrawer);
            Prim(PrimitiveType.Cube, dr, "housing (behind the sheet)", new Vector3(0, 0, LanderBuilder.Sheet + SvcDrawerSize.z / 2), SvcDrawerSize + new Vector3(0.02f, 0.02f, 0), sheet);
            Prim(PrimitiveType.Cube, dr, "drawer front", new Vector3(0, 0, -0.008f), new Vector3(SvcDrawerSize.x, SvcDrawerSize.y, 0.012f), grey);
            foreach (float x in new[] { -0.064f, 0.064f })
                Prim(PrimitiveType.Cube, dr, "pull post", new Vector3(x, 0, -0.03f), new Vector3(0.012f, 0.012f, 0.032f), steel, default, false);
            Prim(PrimitiveType.Cylinder, dr, "pull bar (160 mm, 12 mm)", new Vector3(0, 0, -0.046f), new Vector3(0.012f, 0.08f, 0.012f), steel, new Vector3(0, 0, 90), false);
            Label(dr, "DRAWER", new Vector3(0, SvcDrawerSize.y / 2 + 0.018f, -0.0008f), 0.0013f, ink);

            // latched hinged panel (E5): a door over a compartment, piano hinge on its left, a draw latch on its right
            var pn = L("Latched hinged panel (E5, static: latched shut)", SvcPanel);
            float pw = SvcPanelSize.x, ph = SvcPanelSize.y;
            Prim(PrimitiveType.Cube, pn, "compartment (behind the sheet)", new Vector3(0, 0, LanderBuilder.Sheet + SvcPanelSize.z / 2), SvcPanelSize, sheet);
            Prim(PrimitiveType.Cube, pn, "door (2 mm)", new Vector3(0, 0, -0.004f), new Vector3(pw, ph, 0.002f), grey);
            Prim(PrimitiveType.Cylinder, pn, "piano hinge", new Vector3(-pw / 2 - 0.004f, 0, -0.006f), new Vector3(0.009f, ph / 2 - 0.01f, 0.009f), steel, default, false);
            Prim(PrimitiveType.Cube, pn, "latch base (on the sheet)", new Vector3(pw / 2 + 0.026f, 0, -0.006f), new Vector3(0.03f, 0.05f, 0.012f), steel, default, false);
            Prim(PrimitiveType.Cube, pn, "latch lever (draw latch, closed)", new Vector3(pw / 2 + 0.008f, 0, -0.016f), new Vector3(0.06f, 0.014f, 0.008f), steel, default, false);
            Prim(PrimitiveType.Cube, pn, "keeper (on the door)", new Vector3(pw / 2 - 0.02f, 0, -0.008f), new Vector3(0.02f, 0.03f, 0.006f), steel, default, false);
            Prim(PrimitiveType.Cube, pn, "knob pull", new Vector3(pw / 2 - 0.05f, -0.06f, -0.017f), new Vector3(0.025f, 0.025f, 0.025f), steel, default, false);
            Label(pn, "PANEL", new Vector3(0, ph / 2 + 0.018f, -0.0008f), 0.0013f, ink);

            // fuel inlet (E9): a plate across the left side's uprights, a pipe stub out of it, the 1.5" male cam-lock adapter on the end
            var inl = L("Fuel inlet (E9, static: 1.5 in cam-lock adapter)", SvcInlet);
            Prim(PrimitiveType.Cube, inl, "side plate", new Vector3(-0.0015f, 0, 0), new Vector3(0.003f, 0.40f, LanderBuilder.Depth - 0.08f), sheet);
            Prim(PrimitiveType.Cylinder, inl, "pipe stub (1.5 in, 48 mm)", new Vector3(-0.05f, 0, 0), new Vector3(0.048f, 0.05f, 0.048f), steel, new Vector3(0, 0, 90));
            Prim(PrimitiveType.Cylinder, inl, "adapter body", new Vector3(-0.1125f, 0, 0), new Vector3(CamLockOD, 0.0125f, CamLockOD), alu, new Vector3(0, 0, 90), false);
            Prim(PrimitiveType.Cylinder, inl, "adapter groove (the cam arms seat here)", new Vector3(-0.131f, 0, 0), new Vector3(0.043f, 0.006f, 0.043f), alu, new Vector3(0, 0, 90), false);
            Prim(PrimitiveType.Cylinder, inl, "adapter nose", new Vector3(-0.149f, 0, 0), new Vector3(CamLockOD, 0.012f, CamLockOD), alu, new Vector3(0, 0, 90), false);
            Label(inl, "FUEL INLET", new Vector3(-0.004f, 0.11f, 0), 0.0013f, ink);
            inl.Find("Label: FUEL INLET").localRotation = Quaternion.Euler(0, 90, 0);    // reads from the left (a TextMesh reads from its -z)
        }

        /// <summary>The fuel tank (a 55 gal steel drum: what URC uses isn't given) to the lander's left, its 1.5" hose lying on the
        /// ground with the cam-lock coupler (type C, arms open) at the free end, a metre short of the inlet. Static.</summary>
        static void FuelTank(Transform parent, Transform lander)
        {
            var g = new GameObject("Fuel tank + hose (E9, static stand-in)").transform;
            g.SetParent(parent, false);
            var red = M("FuelDrumRed", new Color(0.62f, 0.08f, 0.06f), 0.45f, 0.3f);
            var hoseMat = M("HoseBlack", new Color(0.06f, 0.06f, 0.07f), 0.3f);
            var steel = M("Lander_Steel", new Color(0.66f, 0.67f, 0.68f), 0.55f, 0.8f);
            var alu = M("CamLock_Aluminium", new Color(0.80f, 0.80f, 0.78f), 0.55f, 0.85f);
            const float R = 0.292f, H = 0.88f, hose = 0.05f;
            Vector3 W(float x, float z) => lander.TransformPoint(new Vector3(x, 0, z));
            Vector3 drumC = W(SvcInlet.x - 2.6f, SvcInlet.z);
            Vector3 toLander = (W(SvcInlet.x, SvcInlet.z) - drumC); toLander.y = 0; toLander.Normalize();
            float gy = Ground(new Vector2(drumC.x, drumC.z));
            var drum = Group(g, "Fuel tank (PLACEHOLDER: 55 gal steel drum)", new Vector3(drumC.x, gy, drumC.z), Mathf.Atan2(toLander.x, toLander.z) * Mathf.Rad2Deg);
            Prim(PrimitiveType.Cylinder, drum, "drum (584 mm x 880 mm)", new Vector3(0, H / 2, 0), new Vector3(2 * R, H / 2, 2 * R), red);
            foreach (float y in new[] { 0.29f, 0.59f })
                Prim(PrimitiveType.Cylinder, drum, "rolling hoop", new Vector3(0, y, 0), new Vector3(2 * R + 0.02f, 0.012f, 2 * R + 0.02f), red, default, false);
            Prim(PrimitiveType.Cylinder, drum, "bung", new Vector3(0.15f, H + 0.008f, 0.1f), new Vector3(0.06f, 0.008f, 0.06f), steel, default, false);
            // outlet near the bottom toward the lander, then the hose: out, a loop toward the lander's front, ending on the ground
            Vector3 o0 = drum.TransformPoint(new Vector3(0, 0.10f, R - 0.01f)), o1 = drum.TransformPoint(new Vector3(0, 0.10f, R + 0.08f));
            Rod(g, "outlet nipple (1.5 in)", o0, o1, 0.048f, steel);
            Vector3 endPos = W(SvcInlet.x - 1.0f, SvcInlet.z - 0.25f);
            Vector3 side = lander.TransformDirection(Vector3.back);     // toward the lander's front
            var pts = new List<Vector3>();
            const int n = 18;
            for (int i = 0; i <= n; i++)
            {
                float t = (float)i / n;
                Vector3 p = Vector3.Lerp(o1, endPos, t) + side * (0.7f * Mathf.Sin(Mathf.PI * t));
                // off the outlet, down to the ground within two segments, then lying on it
                float lie = Ground(new Vector2(p.x, p.z)) + hose / 2;
                p.y = lie + Mathf.Max(0, o1.y - lie) * Mathf.Clamp01(1 - i / 2f);
                pts.Add(p);
            }
            float len = 0;
            for (int i = 0; i < n; i++)
            {
                Rod(g, "hose", pts[i], pts[i + 1], hose, hoseMat, i % 3 == 1);
                len += Vector3.Distance(pts[i], pts[i + 1]);
                if (i > 0) Prim(PrimitiveType.Sphere, g, "hose bend", Vector3.zero, Vector3.one * hose, hoseMat, default, false).transform.position = pts[i];
            }
            // type C coupler (hose shank) on the free end: body, the two cam arms open, ready to push onto the adapter
            Vector3 dir = (pts[n] - pts[n - 1]); dir.y = 0; dir.Normalize();
            var cp = new GameObject("cam-lock coupler (type C, 1.5 in, gasket cut to half: push-on)").transform;
            cp.SetParent(g, false);
            cp.SetPositionAndRotation(pts[n] + dir * 0.02f + Vector3.up * 0.012f, Quaternion.LookRotation(dir));
            Prim(PrimitiveType.Cylinder, cp, "shank", new Vector3(0, 0, 0.02f), new Vector3(0.045f, 0.025f, 0.045f), alu, new Vector3(90, 0, 0), false);
            Prim(PrimitiveType.Cylinder, cp, "coupler body", new Vector3(0, 0, 0.075f), new Vector3(0.066f, 0.03f, 0.066f), alu, new Vector3(90, 0, 0), false);
            foreach (float s in new[] { -1f, 1f })
                Prim(PrimitiveType.Cube, cp, "cam arm (open)", new Vector3(s * 0.045f, 0, 0.065f), new Vector3(0.010f, 0.014f, 0.075f), alu, new Vector3(0, s * -35f, 0), false);
            report.AppendLine(string.Format(CultureInfo.InvariantCulture, "servicing fuel tank: {0:F1} m of hose, its end {1:F1} m from the inlet",
                len, Vector3.Distance(pts[n], lander.TransformPoint(SvcInlet + new Vector3(-0.16f, 0, 0)))));
        }

        /// <summary>The sample tube (16 x 150 mm, capped, in a wooden rack) and the cache container (lid open, its turning lock, a
        /// 120 x 25 mm handle on the lid: 1.d.ii asks >= 10 cm long, <= 5 cm across, under 5 kg) on the ground, the group turned by
        /// <paramref name="yaw"/> (their front, -z, toward the rover start). Static stand-ins: the rover will pick them up once they are real props.</summary>
        static void SampleStation(Transform parent, Vector2 at, float yaw)
        {
            var g = Group(parent, "Sample tube + cache container (E2, E3, static stand-ins)", OnGround(at), yaw);
            var wood = M("TableTop", new Color(0.55f, 0.45f, 0.33f));
            var glass = M("TubeGlass", new Color(0.78f, 0.86f, 0.9f), 0.92f);
            var cap = M("TubeCapRed", new Color(0.8f, 0.12f, 0.1f), 0.4f);
            var alu = M("Cache_Aluminium", new Color(0.74f, 0.75f, 0.77f), 0.5f, 0.85f);
            var black = M("DarkPlastic", new Color(0.12f, 0.12f, 0.13f), 0.3f);
            var soilMat = M("SampleSoil", new Color(0.55f, 0.42f, 0.33f));
            float Gy(float x, float z) { var p = g.TransformPoint(new Vector3(x, 0, z)); return Ground(new Vector2(p.x, p.z)) - g.position.y; }

            // tube in a rack, 0.2 m to the left
            float ry = Gy(-0.2f, 0);
            var rack = new GameObject("Sample tube (16 x 150 mm) in a rack").transform;
            rack.SetParent(g, false); rack.localPosition = new Vector3(-0.2f, ry, 0);
            Prim(PrimitiveType.Cube, rack, "rack (wood)", new Vector3(0, 0.03f, 0), new Vector3(0.10f, 0.06f, 0.06f), wood);
            Prim(PrimitiveType.Cylinder, rack, "tube (glass)", new Vector3(0, 0.02f + 0.075f, 0), new Vector3(0.016f, 0.075f, 0.016f), glass, default, false);
            Prim(PrimitiveType.Cylinder, rack, "sample (soil, bottom 4 cm)", new Vector3(0, 0.02f + 0.02f, 0), new Vector3(0.0145f, 0.02f, 0.0145f), soilMat, default, false);
            Prim(PrimitiveType.Cylinder, rack, "screw cap", new Vector3(0, 0.02f + 0.15f + 0.007f, 0), new Vector3(0.019f, 0.008f, 0.019f), cap, default, false);

            // cache: a 110 mm aluminium can, 180 mm tall, 0.15 m to the right; the lid hinged at the back, open 110 deg
            float cy = Gy(0.15f, 0);
            var cache = new GameObject("Cache container (lid open)").transform;
            cache.SetParent(g, false); cache.localPosition = new Vector3(0.15f, cy, 0);
            const float cr = 0.055f, ch = 0.18f;
            Prim(PrimitiveType.Cylinder, cache, "body (110 x 180 mm)", new Vector3(0, ch / 2, 0), new Vector3(2 * cr, ch / 2, 2 * cr), alu);
            Prim(PrimitiveType.Cylinder, cache, "inside (dark)", new Vector3(0, ch - 0.001f, 0), new Vector3(2 * cr - 0.006f, 0.0012f, 2 * cr - 0.006f), black, default, false);
            // the turning lock: a quarter-turn wing knob on the front under the rim (it turns a cam over the closed lid's edge)
            Prim(PrimitiveType.Cylinder, cache, "lock boss", new Vector3(0, ch - 0.02f, -cr - 0.008f), new Vector3(0.024f, 0.009f, 0.024f), alu, new Vector3(90, 0, 0), false);
            Prim(PrimitiveType.Cube, cache, "lock wing (quarter turn)", new Vector3(0, ch - 0.02f, -cr - 0.021f), new Vector3(0.045f, 0.012f, 0.012f), black, default, false);
            Prim(PrimitiveType.Cube, cache, "hinge", new Vector3(0, ch, cr + 0.004f), new Vector3(0.04f, 0.01f, 0.008f), alu, default, false);
            var lid = new GameObject("lid (open 110 deg) + handle").transform;
            lid.SetParent(cache, false);
            lid.localPosition = new Vector3(0, ch, cr + 0.004f);
            lid.localRotation = Quaternion.Euler(110, 0, 0);
            Prim(PrimitiveType.Cylinder, lid, "lid", new Vector3(0, 0.006f, -cr - 0.004f), new Vector3(0.115f, 0.006f, 0.115f), alu, default, false);
            foreach (float x in new[] { -0.05f, 0.05f })
                Prim(PrimitiveType.Cube, lid, "handle post", new Vector3(x, 0.027f, -cr - 0.004f), new Vector3(0.012f, 0.03f, 0.012f), alu, default, false);
            Prim(PrimitiveType.Cylinder, lid, "handle (120 x 25 mm)", new Vector3(0, 0.048f, -cr - 0.004f), new Vector3(0.025f, 0.06f, 0.025f), black, new Vector3(0, 0, 90), false);
        }

        // ------------------------------------------------------------------ points file, checks, pictures

        /// <summary>Worlds/UrcSite/servicing.csv: the C2, the rover start, the lander and the other course objects.</summary>
        static void WriteServicingFile()
        {
            const double R = 6378137.0;
            LatLon(SvcStart.x, SvcStart.y, out double lat0, out double lon0);
            Vector3 mast = OnGround(C2, MastHeight);
            var sb = new StringBuilder();
            sb.AppendLine("# URC equipment servicing task (rules 1.d) on the URC site (generated by UrcSiteBuilder, don't edit). x = east, z = north.");
            sb.AppendLine("# Same C2 as the autonomy task, so the same scene coordinates: unity = site - (" + SiteShift.x.ToString("F0", CultureInfo.InvariantCulture) + ", " + SiteShift.z.ToString("F0", CultureInfo.InvariantCulture) + ").");
            sb.AppendLine("# sim_lat/sim_lon = what /gps/fix reports there with --task servicing (flat earth from this rover start); true_lat/true_lon = the real place.");
            sb.AppendLine("# radio_view = the C2 mast (3 m) sees 1 m above the ground there. Our choice of course: URC hasn't published it (1.d.i: up to 100 m, flat).");
            sb.AppendLine("name, unity_x, unity_z, sim_lat, sim_lon, true_lat, true_lon, elevation_m, soil, max_slope_within_2m_deg, from_start_m, bearing_deg, radio_view, site_x, site_z, note");
            void Row(string name, Vector2 p, string note)
            {
                double e = p.x - SvcStart.x, nn = p.y - SvcStart.y;
                double slat = lat0 + nn / R * 180 / System.Math.PI, slon = lon0 + e / (R * System.Math.Cos(lat0 * System.Math.PI / 180)) * 180 / System.Math.PI;
                LatLon(p.x, p.y, out double tlat, out double tlon);
                Vector2 v = p - SvcStart;
                float bearing = (Mathf.Atan2(v.x, v.y) * Mathf.Rad2Deg + 360) % 360;
                bool view = (p - C2).magnitude < 1 || Blocking(mast, OnGround(p, 1f)) <= 0;
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "{0}, {1:F1}, {2:F1}, {3:F7}, {4:F7}, {5:F7}, {6:F7}, {7:F1}, {8}, {9:F0}, {10:F0}, {11:F0}, {12}, {13:F1}, {14:F1}, {15}",
                    name, p.x - SiteShift.x, p.y - SiteShift.z, slat, slon, tlat, tlon, Ground(p) + Y0, SoilAt(p.x, p.y), MaxSlope(p, 2), v.magnitude, bearing, view ? "yes" : "no", p.x, p.y, note));
            }
            Row("C2", C2, $"Command and control station (the autonomy one, 1.d.i), antenna mast {MastHeight:F0} m.");
            Row("ROVER START", SvcStart, $"{SvcStartFromC2:F0} m from the C2 toward the lander, facing it. GNSS origin of the rovers in this task.");
            Row("SAMPLE STATION", SvcStation, "Sample tube in a rack and the open cache container on the ground (static stand-ins, E2 / E3).");
            Row("MOCK LANDER", SvcLander, "Centre of the lander's front sheet: keyboard + display, locks + key, valve, buttons / switches / knobs; drawer, latched panel (static).");
            var lander = Quaternion.Euler(0, Mathf.Atan2(-(SvcStart - SvcLander).normalized.x, -(SvcStart - SvcLander).normalized.y) * Mathf.Rad2Deg, 0);
            Vector3 tank = new Vector3(SvcLander.x, 0, SvcLander.y) + lander * new Vector3(SvcInlet.x - 2.6f, 0, SvcInlet.z);
            Row("FUEL TANK", new Vector2(tank.x, tank.z), "55 gal drum with the hose to connect to the lander's left-side fuel inlet (1.5 in cam lock; static stand-in, E9).");
            File.WriteAllText(Dir + "/servicing.csv", sb.ToString());
            AssetDatabase.ImportAsset(Dir + "/servicing.csv");
            report.Append(sb);
        }

        /// <summary>Logs the lane from the start to the lander (distance, slopes, soils, shrubs, radio view) and warns if a rule is broken.</summary>
        static void VerifyServicing()
        {
            Vector3 mast = OnGround(C2, MastHeight);
            float dist = Vector2.Distance(SvcStart, SvcLander), worst = 0, seenFrac = 0; int n = Mathf.CeilToInt(dist), seen = 0;
            var soils = new int[System.Enum.GetValues(typeof(Soil)).Length];
            for (int k = 0; k <= n; k++)
            {
                var p = Vector2.Lerp(SvcStart, SvcLander, (float)k / n);
                worst = Mathf.Max(worst, SlopeDeg(p.x, p.y)); soils[(int)SoilAt(p.x, p.y)]++;
                if (Blocking(mast, OnGround(p, 1f)) <= 0) seen++;
            }
            seenFrac = (float)seen / (n + 1);
            report.AppendLine(string.Format(CultureInfo.InvariantCulture,
                "servicing lane: {0:F0} m start -> lander (rule: up to 100 m), climb {1:+0.0;-0.0} m, steepest {2:F1} deg, radio view {3:P0}, soils {4}",
                dist, Ground(SvcLander) - Ground(SvcStart), worst, seenFrac,
                string.Join(", ", System.Enum.GetNames(typeof(Soil)).Select((s, i) => (s, i)).Where(t => soils[t.i] > 0).Select(t => $"{t.s} {(float)soils[t.i] / (n + 1):P0}"))));
            if (dist > 100) Debug.LogWarning($"[UrcSite] servicing: the lander is {dist:F0} m from the start (rule 1.d.i: up to 100 m)");
            if (worst > 8) Debug.LogWarning($"[UrcSite] servicing: {worst:F0} deg on the lane (1.d.i: relatively flat)");
            if (Blocking(mast, OnGround(SvcLander, 1f)) > 0) Debug.LogWarning("[UrcSite] servicing: the lander is out of radio view of the C2 mast");
        }

        /// <summary>Pictures of the servicing course (scene in site coordinates for the views; it is restored after).</summary>
        static void ServicingTaskShots(string dir)
        {
            Directory.CreateDirectory(dir);
            var scene = UnityEngine.SceneManagement.SceneManager.GetActiveScene();
            var shift = CurrentShift(scene);
            var course = Object.FindObjectsOfType<Transform>(true).First(t => t.name == ServicingCourseName).gameObject;
            var staged = Object.FindObjectsOfType<Transform>(true).FirstOrDefault(t => t.name == ServicingName)?.gameObject;
            bool stagedOn = staged != null && staged.activeSelf;
            course.SetActive(true);
            if (staged != null) staged.SetActive(false);
            var cam = new GameObject("shotcam").AddComponent<Camera>();
            cam.nearClipPlane = 0.05f; cam.farClipPlane = 14000;
            float shadow = QualitySettings.shadowDistance;
            void Shot(string name, int w, int h)
            {
                var rt = new RenderTexture(w, h, 24) { antiAliasing = 4 };
                cam.targetTexture = rt; cam.Render();
                RenderTexture.active = rt;
                var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
                tex.ReadPixels(new Rect(0, 0, w, h), 0, 0); tex.Apply();
                File.WriteAllBytes(Path.Combine(dir, name + ".jpg"), tex.EncodeToJPG(88));
                RenderTexture.active = null; cam.targetTexture = null;
                Object.DestroyImmediate(rt); Object.DestroyImmediate(tex);
            }
            Vector3 Wp(Vector3 sitePos) => sitePos - shift;
            Vector2 d = (SvcLander - C2).normalized, right = new Vector2(d.y, -d.x);
            cam.orthographic = true; cam.aspect = 1; cam.transform.rotation = Quaternion.Euler(90, 0, 0);
            QualitySettings.shadowDistance = 600;
            var mid = (C2 + SvcLander) / 2;
            cam.orthographicSize = 70; cam.transform.position = Wp(new Vector3(mid.x, 300, mid.y)); Shot("svc_map", 1400, 1400);
            QualitySettings.shadowDistance = 150;
            cam.orthographic = false; cam.fieldOfView = 50; cam.ResetAspect();
            var lander = Quaternion.Euler(0, Mathf.Atan2(-(SvcStart - SvcLander).normalized.x, -(SvcStart - SvcLander).normalized.y) * Mathf.Rad2Deg, 0);
            Vector3 LP(float x, float y, float z) { var v = new Vector3(SvcLander.x, Ground(SvcLander) + y, SvcLander.y) + lander * new Vector3(x, 0, z); return v; }
            foreach (var (name, from, to) in new[]
            {
                ("svc_start", OnGround(SvcCamera, 3.0f), OnGround(SvcStart + d * 10f, 0.6f)),
                ("svc_from_start", OnGround(SvcStart - d * 2f, 1.6f), OnGround(SvcLander, 0.8f)),
                ("svc_station", OnGround(SvcStation - d * 0.9f + right * 0.5f, 0.6f), OnGround(SvcStation, 0.08f)),
                ("svc_lander_front", LP(0.6f, 1.3f, -2.8f), LP(0, 0.7f, 0)),
                ("svc_lander_low", LP(0.3f, 0.6f, -1.4f), LP(0.2f, 0.4f, 0)),
                ("svc_inlet_tank", LP(-1.5f, 1.4f, -2.6f), LP(-1.6f, 0.3f, 0.3f)),
                ("svc_inlet_close", LP(-1.3f, 0.8f, 0.0f), LP(-0.75f, 0.55f, 0.3f)),
                ("svc_lander_to_c2", LP(-1.6f, 2.0f, 3.5f), OnGround(C2, 1.5f)),
            })
            {
                cam.transform.position = Wp(from); cam.transform.LookAt(Wp(to));
                Shot(name, 1600, 900);
            }
            QualitySettings.shadowDistance = shadow;
            Object.DestroyImmediate(cam.gameObject);
            course.SetActive(false);
            if (staged != null) staged.SetActive(stagedOn);
            Debug.Log($"[UrcSite] servicing pictures in {dir}");
        }
    }
}
