using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// The URC tasks that share the site (<see cref="TaskSite"/>): AUTONOMY (the layout in UrcSiteBuilder.cs, the scene's default),
    /// ASTROBIOLOGY (rules 1.b, its own C2) and EQUIPMENT SERVICING (rules 1.d, the autonomy C2, UrcSiteBuilderServicing.cs), each with
    /// its own rover start; the player picks one on the title (TASK) or with --task.
    ///
    /// Astrobiology: teams pick sites of biological interest within 0.5 km of the C2 (1.b.ii), with radio line of sight from the
    /// C2 (3.d.ii). The sites are not marked, only the overall site (Q&A Astro Q5). URC hasn't said where the course will be; the C2
    /// here is our choice (claude/astrobiology.md, how it was picked): on the plain east of the main wash, with all three NRCS soil
    /// map units of the square mile, the wash, red and banded Brushy Basin mudstone badlands, white sandstone ledges and a butte
    /// inside the 0.5 km. The C2 is snapped to flat ground clear of shrubs and boulders.
    ///   Full rebuild: part of BuildFromCommandLine. In place (no world rebuild):
    ///   -executeMethod SimFlake.EditorTools.UrcSiteBuilder.UpdateTasksFromCommandLine [-screenshots dir]
    /// </summary>
    public static partial class UrcSiteBuilder
    {
        // ------------------------------------------------------------------ astrobiology layout (site metres)
        static Vector2 AstroC2 = new Vector2(-345, -125);
        /// <summary>Where the C2's open side faces: the banded Brushy Basin badlands, the far end of the site.</summary>
        static readonly Vector2 AstroFacing = new Vector2(-745, -318);
        const float AstroRadius = 500f, AstroStakeSpacing = 25f, AstroSnapRadius = 20f;
        static Vector2 AstroStart, AstroAstronaut, AstroCamera;
        static float AstroYaw;

        public const string TasksName = "Tasks (TaskSite: AUTONOMY / ASTROBIOLOGY / SERVICING)";
        static readonly string[] OldTasksNames = { "Tasks (TaskSite: AUTONOMY / ASTROBIOLOGY)" };
        public const string AstroName = "Astrobiology site (rules 1.b)";
        public const string AutonomyMarkersName = "Autonomy task (markers)";

        /// <summary>Places worth a look, for people practising (and the notes): NOT marked in the world, as at URC (Q&A Astro Q5).
        /// Picked on the aerial photo and the lidar; the geology is what the photo and the published maps suggest, not checked on the ground.</summary>
        static (string name, Vector2 p, Soil? want, string note)[] AstroPoints =
        {
            ("Main wash", new Vector2(-400, -150), Soil.WashSand, "Sandy bed of the main N-S drainage just west of the C2: moisture lasts longest here after rain."),
            ("Sandy fan", new Vector2(-150, -110), Soil.Hardpack, "Alluvial fan in the NRCS Sheppard-Leebench unit: loamy fine sand (Sheppard) or a sodic clay-loam subsoil at 5-28 cm (Leebench: EC 10 dS/m, pH 8.8-10)."),
            ("Red mudstone bank", new Vector2(-425, -215), Soil.BentoniteClay, "Red / purple mudstone in the wash's west bank (Brushy Basin Member, Morrison Fm.): clay, gypsum, saline (NRCS Chipeta: EC ~12 dS/m)."),
            ("Shrub plain", new Vector2(-520, -170), Soil.Hardpack, "Pale flat with shadscale between the wash and the badlands: fertile islands of organic matter under the shrubs, crust between them."),
            ("White-capped ridge", new Vector2(-475, -360), Soil.Sandstone, "NE-SW ridge with a pale sandstone cap over red mudstone; talus on its flanks."),
            ("Red knobs", new Vector2(-578, -392), Soil.BentoniteClay, "Two red-brown mudstone knobs with white sandstone rims."),
            ("White ledge", new Vector2(-635, -362), Soil.Sandstone, "Arc of white sandstone ledge above mudstone slopes: a contact between units, rock samples."),
            ("Banded badlands", new Vector2(-745, -318), Soil.BentoniteClay, "Banded grey / purple / red bentonitic mudstone (Brushy Basin) with popcorn crust: the classic MDRS Mars analogue (clays as on Gale crater's floor)."),
            ("Dark red slope", new Vector2(-770, -180), null, "Dark red-brown mudstone slope at the west edge of the site."),
            ("South butte", new Vector2(-268, -512), Soil.Sandstone, "Small sandstone-capped butte south of the C2 (NRCS Badland-Rock outcrop unit)."),
            ("North knobs", new Vector2(-262, 168), Soil.BentoniteClay, "Red mudstone knobs north of the C2, on the edge of the Chipeta-Badland unit."),
        };

        /// <summary>The astrobiology C2, rover start, astronaut and camera spots, from the layout. Adds their clear zones (no shrubs or stones).</summary>
        static void SnapAstro()
        {
            var shrubs = Csv(Src + "/shrubs.csv").Select(s => new Vector3(s[0], s[1], s[2])).ToArray();
            var boulders = Csv(Src + "/boulders.csv").Select(s => new Vector3(s[0], s[1], s[2])).ToArray();
            float Gap(Vector2 q, Vector3[] items) => items.Length == 0 ? 1e9f : items.Min(k => new Vector2(k.x - q.x, k.y - q.y).magnitude - k.z);
            // flattest 6 m round the C2 (canopy + tables + mast), nothing growing within 7 m or lying within 10 m, not far from where it was put
            Vector2 best = AstroC2; float bs = float.PositiveInfinity;
            for (float dz = -AstroSnapRadius; dz <= AstroSnapRadius; dz += 2)
            for (float dx = -AstroSnapRadius; dx <= AstroSnapRadius; dx += 2)
            {
                var q = AstroC2 + new Vector2(dx, dz);
                if (Gap(q, shrubs) < 7f || Gap(q, boulders) < 10f || SoilAt(q.x, q.y) == Soil.WashSand) continue;
                float s = MaxSlope(q, 6) + 0.1f * new Vector2(dx, dz).magnitude;
                if (s < bs) { bs = s; best = q; }
            }
            if (float.IsPositiveInfinity(bs)) Debug.LogWarning("[UrcSite] astrobiology: no shrub-free flat spot for the C2 near " + AstroC2);
            AstroC2 = best;
            Vector2 dir = (AstroFacing - AstroC2).normalized, right = new Vector2(dir.y, -dir.x);
            AstroYaw = Mathf.Atan2(dir.x, dir.y) * Mathf.Rad2Deg;
            // the rover waits in front of the canopy, facing the course; the astronaut (a team member) beside it; the camera behind
            AstroStart = AstroC2 + dir * 9f;
            AstroAstronaut = AstroC2 + dir * 3.5f - right * 3.2f;
            AstroCamera = AstroC2 + dir * 3f - right * 12f;      // off the canopy's open side: the C2, the rover and the course beyond
            // each place onto the ground it is about (the soil map is 1 m; the points were picked on a 0.5 m photo by eye)
            for (int i = 0; i < AstroPoints.Length; i++)
            {
                if (AstroPoints[i].want == null || SoilAt(AstroPoints[i].p.x, AstroPoints[i].p.y) == AstroPoints[i].want) continue;
                Vector2 p0 = AstroPoints[i].p, found = p0; float bd = float.PositiveInfinity;
                for (int dz = -40; dz <= 40; dz++) for (int dx = -40; dx <= 40; dx++)
                {
                    float d = dx * dx + dz * dz;
                    if (d < bd && d <= 1600 && SoilAt(p0.x + dx, p0.y + dz) == AstroPoints[i].want) { bd = d; found = p0 + new Vector2(dx, dz); }
                }
                if (float.IsPositiveInfinity(bd)) Debug.LogWarning($"[UrcSite] astrobiology point '{AstroPoints[i].name}': no {AstroPoints[i].want} within 40 m");
                AstroPoints[i].p = found;
            }
            keepClear.Add(new Vector3(AstroC2.x, AstroC2.y, 9f));
            keepClear.Add(new Vector3(AstroStart.x, AstroStart.y, 4f));
            report.AppendLine(string.Format(CultureInfo.InvariantCulture,
                "astrobiology C2 ({0:F0}, {1:F0}): steepest within 6 m {2:F1} deg, nearest shrub {3:F1} m, boulder {4:F1} m, soil {5}",
                AstroC2.x, AstroC2.y, MaxSlope(AstroC2, 6), Gap(AstroC2, shrubs), Gap(AstroC2, boulders), SoilAt(AstroC2.x, AstroC2.y)));
        }

        /// <summary>The task markers, the astrobiology site and the TaskSite that picks between them (site coordinates; after BuildSite
        /// and BuildTargets, whose autonomy-only objects it collects by name).</summary>
        static void BuildTasks()
        {
            // AUTONOMY: the scene as saved (no shift); its rover start is where EnsureRovers puts the rovers
            var autoMarkers = new GameObject(AutonomyMarkersName).transform;
            autoMarkers.SetParent(root, false);
            Vector2 gdir = (MissionStart - Gate).normalized;
            LatLon(RoverStart.x, RoverStart.y, out double alat, out double alon);
            var autonomy = new TaskSite.Task
            {
                id = "autonomy",
                roverStart = TaskMarker(autoMarkers, "rover start", OnGround(RoverStart), Mathf.Atan2(gdir.x, gdir.y) * Mathf.Rad2Deg),
                latitude = alat, longitude = alon, altitude = Ground(RoverStart) + Y0,
            };
            string[] autoOnly = { "Targets (AR posts)", "Start gate", "Drone landing pad", "Mission start (route finding, GNSS given)",
                                  "Astronaut 'follow me' destination", HammerName, ServicingName };
            var all = root.GetComponentsInChildren<Transform>(true);
            autonomy.only = autoOnly.Select(n => all.FirstOrDefault(t => t.name == n)).Where(t => t != null).Select(t => t.gameObject).ToArray();
            if (autonomy.only.Length != autoOnly.Length)
                Debug.LogWarning("[UrcSite] autonomy-only objects not found: " + string.Join(", ", autoOnly.Where(n => all.All(t => t.name != n))));

            // ASTROBIOLOGY: its own C2 on the plain, the 0.5 km boundary staked out, nothing else (the sites are the ground itself)
            var astro = new GameObject(AstroName).transform;
            astro.SetParent(root, false);
            var c2 = BuildC2Station(astro, "C2 station (astrobiology)", AstroC2, AstroYaw);
            Label(c2, "ASTROBIOLOGY", new Vector3(0, 2.5f, 1.66f), 0.025f, Color.white);
            c2.Find("Label: ASTROBIOLOGY").localRotation = C2LabelRotation;
            BuildAstroBoundary(astro);
            LatLon(AstroStart.x, AstroStart.y, out double blat, out double blon);
            var markers = new GameObject("Task markers").transform;
            markers.SetParent(astro, false);
            var cam = TaskMarker(markers, "camera", OnGround(AstroCamera, 3.2f), 0);
            cam.LookAt(OnGround((AstroC2 + AstroStart) / 2, 0.8f));
            var astrobiology = new TaskSite.Task
            {
                id = "astrobiology",
                origin = TaskMarker(markers, "origin (the C2: Unity 0, 0, 0 in this task)", new Vector3(AstroC2.x, 0, AstroC2.y), 0),
                roverStart = TaskMarker(markers, "rover start", OnGround(AstroStart), AstroYaw),
                latitude = blat, longitude = blon, altitude = Ground(AstroStart) + Y0,
                astronaut = TaskMarker(markers, "astronaut", OnGround(AstroAstronaut, 0.05f), AstroYaw),
                viewCamera = cam,
                only = new[] { astro.gameObject },
            };

            // EQUIPMENT SERVICING: the autonomy C2, the lander ~90 m south on an adjacent course (UrcSiteBuilderServicing.cs)
            var servicing = BuildServicingTask();

            var go = new GameObject(TasksName);
            go.transform.SetParent(root, false);
            go.AddComponent<TaskSite>().tasks = new[] { autonomy, astrobiology, servicing };
            astro.gameObject.SetActive(false);      // the saved scene shows the default task; TaskSite switches at load
            foreach (var o in servicing.only) o.SetActive(false);
        }

        /// <summary>The overall site, marked (Q&A Astro Q5): wooden survey lath with orange flagging every 25 m round the 0.5 km
        /// circle (1.b.ii). How URC marks it isn't published; this is the common way to stake out a boundary.</summary>
        static void BuildAstroBoundary(Transform parent)
        {
            var g = new GameObject($"Site boundary: 0.5 km from the C2 (lath every {AstroStakeSpacing:F0} m)").transform;
            g.SetParent(parent, false);
            var wood = M("SurveyLath", new Color(0.78f, 0.66f, 0.48f));
            var flagging = M("FlaggingTape", new Color(1f, 0.35f, 0.05f), 0.3f);
            int n = Mathf.RoundToInt(2 * Mathf.PI * AstroRadius / AstroStakeSpacing), placed = 0;
            for (int i = 0; i < n; i++)
            {
                float a = i * 2 * Mathf.PI / n;
                var p = AstroC2 + new Vector2(Mathf.Sin(a), Mathf.Cos(a)) * AstroRadius;
                if (Mathf.Abs(p.x) > Core / 2 - 2 || Mathf.Abs(p.y) > Core / 2 - 2) continue;
                var s = Group(g, $"lath {i * 360f / n:F0} deg", OnGround(p, -0.15f), Random.Range(0f, 360f));
                // 1.2 m lath (38 x 10 mm), 15 cm in the ground, a 30 cm tail of flagging tied at the top
                Prim(PrimitiveType.Cube, s, "lath", new Vector3(0, 0.6f, 0), new Vector3(0.038f, 1.2f, 0.01f), wood);
                Prim(PrimitiveType.Cube, s, "flagging", new Vector3(0.02f, 1.05f, 0), new Vector3(0.004f, 0.3f, 0.025f), flagging, new Vector3(0, 0, 8), false);
                placed++;
            }
            report.AppendLine($"astrobiology boundary: {placed} lath on the 0.5 km circle");
        }

        // ------------------------------------------------------------------ in place

        [MenuItem("SimFlake/World Generation/Update URC Site Tasks (in place)", priority = 105)]
        public static void UpdateTasksMenu()
        {
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
            UpdateTasks();
        }

        /// <summary>Headless: -executeMethod SimFlake.EditorTools.UrcSiteBuilder.UpdateTasksFromCommandLine [-screenshots dir]</summary>
        public static void UpdateTasksFromCommandLine()
        {
            try
            {
                UpdateTasks();
                string shots = Arg("-screenshots");
                if (!string.IsNullOrEmpty(shots)) { AstroShots(shots); ServicingTaskShots(shots); }
                EditorApplication.Exit(0);
            }
            catch (System.Exception e) { Debug.LogException(e); EditorApplication.Exit(1); }
        }

        /// <summary>(Re)builds the tasks (TaskSite, the astrobiology site, the servicing course) in the saved scene without rebuilding the world, and adds the
        /// astrobiology clear zones to the StoneField. Shrubs aren't touched: the C2 is snapped to a spot without any.</summary>
        static void UpdateTasks()
        {
            var scene = EditorSceneManager.OpenScene(ScenePath);
            var rootGo = scene.GetRootGameObjects().FirstOrDefault(g => g.name == RootName);
            if (rootGo == null) throw new System.Exception($"{ScenePath} has no '{RootName}': build the site first");
            var shift = CurrentShift(scene);
            ToSiteFrame(scene);
            root = rootGo.transform;
            mats.Clear(); report.Clear(); keepClear.Clear();
            Random.InitState(2028);
            LoadData();
            SnapLayout();
            foreach (var n in new[] { TasksName, AstroName, AutonomyMarkersName, ServicingCourseName }.Concat(OldTasksNames))
                foreach (var t in root.GetComponentsInChildren<Transform>(true).Where(t => t.name == n).ToArray())
                    if (t != null) Object.DestroyImmediate(t.gameObject);
            // the objects BuildTasks switches per task must be on to be found (and on is how the saved scene shows the default task)
            BuildTasks();

            // stone-free zones round the astrobiology C2 and start, in the saved scene's coordinates (the StoneField isn't moved by the shift)
            var sf = root.GetComponentInChildren<StoneField>(true);
            if (sf != null)
            {
                // (earlier runs' zones out first: those round the astrobiology C2, the servicing lander, and at the servicing start / station)
                var svcSmall = new[] { (SvcStart, 4f), (SvcStation, 2.5f) };
                var zones = (sf.clearZones ?? new Vector3[0]).Where(z =>
                {
                    var s = new Vector2(z.x + shift.x, z.y + shift.z);
                    return (s - AstroC2).magnitude > 40f && (s - SvcLander).magnitude > 20f && !svcSmall.Any(q => (s - q.Item1).magnitude < 0.5f && Mathf.Abs(z.z - q.Item2) < 0.01f);
                }).ToList();
                foreach (var p in new[] { (AstroC2, 9f), (AstroStart, 4f), (SvcLander, 6f) }.Concat(svcSmall)) zones.Add(new Vector3(p.Item1.x - shift.x, p.Item1.y - shift.z, p.Item2));
                sf.clearZones = zones.ToArray();
                EditorUtility.SetDirty(sf);
            }
            foreach (var g in scene.GetRootGameObjects()) g.transform.position -= shift;     // back to the saved frame (zones are already in it)
            WriteAstroFile();
            VerifyAstro();
            WriteServicingFile();
            VerifyServicing();
            AssetDatabase.SaveAssets();
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
            Debug.Log($"[UrcSite] tasks updated in place\n{report}");
        }

        // ------------------------------------------------------------------ points file, checks

        /// <summary>Worlds/UrcSite/astrobiology.csv: the C2, the rover start and the (unmarked) places worth a look, in the task's own frame.</summary>
        static void WriteAstroFile()
        {
            const double R = 6378137.0;
            LatLon(AstroStart.x, AstroStart.y, out double lat0, out double lon0);
            Vector3 mast = OnGround(AstroC2, MastHeight);
            var sb = new StringBuilder();
            sb.AppendLine("# URC astrobiology task (rules 1.b) on the URC site (generated by UrcSiteBuilder, don't edit). x = east, z = north.");
            sb.AppendLine("# unity_x / unity_z = the scene's coordinates with --task astrobiology (the world is re-centred on this C2: unity = site - C2);");
            sb.AppendLine("# site_x / site_z = metres from the centre of the URC 2027 square mile (38.418, -110.777). sim_lat/sim_lon = what /gps/fix");
            sb.AppendLine("# reports there (flat earth from the rover start); true_lat/true_lon = the real place. radio_view = the C2 mast (3 m) sees 1 m");
            sb.AppendLine("# above the ground there (rule 3.d.ii wants line of sight). The places are NOT marked in the world (URC doesn't mark sites,");
            sb.AppendLine("# Q&A Astro Q5): what the aerial photo and the lidar suggest, for practice. Our choice of C2: URC hasn't published the course.");
            sb.AppendLine("name, unity_x, unity_z, sim_lat, sim_lon, true_lat, true_lon, elevation_m, soil, max_slope_within_2m_deg, from_c2_m, bearing_deg, radio_view, site_x, site_z, note");
            void Row(string name, Vector2 p, string note)
            {
                double e = p.x - AstroStart.x, n = p.y - AstroStart.y;
                double slat = lat0 + n / R * 180 / System.Math.PI, slon = lon0 + e / (R * System.Math.Cos(lat0 * System.Math.PI / 180)) * 180 / System.Math.PI;
                LatLon(p.x, p.y, out double tlat, out double tlon);
                Vector2 d = p - AstroC2;
                float bearing = (Mathf.Atan2(d.x, d.y) * Mathf.Rad2Deg + 360) % 360;
                bool view = d.magnitude < 1 || Blocking(mast, OnGround(p, 1f)) <= 0;
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "{0}, {1:F1}, {2:F1}, {3:F7}, {4:F7}, {5:F7}, {6:F7}, {7:F1}, {8}, {9:F0}, {10:F0}, {11:F0}, {12}, {13:F1}, {14:F1}, {15}",
                    name, d.x, d.y, slat, slon, tlat, tlon, Ground(p) + Y0, SoilAt(p.x, p.y), MaxSlope(p, 2), d.magnitude, bearing, view ? "yes" : "no", p.x, p.y, note));
            }
            Row("C2", AstroC2, $"Command and control station, antenna mast {MastHeight:F0} m. The site is everything within 500 m (staked every {AstroStakeSpacing:F0} m).");
            Row("ROVER START", AstroStart, "In front of the C2, facing the badlands. GNSS origin of the rovers in this task.");
            foreach (var pt in AstroPoints) Row(pt.name, pt.p, pt.note);
            File.WriteAllText(Dir + "/astrobiology.csv", sb.ToString());
            AssetDatabase.ImportAsset(Dir + "/astrobiology.csv");
            report.Append(sb);
        }

        /// <summary>Logs how much of the 0.5 km site the C2 sees (radio, 3.d.ii), the soils in it, and warns about points outside it.</summary>
        static void VerifyAstro()
        {
            Vector3 mast = OnGround(AstroC2, MastHeight);
            int n = 0, seen = 0; var soils = new int[System.Enum.GetValues(typeof(Soil)).Length];
            for (float z = -AstroRadius; z <= AstroRadius; z += 10)
            for (float x = -AstroRadius; x <= AstroRadius; x += 10)
            {
                if (x * x + z * z > AstroRadius * AstroRadius) continue;
                var p = AstroC2 + new Vector2(x, z);
                n++; soils[(int)SoilAt(p.x, p.y)]++;
                if (Blocking(mast, OnGround(p, 1f)) <= 0) seen++;
            }
            report.AppendLine(string.Format(CultureInfo.InvariantCulture, "astrobiology site: {0:P0} of the 0.5 km in radio view of the 3 m mast (1 m above the ground); soils {1}",
                (float)seen / n, string.Join(", ", System.Enum.GetNames(typeof(Soil)).Select((s, i) => $"{s} {(float)soils[i] / n:P0}"))));
            foreach (var pt in AstroPoints)
                if ((pt.p - AstroC2).magnitude > AstroRadius) Debug.LogWarning($"[UrcSite] astrobiology point '{pt.name}' is {(pt.p - AstroC2).magnitude:F0} m from the C2 (> 500 m)");
        }

        /// <summary>Pictures of the astrobiology site (scene in site coordinates for the views; it is restored after).</summary>
        static void AstroShots(string dir)
        {
            Directory.CreateDirectory(dir);
            var scene = UnityEngine.SceneManagement.SceneManager.GetActiveScene();
            var shift = CurrentShift(scene);
            var astro = Object.FindObjectsOfType<Transform>(true).First(t => t.name == AstroName).gameObject;
            astro.SetActive(true);
            var cam = new GameObject("shotcam").AddComponent<Camera>();
            cam.nearClipPlane = 0.3f; cam.farClipPlane = 14000;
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
            Vector3 W(Vector3 sitePos) => sitePos - shift;
            cam.orthographic = true; cam.aspect = 1; cam.transform.rotation = Quaternion.Euler(90, 0, 0);
            QualitySettings.shadowDistance = 3000;
            cam.orthographicSize = AstroRadius + 40; cam.transform.position = W(new Vector3(AstroC2.x, 600, AstroC2.y)); Shot("astro_map", 1400, 1400);
            QualitySettings.shadowDistance = 250;
            cam.orthographic = false; cam.fieldOfView = 55; cam.ResetAspect();
            Vector2 face = (AstroFacing - AstroC2).normalized;
            var views = new List<(string, Vector3, Vector3)>
            {
                ("astro_c2", OnGround(AstroCamera, 3.2f), OnGround((AstroC2 + AstroStart) / 2, 0.8f)),
                ("astro_c2_front", OnGround(AstroStart + face * 6f, 1.7f), OnGround(AstroC2, 1.4f)),
                ("astro_from_c2", OnGround(AstroC2 + face * 3f, 2.2f), OnGround(AstroFacing, 5f)),
                ("astro_boundary_lath", OnGround(AstroC2 + new Vector2(0, -AstroRadius + 3), 1.0f), OnGround(AstroC2 + new Vector2(2, -AstroRadius), 0.8f)),
            };
            foreach (var pt in AstroPoints)
            {
                Vector2 away = (pt.p - AstroC2).normalized;
                views.Add(("astro_poi_" + pt.name.ToLowerInvariant().Replace(' ', '_').Replace("-", ""), OnGround(pt.p - away * 25f, 3f), OnGround(pt.p, 0.5f)));
            }
            foreach (var (name, from, to) in views)
            {
                cam.transform.position = W(from); cam.transform.LookAt(W(to));
                Shot(name, 1600, 900);
            }
            QualitySettings.shadowDistance = shadow;
            Object.DestroyImmediate(cam.gameObject);
            astro.SetActive(false);
            Debug.Log($"[UrcSite] astrobiology pictures in {dir}");
        }
    }
}
