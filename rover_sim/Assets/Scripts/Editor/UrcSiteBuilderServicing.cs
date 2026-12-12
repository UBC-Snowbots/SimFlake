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
    ///   - the mock lander (LanderBuilder: the real one's shape, with the keyboard panel, the locks and key, the valve, buttons, switches,
    ///     knobs; /sim/keyboard/*, /sim/lander/*), its front toward the rover start;
    ///     also the drawer, the latched hinged panel and the 1.5" cam-lock fuel inlet;
    ///   - ServicingBuilder: the fuel tank with its hose lying on the ground, and the sample tube (in a rack) and the open cache
    ///     container by the rover start (the rover cases the sample and carries the cache to the lander).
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
        const float SvcTankAway = 2.6f;
        static float SvcYaw;        // heading from the start to the lander

        public const string ServicingCourseName = "Equipment servicing course (rules 1.d)";

        /// <summary>The lander's snap, the start, the sample station, astronaut and camera spots. Adds their clear zones.</summary>
        static void SnapServicing()
        {
            var shrubs = Csv(Src + "/shrubs.csv").Select(s => new Vector3(s[0], s[1], s[2])).ToArray();
            var boulders = Csv(Src + "/boulders.csv").Select(s => new Vector3(s[0], s[1], s[2])).ToArray();
            float Gap(Vector2 q, Vector3[] items) => items.Length == 0 ? 1e9f : items.Min(k => new Vector2(k.x - q.x, k.y - q.y).magnitude - k.z);
            // flattest 4 m round the lander (its feet, 1.5 m apart, the tank and the rover beside it), no shrub within 5 m or boulder within 8 m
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
            var lander = LanderOnLegs(lg, OnGround(SvcLander), yaw);
            Material Mt(string n, Color c, float metallic, float smooth) => M(n, c, smooth, metallic);
            var tank = ServicingBuilder.TankAndHose(g, lander, SvcTankAway, Ground, Mt);
            // the cache's lock (-z) toward the rover start
            var station = ServicingBuilder.SampleStation(g, OnGround(SvcStation), Quaternion.Euler(0, Mathf.Atan2(d.x, d.y) * Mathf.Rad2Deg, 0), Ground, Mt);
            ServicingBuilder.Report(lander, station, tank);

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

        /// <summary>The mock lander (LanderBuilder) standing on its three legs, its front face's middle over <paramref name="at3"/>, facing -z
        /// of <paramref name="g"/> (whose rotation is <paramref name="yaw"/>). Level: as high as the highest of its pads needs, the other
        /// two feet let down to the ground.</summary>
        static Transform LanderOnLegs(Transform g, Vector3 at3, float yaw)
        {
            var rot = Quaternion.Euler(0, yaw, 0);
            var pads = Enumerable.Range(0, 3).Select(k => { var w = at3 + rot * LanderBuilder.Pad(k); return Ground(new Vector2(w.x, w.z)); }).ToArray();
            float top = pads.Max();
            report.AppendLine(string.Format(CultureInfo.InvariantCulture, "lander at ({0:F1}, {1:F1}): feet let down by {2} mm", at3.x, at3.z, string.Join(", ", pads.Select(p => ((top - p) * 1000).ToString("F0", CultureInfo.InvariantCulture)))));
            return LanderBuilder.Build(g, g, g.InverseTransformPoint(new Vector3(at3.x, top, at3.z)), 0,
                (n, c, metallic, smooth) => M(n, c, smooth, metallic), Ground);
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
            Row("SAMPLE STATION", SvcStation, "Sample tube in a rack and the open cache container on the ground (E2 / E3).");
            Row("MOCK LANDER", SvcLander, "Middle of the lander's front face: keyboard + display, locks + key, valve, fuel inlet. Left round it: buttons, switches, latched panel; right round it: drawer, handle, selector.");
            var lander = Quaternion.Euler(0, Mathf.Atan2(-(SvcStart - SvcLander).normalized.x, -(SvcStart - SvcLander).normalized.y) * Mathf.Rad2Deg, 0);
            Vector3 tank = new Vector3(SvcLander.x, 0, SvcLander.y) + lander * new Vector3(LanderBuilder.Inlet.x - SvcTankAway, 0, LanderBuilder.Inlet.z);
            Row("FUEL TANK", new Vector2(tank.x, tank.z), "55 gal drum with the hose to connect to the lander's fuel inlet, low on its front (1.5 in cam lock, E9).");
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
                ("svc_lander_photo2025", LP(2.6f, 1.15f, -3.4f), LP(0.2f, 0.85f, 0.44f)),
                ("svc_lander_controls", LP(-2.3f, 1.1f, 1.2f), LP(-0.38f, 0.85f, 0.66f)),
                ("svc_lander_drawer", LP(2.3f, 1.2f, 1.2f), LP(0.38f, 0.85f, 0.66f)),
                ("svc_lander_feet", LP(1.2f, 0.45f, -1.6f), LP(0.1f, 0.15f, 0.2f)),
                ("svc_inlet_tank", LP(-1.5f, 1.4f, -2.6f), LP(-1.6f, 0.3f, 0.3f)),
                ("svc_inlet_close", LP(-0.5f, 0.85f, -0.8f), LP(0.05f, 0.55f, -0.05f)),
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
