using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using SimFlake.Ros;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// Editor helpers. Also usable headless, e.g.
    ///   Unity -batchmode -quit -projectPath rover_sim -executeMethod SimFlake.EditorTools.SimFlakeTools.BuildLinux \
    ///         -scenes Assets/Scenes/ChassisPlayground.unity -out Builds/sim/rover_sim.x86_64
    /// BuildWindows / BuildMac take the same arguments (they need the editor's Windows / Mac Build Support (Mono) modules);
    /// BuildAll [-out-dir Builds/SimFlake] builds all three into Linux/, Windows/, macOS/.
    /// </summary>
    public static class SimFlakeTools
    {
        /// <summary>Default file name and folder per platform (under Builds/SimFlake). Linux last, so BuildAll ends on it.</summary>
        static readonly (BuildTarget target, string dir, string file)[] Platforms =
        {
            (BuildTarget.StandaloneWindows64, "Windows", "SimFlake.exe"),
            (BuildTarget.StandaloneOSX, "macOS", "SimFlake.app"),
            (BuildTarget.StandaloneLinux64, "Linux", "rover_sim.x86_64"),
        };

        static string[] BuildSettingsScenes()
        {
            var scenes = EditorBuildSettings.scenes.Where(s => s.enabled).Select(s => s.path).ToArray();
            return scenes.Length > 0 ? scenes : new[] { UnityEngine.SceneManagement.SceneManager.GetActiveScene().path };
        }

        static string DefaultOut(BuildTarget t)
        {
            var p = Platforms.First(x => x.target == t);
            return p.target == BuildTarget.StandaloneLinux64 ? "Builds/SimFlake/" + p.file : $"Builds/SimFlake/{p.dir}/{p.file}";
        }

        [MenuItem("SimFlake/Build Linux Player (scenes in Build Settings)", priority = 300)]
        public static void BuildLinuxMenu() => Build(BuildSettingsScenes(), DefaultOut(BuildTarget.StandaloneLinux64), false);

        [MenuItem("SimFlake/Build Windows Player (scenes in Build Settings)", priority = 301)]
        public static void BuildWindowsMenu() => Build(BuildSettingsScenes(), DefaultOut(BuildTarget.StandaloneWindows64), false, BuildTarget.StandaloneWindows64);

        [MenuItem("SimFlake/Build macOS Player (scenes in Build Settings)", priority = 302)]
        public static void BuildMacMenu() => Build(BuildSettingsScenes(), DefaultOut(BuildTarget.StandaloneOSX), false, BuildTarget.StandaloneOSX);

        [MenuItem("SimFlake/Build All Players (Linux, Windows, macOS)", priority = 303)]
        public static void BuildAllMenu() => BuildAllTo("Builds/SimFlake");

        public static void BuildLinux() => BuildFromCommandLine(BuildTarget.StandaloneLinux64);
        public static void BuildWindows() => BuildFromCommandLine(BuildTarget.StandaloneWindows64);
        public static void BuildMac() => BuildFromCommandLine(BuildTarget.StandaloneOSX);

        public static void BuildAll()
        {
            bool ok = BuildAllTo(Arg("-out-dir") ?? "Builds/SimFlake");
            if (Application.isBatchMode) EditorApplication.Exit(ok ? 0 : 1);
        }

        static bool BuildAllTo(string outDir)
        {
            bool dev = Environment.GetCommandLineArgs().Contains("-development");
            var scenes = ScenesArg();
            var before = EditorUserBuildSettings.activeBuildTarget;
            bool all = true;
            foreach (var p in Platforms)
                all &= Build(scenes, Path.Combine(outDir, p.dir, p.file), dev, p.target, restoreTarget: false);
            RestoreTarget(before);
            return all;
        }

        static string[] ScenesArg()
        {
            string scenesArg = Arg("-scenes");
            return string.IsNullOrEmpty(scenesArg) ? BuildSettingsScenes() : scenesArg.Split(',');
        }

        static void BuildFromCommandLine(BuildTarget target)
        {
            bool ok = Build(ScenesArg(), Arg("-out") ?? DefaultOut(target), Environment.GetCommandLineArgs().Contains("-development"), target);
            if (Application.isBatchMode) EditorApplication.Exit(ok ? 0 : 1);
        }

        static bool Build(string[] scenes, string outPath, bool development, BuildTarget target = BuildTarget.StandaloneLinux64,
                          bool restoreTarget = true)
        {
            if (!BuildPipeline.IsBuildTargetSupported(BuildTargetGroup.Standalone, target))
            {
                Debug.LogError($"[SimFlake] {target} needs the editor's build support module: Unity Hub > Installs > " +
                               $"{Application.unityVersion} > Add modules > {(target == BuildTarget.StandaloneOSX ? "Mac" : target == BuildTarget.StandaloneWindows64 ? "Windows" : "Linux")} Build Support (Mono)");
                return false;
            }
            if (target == BuildTarget.StandaloneOSX) SetMacUniversal();
            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(outPath)));
            var opts = new BuildPlayerOptions
            {
                scenes = scenes,
                locationPathName = outPath,
                target = target,
                targetGroup = BuildTargetGroup.Standalone,
                options = development ? BuildOptions.Development : BuildOptions.None,
            };
            var before = EditorUserBuildSettings.activeBuildTarget;
            // -simflake-version vX.Y.Z (not -version: the editor's own flag prints its version and quits): a release build. The
            // version goes into the player as StreamingAssets/simflake-version.txt (Updater.Current; the in-game updater compares
            // it with GitHub's latest release), written after the build: nothing in the project changes.
            string version = Arg("-simflake-version");
            Debug.Log($"[SimFlake] Building {target}{(string.IsNullOrEmpty(version) ? "" : " " + version)}: " + string.Join(", ", scenes) + " -> " + outPath);
            BuildReport report = BuildPipeline.BuildPlayer(opts);
            if (report.summary.result == BuildResult.Succeeded && !string.IsNullOrEmpty(version)) WriteVersion(outPath, target, version);
            Debug.Log($"[SimFlake] Build {target} {report.summary.result}: {report.summary.totalSize / 1e6:F0} MB, {report.summary.totalErrors} errors");
            if (restoreTarget) RestoreTarget(before);
            return report.summary.result == BuildResult.Succeeded;
        }

        /// <summary>The release version into a built player: &lt;name&gt;_Data/StreamingAssets (Linux, Windows) or
        /// &lt;name&gt;.app/Contents/Resources/Data/StreamingAssets (macOS), where Application.streamingAssetsPath points.</summary>
        static void WriteVersion(string outPath, BuildTarget target, string version)
        {
            string full = Path.GetFullPath(outPath);
            string dir = target == BuildTarget.StandaloneOSX
                ? Path.Combine(full, "Contents", "Resources", "Data", "StreamingAssets")
                : Path.Combine(Path.GetDirectoryName(full), Path.GetFileNameWithoutExtension(full) + "_Data", "StreamingAssets");
            Directory.CreateDirectory(dir);
            File.WriteAllText(Path.Combine(dir, "simflake-version.txt"), version + "\n");
            Debug.Log($"[SimFlake] version {version} -> {dir}");
        }

        /// <summary>
        /// BuildPlayer leaves the project's active build target on the platform it built (saved in Library/), so the next
        /// editor start would open on Windows / macOS: switch back to the one before.
        /// </summary>
        static void RestoreTarget(BuildTarget before)
        {
            if (EditorUserBuildSettings.activeBuildTarget == before) return;
            Debug.Log($"[SimFlake] switching the active build target back to {before}");
            EditorUserBuildSettings.SwitchActiveBuildTarget(BuildPipeline.GetBuildTargetGroup(before), before);
        }

        /// <summary>
        /// macOS player as a Universal binary (Intel + Apple Silicon). The setting lives in the Mac module's editor assembly
        /// (UnityEditor.OSXStandalone.UserBuildSettings), which only exists when the module is installed: set by reflection
        /// so this file compiles without it.
        /// </summary>
        static void SetMacUniversal()
        {
            var t = AppDomain.CurrentDomain.GetAssemblies()
                .Select(a => a.GetType("UnityEditor.OSXStandalone.UserBuildSettings", false)).FirstOrDefault(x => x != null);
            var prop = t?.GetProperty("architecture", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Static);
            if (prop == null) { Debug.LogWarning("[SimFlake] can't set the macOS architecture (no OSXStandalone.UserBuildSettings): Unity's default is used"); return; }
            try
            {
                prop.SetValue(null, Enum.Parse(prop.PropertyType, "x64ARM64"));
                Debug.Log("[SimFlake] macOS architecture: " + prop.GetValue(null));
            }
            catch (Exception e) { Debug.LogWarning("[SimFlake] can't set the macOS architecture: " + e.Message); }
        }

        static string Arg(string name)
        {
            var a = Environment.GetCommandLineArgs();
            for (int i = 0; i < a.Length - 1; i++) if (a[i] == name) return a[i + 1];
            return null;
        }

        static double TurnSlip => double.TryParse(Arg("-turnslip"), out var v) ? v : 2.3;

        static readonly string[] RoverScenes = {
            "Assets/Scenes/ChassisPlayground.unity",
            "Assets/Scenes/TaskWorlds/WaypointTask.unity",
            "Assets/Scenes/SampleScene.unity",
        };

        /// <summary>
        /// One-off migration of the rover scenes to the Jazzy sensor set. Pass -dryrun to only print.
        /// Adds an IMU to base_link, sets sane camera/lidar rates. Safe to run twice.
        /// </summary>
        public static void UpgradeScenes()
        {
            bool dry = Environment.GetCommandLineArgs().Contains("-dryrun");
            foreach (var path in RoverScenes)
            {
                var scene = UnityEditor.SceneManagement.EditorSceneManager.OpenScene(path);
                Debug.Log($"[Upgrade] === {path}");
                var all = Resources.FindObjectsOfTypeAll<Transform>().Where(t => t.gameObject.scene == scene).ToArray();
                var bases = all.Where(t => t.name == "base_link").ToArray();
                foreach (var b in bases)
                    Debug.Log($"[Upgrade] base_link at {GetPath(b)} articulation={b.GetComponent<ArticulationBody>() != null} imu={b.GetComponent<ImuSensor>() != null}");
                foreach (var mc in all.Select(t => t.GetComponent<MotorController>()).Where(c => c != null))
                {
                    Debug.Log($"[Upgrade] MotorController on {GetPath(mc.transform)}");
                    if (!dry)
                    {
                        var so = new SerializedObject(mc);
                        so.FindProperty("odomRateHz").floatValue = 50f;
                        so.FindProperty("turnSlipFactor").doubleValue = TurnSlip;
                        so.ApplyModifiedPropertiesWithoutUndo();
                    }
                }
                foreach (var g in all.Select(t => t.GetComponent<LocationStuff>()).Where(c => c != null))
                    Debug.Log($"[Upgrade] GPS on {GetPath(g.transform)} tracking {(g.object_to_track ? GetPath(g.object_to_track) : "self")}");
                foreach (var l in all.Select(t => t.GetComponent<HorizontalLidarScanner>()).Where(c => c != null))
                {
                    Debug.Log($"[Upgrade] Lidar on {GetPath(l.transform)} interval {l.scanInterval}s rays {l.numberOfRays}");
                    if (!dry) { l.scanInterval = 0.1f; EditorUtility.SetDirty(l); }
                }
                foreach (var c in all.Select(t => t.GetComponent<RGBCameraCapture>()).Where(c => c != null))
                {
                    Debug.Log($"[Upgrade] Raw cam on {GetPath(c.transform)} {c.width}x{c.height}@{c.fps} camera={(c.rgbCamera ? GetPath(c.rgbCamera.transform) : "none")}");
                    if (!dry) { c.width = 640; c.height = 480; c.fps = 30; if (c.frameid == "cam_unused") c.frameid = "camera_link"; EditorUtility.SetDirty(c); }
                }
                foreach (var c in all.Select(t => t.GetComponent<CompressedCameraCapture>()).Where(c => c != null))
                {
                    Debug.Log($"[Upgrade] JPEG cam on {GetPath(c.transform)} {c.width}x{c.height}@{c.fps}");
                    if (!dry) { c.width = 1280; c.height = 720; c.fps = 30; EditorUtility.SetDirty(c); }
                }
                // The moving rover body is the root ArticulationBody (chassis_link); base_link is a static parent.
                var root = all.Select(t => t.GetComponent<ArticulationBody>())
                              .FirstOrDefault(a => a != null && (a.transform.parent == null || a.transform.parent.GetComponentInParent<ArticulationBody>() == null));
                if (root != null)
                {
                    Debug.Log($"[Upgrade] rover body = {GetPath(root.transform)}");
                    if (root.GetComponent<ImuSensor>() == null)
                    {
                        Debug.Log($"[Upgrade] adding ImuSensor to {GetPath(root.transform)}");
                        if (!dry) root.gameObject.AddComponent<ImuSensor>();
                    }
                    var gps = all.Select(t => t.GetComponent<LocationStuff>()).FirstOrDefault(c => c != null);
                    if (gps != null && gps.object_to_track == null)
                    {
                        Debug.Log($"[Upgrade] GPS now tracks {GetPath(root.transform)}");
                        if (!dry) { gps.object_to_track = root.transform; EditorUtility.SetDirty(gps); }
                    }
                }
                if (!dry) UnityEditor.SceneManagement.EditorSceneManager.SaveScene(scene);
            }
            if (Application.isBatchMode) EditorApplication.Exit(0);
        }

        /// <summary>Creates Assets/Resources/ArucoUnlit.mat (unlit texture material used by the ArUco scripts).</summary>
        public static void EnsureArucoMaterial()
        {
            const string path = "Assets/Resources/ArucoUnlit.mat";
            if (AssetDatabase.LoadAssetAtPath<Material>(path) == null)
            {
                AssetDatabase.CreateAsset(new Material(Shader.Find("Unlit/Texture")), path);
                AssetDatabase.SaveAssets();
                Debug.Log("[SimFlake] created " + path);
            }
            if (Application.isBatchMode) EditorApplication.Exit(0);
        }

        /// <summary>
        /// Smoke test for the URDF -> prefab workflow. Imports -urdf (a .urdf under Assets) with VHACD colliders
        /// and saves it as -prefab. Run it on a scratch copy of a description package (it writes mesh assets).
        /// </summary>
        public static void TestUrdfImport()
        {
            string urdf = Arg("-urdf"), prefab = Arg("-prefab");
            var settings = new Unity.Robotics.UrdfImporter.ImportSettings
            {
                chosenAxis = Unity.Robotics.UrdfImporter.ImportSettings.axisType.yAxis,
                convexMethod = Unity.Robotics.UrdfImporter.ImportSettings.convexDecomposer.vHACD,
            };
            GameObject robot = null;
            var it = Unity.Robotics.UrdfImporter.UrdfRobotExtensions.Create(urdf, settings);
            while (it.MoveNext()) robot = it.Current ?? robot;
            bool ok = robot != null;
            if (ok)
            {
                int bodies = robot.GetComponentsInChildren<ArticulationBody>().Length;
                int cols = robot.GetComponentsInChildren<Collider>().Length;
                int meshes = robot.GetComponentsInChildren<MeshFilter>().Length;
                Debug.Log($"[UrdfTest] imported '{robot.name}': {bodies} articulation bodies, {meshes} meshes, {cols} colliders");
                PrefabUtility.SaveAsPrefabAsset(robot, prefab, out ok);
                Debug.Log($"[UrdfTest] prefab saved: {ok} -> {prefab}");
                ok &= bodies > 1 && meshes > 0 && cols > 0;
            }
            Debug.Log(ok ? "[UrdfTest] PASSED" : "[UrdfTest] FAILED");
            if (Application.isBatchMode) EditorApplication.Exit(ok ? 0 : 1);
        }

        static string GetPath(Transform t) => t.parent == null ? t.name : GetPath(t.parent) + "/" + t.name;

        // Everything SimFlake itself uses. Their dependencies (followed through prefabs, materials, terrain layers...) are "used".
        static readonly string[] OwnFolders = {
            "Assets/Scenes", "Assets/Robots", "Assets/Worlds", "Assets/Resources", "Assets/Scripts", "Assets/Shaders", "Assets/Materials",
        };

        // Assets that code loads by path rather than by reference: the world builders (Editor/*Builder.cs) and
        // tools/make_badlands_textures.py (reads the *_BaseColor.tif sources). Keep this list in sync with them.
        static IEnumerable<string> PathLoadedAssets()
        {
            const string tsa = "Assets/ThirdParty/TerrainSampleAssets";
            foreach (var t in new[] { "Pebbles_A", "Pebbles_B", "Pebbles_C", "Rock", "Sand", "Grass_Dry", "Soil_Rocks" })
            {
                yield return $"{tsa}/Textures/Terrain/{t}_Normal.tif";
                yield return $"{tsa}/Textures/Terrain/{t}_BaseColor.tif";
            }
            yield return $"{tsa}/TerrainLayers/Sand_TerrainLayer.terrainlayer";
            foreach (var p in new[] { "Bush_A", "Bush_B", "BushDry_A", "BushDry_B", "Heather_A", "GrassDry_A", "GrassDry_B", "GrassDry_C" })
                yield return $"{tsa}/Prefabs/{p}.prefab";
            foreach (var g in AssetDatabase.FindAssets("t:Prefab", new[] { "Assets/ThirdParty/HQ Rocks/Prefabs" })) yield return AssetDatabase.GUIDToAssetPath(g);
            yield return "Assets/ThirdParty/HQ Rocks/Materials/Rock_3_v2.mat";
        }

        /// <summary>
        /// Lists files under -check (comma-separated folders/files) that nothing SimFlake uses depends on, and writes
        /// them to -out (one path per line). Used before deleting third-party or leftover assets.
        /// </summary>
        public static void ReportUnusedAssets()
        {
            var roots = AssetDatabase.FindAssets("", OwnFolders).Select(AssetDatabase.GUIDToAssetPath)
                                     .Where(p => !AssetDatabase.IsValidFolder(p)).Concat(PathLoadedAssets()).Distinct().ToArray();
            var missing = PathLoadedAssets().Where(p => AssetDatabase.LoadMainAssetAtPath(p) == null).ToArray();
            foreach (var m in missing) Debug.LogError("[Unused] path-loaded asset not found: " + m);
            var used = new HashSet<string>(AssetDatabase.GetDependencies(roots, true));
            Debug.Log($"[Unused] {roots.Length} roots, {used.Count} used assets");

            var unused = new List<string>();
            foreach (var target in (Arg("-check") ?? "").Split(',').Where(s => s.Length > 0))
            {
                var files = AssetDatabase.IsValidFolder(target)
                    ? AssetDatabase.FindAssets("", new[] { target }).Select(AssetDatabase.GUIDToAssetPath).Where(p => !AssetDatabase.IsValidFolder(p)).Distinct().ToArray()
                    : new[] { target };
                var u = files.Where(f => !used.Contains(f)).ToArray();
                long bytes = u.Sum(f => File.Exists(f) ? new FileInfo(f).Length : 0);
                Debug.Log($"[Unused] {target}: {files.Length - u.Length} used, {u.Length} unused ({bytes / 1e6:F0} MB)");
                foreach (var f in files.Where(used.Contains)) Debug.Log("[Unused]   keep " + f);
                unused.AddRange(u);
            }
            string outPath = Arg("-out");
            if (outPath != null) File.WriteAllLines(outPath, unused);
            if (Application.isBatchMode) EditorApplication.Exit(missing.Length == 0 ? 0 : 1);
        }

        /// <summary>
        /// Opens every scene under Assets/Scenes and logs missing scripts, missing prefabs and broken references
        /// (a reference that was set but whose target no longer exists). Exit code 1 if anything is missing.
        /// </summary>
        public static void CheckMissingRefs()
        {
            int total = 0;
            foreach (var guid in AssetDatabase.FindAssets("t:Scene", new[] { "Assets/Scenes" }))
            {
                string path = AssetDatabase.GUIDToAssetPath(guid);
                var scene = UnityEditor.SceneManagement.EditorSceneManager.OpenScene(path);
                int n = 0;
                foreach (var t in scene.GetRootGameObjects().SelectMany(g => g.GetComponentsInChildren<Transform>(true)))
                {
                    if (PrefabUtility.IsPrefabAssetMissing(t.gameObject)) { n++; Debug.LogWarning($"[Refs] {path}: missing prefab {GetPath(t)}"); }
                    foreach (var c in t.GetComponents<Component>())
                    {
                        if (c == null) { n++; Debug.LogWarning($"[Refs] {path}: missing script on {GetPath(t)}"); continue; }
                        var it = new SerializedObject(c).GetIterator();
                        while (it.Next(true))
                            if (it.propertyType == SerializedPropertyType.ObjectReference && it.objectReferenceValue == null
                                && it.objectReferenceInstanceIDValue != 0)
                            { n++; Debug.LogWarning($"[Refs] {path}: broken {c.GetType().Name}.{it.propertyPath} on {GetPath(t)}"); }
                    }
                }
                Debug.Log($"[Refs] {path}: {n} problems");
                total += n;
            }
            Debug.Log($"[Refs] TOTAL {total}");
            if (Application.isBatchMode) EditorApplication.Exit(total == 0 ? 0 : 1);
        }

        /// <summary>Checks the JSON layer used to talk to rosbridge. Run from the menu or with -executeMethod.</summary>
        [MenuItem("SimFlake/Run ROS Message Self-Test", priority = 301)]
        public static void SelfTest()
        {
            int fails = 0;
            void Check(bool cond, string what) { if (!cond) { fails++; Debug.LogError("[SelfTest] FAIL " + what); } else Debug.Log("[SelfTest] ok   " + what); }

            var scan = new sensor_msgs.msg.LaserScan { ranges = new[] { 1.5f, float.PositiveInfinity } };
            string s = JsonUtility.ToJson(scan);
            Debug.Log("[SelfTest] LaserScan json: " + s);
            Check(s.Contains("Infinity"), "float +inf serializes as Infinity (ujson accepts it)");

            var fix = new sensor_msgs.msg.NavSatFix { latitude = 49.123456789012345, longitude = -123.98765432109876 };
            string f = JsonUtility.ToJson(fix);
            var back = JsonUtility.FromJson<sensor_msgs.msg.NavSatFix>(f);
            Check(Math.Abs(back.latitude - fix.latitude) < 1e-12, "double precision kept: " + f.Substring(f.IndexOf("\"latitude\""), 40));
            Check(f.Contains("\"position_covariance\":[0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0]") || f.Contains("\"position_covariance\":[0,0,0,0,0,0,0,0,0]"), "fixed-size array has 9 entries");
            Check(f.Contains("\"status\":{\"status\":0"), "sbyte field serializes as number");

            string incoming = "{\"op\": \"publish\", \"topic\": \"/cmd_vel\", \"msg\": {\"linear\": {\"x\": 1.5, \"y\": 0.0, \"z\": 0.0}, \"angular\": {\"x\": 0.0, \"y\": 0.0, \"z\": -0.25}}}";
            string body = RosJson.ExtractField(incoming, "msg");
            var tw = JsonUtility.FromJson<geometry_msgs.msg.Twist>(body);
            Check(tw.linear.x == 1.5 && tw.angular.z == -0.25, "incoming Twist parsed");
            Check(RosJson.ExtractField("{\"msg\": \"a}\\\"b\", \"op\": \"x\"}", "op") == "\"x\"", "string-aware field scan");

            Check(RosJson.Unquote(RosJson.ExtractField("{\"op\":\"publish\",\"topic\":\"\\/cmd_vel\"}", "topic")) == "/cmd_vel", "ujson-escaped topic \\/cmd_vel decoded");
            Check(RosJson.Unquote("\"a\\u0041\\n\\\"b\"") == "aA\n\"b", "unicode / quote escapes decoded");

            Check(JsonUtility.FromJson<std_msgs.msg.String>("{\"data\":\"a\\/b\"}").data == "a/b", "JsonUtility decodes \\/ inside message bodies");

            var arr = JsonUtility.FromJson<std_msgs.msg.Float64MultiArray>("{\"layout\": {\"dim\": [], \"data_offset\": 0}, \"data\": [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]}");
            Check(arr.data.Length == 7 && arr.data[6] == 7.0, "Float64MultiArray parsed");

            // What rosbridge (ujson) sends for the HMI's jog / position commands: char as a number, bare NaN.
            string armJson = RosJson.ExtractField("{\"op\": \"publish\", \"topic\": \"\\/arm\\/command\", \"msg\": {\"cmd_type\": 80, \"positions\": [NaN, 0.25, NaN, NaN, NaN, NaN, NaN], \"velocities\": [NaN, -5.0, NaN, NaN, NaN, NaN, NaN], \"end_effector\": 0.0, \"cmd_value\": 0}}", "msg");
            var arm = JsonUtility.FromJson<rover_msgs.msg.ArmCommand>(armJson);
            Check(arm.cmd_type == (byte)'P' && arm.positions.Length == 7 && arm.positions[1] == 0.25 && arm.velocities[1] == -5.0,
                  "ArmCommand parsed (char cmd_type, arrays)");
            Check(double.IsNaN(arm.positions[0]) && double.IsNaN(arm.velocities[6]), "bare NaN in incoming JSON parsed as NaN");
            var inf = JsonUtility.FromJson<sensor_msgs.msg.LaserScan>("{\"ranges\": [Infinity, -Infinity, 1.0], \"header\": {\"frame_id\": \"NaN Infinity\"}}");
            Check(float.IsPositiveInfinity(inf.ranges[0]) && float.IsNegativeInfinity(inf.ranges[1]) && inf.ranges[2] == 1f && inf.header.frame_id == "NaN Infinity",
                  "Infinity parsed, strings untouched");

            var q = RosFrames.UnityRotationToEnu(Quaternion.identity); // facing Unity +z = north
            Check(Math.Abs(q.z - Math.Sin(Math.PI / 4)) < 1e-6 && Math.Abs(q.w - Math.Cos(Math.PI / 4)) < 1e-6, $"facing north -> yaw +90deg in ENU ({q.x:F3},{q.y:F3},{q.z:F3},{q.w:F3})");
            var q2 = RosFrames.UnityRotationToEnu(Quaternion.Euler(0, 90, 0)); // facing Unity +x = east
            Check(Math.Abs(q2.w) > 0.9999, $"facing east -> yaw 0 ({q2.x:F3},{q2.y:F3},{q2.z:F3},{q2.w:F3})");

            Debug.Log(fails == 0 ? "[SelfTest] ALL PASSED" : $"[SelfTest] {fails} FAILED");
            if (Application.isBatchMode) EditorApplication.Exit(fails == 0 ? 0 : 1);
        }
    }
}
