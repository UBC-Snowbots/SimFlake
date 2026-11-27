using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// Builds the playable astronaut (Resources/Actors/Astronaut.prefab) from the Quaternius "Astronaut" model
    /// (ThirdParty/Quaternius/Astronaut/Spacesuit.fbx, CC0): import settings (generic rig, looping clips, our suit
    /// materials), the walking speed each clip was animated for (measured from its feet), controller, hotbar items,
    /// footprints, suit camera; then puts it in UrcAutonomySite at the rules' astronaut point (replacing the old figure).
    ///   Menu: SimFlake > Actors > Set Up Astronaut
    ///   Headless: -executeMethod SimFlake.EditorTools.AstronautSetup.SetUpFromCommandLine
    /// Re-running rebuilds the prefab (edit this file, not the prefab) and moves nothing else in the scene.
    /// </summary>
    public static class AstronautSetup
    {
        public const string ModelPath = "Assets/ThirdParty/Quaternius/Astronaut/Spacesuit.fbx";
        const string Dir = "Assets/Actors/Astronaut";
        const string PrefabPath = "Assets/Resources/Actors/Astronaut.prefab";
        const string UrcScene = "Assets/Scenes/TaskWorlds/UrcAutonomySite.unity";
        const string Waypoints = "Assets/Worlds/UrcSite/waypoints.csv";
        static readonly string[] Looping = { "Idle", "Idle_Neutral", "Walk", "Run", "Run_Back", "Run_Left", "Run_Right", "Wave" };

        [MenuItem("SimFlake/Actors/Set Up Astronaut (prefab + URC site)", priority = 270)]
        static void Menu() { SetUp(); }

        public static void SetUpFromCommandLine()
        {
            bool ok = false;
            try { ok = SetUp(); }
            catch (Exception e) { Debug.LogException(e); }
            EditorApplication.Exit(ok ? 0 : 1);
        }

        public static bool SetUp()
        {
            Directory.CreateDirectory(Dir + "/Materials");
            Directory.CreateDirectory(Path.GetDirectoryName(PrefabPath));
            AssetDatabase.Refresh();
            var mats = Materials();
            ConfigureImport(mats);
            var clips = AssetDatabase.LoadAllAssetsAtPath(ModelPath).OfType<AnimationClip>().Where(c => !c.name.StartsWith("__preview__")).ToDictionary(c => c.name);
            AnimationClip C(string n) { if (!clips.TryGetValue(n, out var c)) throw new Exception($"clip {n} missing in {ModelPath}"); return c; }
            var speeds = new Dictionary<string, float>();
            foreach (var n in new[] { "Walk", "Run", "Run_Back", "Run_Left", "Run_Right" }) speeds[n] = ClipSpeed(C(n), n);

            var root = new GameObject("Astronaut");
            try
            {
                var cc = root.AddComponent<CharacterController>();
                cc.height = 1.8f; cc.radius = 0.28f; cc.center = new Vector3(0, 0.93f, 0); cc.stepOffset = 0.35f; cc.slopeLimit = 50f; cc.skinWidth = 0.03f;
                var model = (GameObject)PrefabUtility.InstantiatePrefab(AssetDatabase.LoadAssetAtPath<GameObject>(ModelPath), root.transform);
                model.name = "Model";
                var anim = model.GetComponent<Animator>() ?? model.AddComponent<Animator>();
                anim.cullingMode = AnimatorCullingMode.AlwaysAnimate;
                anim.applyRootMotion = false;
                foreach (var smr in model.GetComponentsInChildren<SkinnedMeshRenderer>()) smr.updateWhenOffscreen = true;
                SplitHelmet(model, mats["SciFi_Main"]);

                // suit camera (rule 1.e.iv): its own topic, 640x480 at 15 Hz (two raw 30 Hz streams are near rosbridge's limit)
                var camGo = new GameObject("Suit Camera");
                camGo.transform.SetParent(root.transform, false);
                var cam = camGo.AddComponent<Camera>();
                cam.fieldOfView = 70; cam.nearClipPlane = 0.02f; cam.farClipPlane = 1500f; cam.enabled = false;
                var cap = camGo.AddComponent<RGBCameraCapture>();
                cap.rgbCamera = cam; cap.width = 640; cap.height = 480; cap.fps = 15;
                cap.imageTopic = "/astronaut/camera/image_raw"; cap.cameraInfoTopic = "/astronaut/camera/camera_info"; cap.frameid = "astronaut_camera_link";

                var ctl = root.AddComponent<AstronautController>();
                ctl.displayName = "Astronaut";
                ctl.animator = anim;
                ctl.idle = C("Idle"); ctl.walk = C("Walk"); ctl.run = C("Run"); ctl.runBack = C("Run_Back"); ctl.runLeft = C("Run_Left"); ctl.runRight = C("Run_Right");
                ctl.walkClipSpeed = speeds["Walk"]; ctl.runClipSpeed = speeds["Run"]; ctl.backClipSpeed = speeds["Run_Back"];
                ctl.sideClipSpeed = (speeds["Run_Left"] + speeds["Run_Right"]) / 2;
                ctl.suitLight = mats["SciFi_Light"]; ctl.suitMain = mats["SciFi_Main"]; ctl.suitDark = mats["SciFi_MainDark"]; ctl.suitAccent = mats["SciFi_Light_Accent"];
                ctl.suitCamera = cam;
                root.AddComponent<ActorHotbar>();
                root.AddComponent<Footprints>();

                // hotbar: one child per item, in slot order
                var items = new GameObject("Items").transform; items.SetParent(root.transform, false);
                var dev = new GameObject("Command Device").AddComponent<CommandDeviceItem>(); dev.transform.SetParent(items, false); dev.itemName = "COMMAND DEVICE";
                var sign = new GameObject("Sign").AddComponent<SignItem>(); sign.transform.SetParent(items, false); sign.itemName = "SIGN"; sign.tagId = 0;

                PrefabUtility.SaveAsPrefabAsset(root, PrefabPath);
            }
            finally { UnityEngine.Object.DestroyImmediate(root); }
            Debug.Log($"[AstronautSetup] prefab {PrefabPath}; clip speeds (m/s): " + string.Join(", ", speeds.Select(kv => $"{kv.Key} {kv.Value:0.00}")));
            return PlaceInUrcSite();
        }

        // Our suit colours (the model's own colours are linear values that look muddy in this gamma-space project):
        // white suit, light grey joints, dark grey hardware, safety orange accents, dark visor.
        static Dictionary<string, Material> Materials()
        {
            var shader = Shader.Find("Standard");
            var def = new (string src, string file, Color c, float smooth, float metal)[]
            {
                ("SciFi_Light", "SuitWhite", new Color(0.92f, 0.92f, 0.9f), 0.35f, 0f),
                ("SciFi_Main", "SuitGrey", new Color(0.62f, 0.64f, 0.66f), 0.4f, 0.1f),
                ("SciFi_MainDark", "SuitDark", new Color(0.2f, 0.22f, 0.24f), 0.5f, 0.3f),
                ("SciFi_Light_Accent", "SuitOrange", new Color(1f, 0.45f, 0.08f), 0.4f, 0f),
                ("Grey", "Visor", new Color(0.1f, 0.09f, 0.06f), 0.95f, 0.7f),
            };
            var result = new Dictionary<string, Material>();
            foreach (var d in def)
            {
                string path = $"{Dir}/Materials/{d.file}.mat";
                var m = AssetDatabase.LoadAssetAtPath<Material>(path);
                if (m == null) { m = new Material(shader); AssetDatabase.CreateAsset(m, path); }
                m.shader = shader; m.color = d.c; m.SetFloat("_Glossiness", d.smooth); m.SetFloat("_Metallic", d.metal);
                EditorUtility.SetDirty(m);
                result[d.src] = m;
            }
            AssetDatabase.SaveAssets();
            return result;
        }

        static void ConfigureImport(Dictionary<string, Material> mats)
        {
            var imp = (ModelImporter)AssetImporter.GetAtPath(ModelPath);
            imp.animationType = ModelImporterAnimationType.Generic;
            imp.avatarSetup = ModelImporterAvatarSetup.CreateFromThisModel;
            imp.importCameras = false; imp.importLights = false;
            imp.importAnimation = true;
            imp.materialImportMode = ModelImporterMaterialImportMode.ImportViaMaterialDescription;
            foreach (var kv in mats) imp.AddRemap(new AssetImporter.SourceAssetIdentifier(typeof(Material), kv.Key), kv.Value);
            var clips = imp.defaultClipAnimations;
            foreach (var c in clips)
            {
                string shortName = c.name.Contains("|") ? c.name.Substring(c.name.IndexOf('|') + 1) : c.name;
                c.name = shortName;
                c.loopTime = Looping.Contains(shortName);
                c.lockRootRotation = c.lockRootHeightY = c.lockRootPositionXZ = false;
            }
            imp.clipAnimations = clips;
            imp.SaveAndReimport();
        }

        /// <summary>The model uses one dark material for the visor and for the hoses over the top and back of the helmet,
        /// which then read as black hair. Copy the helmet mesh with those hose triangles moved to their own submesh
        /// (suit grey): visor = dark triangles at the front (z > 2 cm in the bind pose) below the helmet's crown.</summary>
        static void SplitHelmet(GameObject model, Material hoseMat)
        {
            var smr = model.GetComponentsInChildren<SkinnedMeshRenderer>().FirstOrDefault(r => r.name == "SpaceSuit_Head");
            if (smr == null) { Debug.LogWarning("[AstronautSetup] no SpaceSuit_Head"); return; }
            var mats = smr.sharedMaterials;
            int grey = Array.FindIndex(mats, m => m != null && m.name == "Visor");
            if (grey < 0) { Debug.LogWarning("[AstronautSetup] helmet has no visor material"); return; }
            string path = Dir + "/SpaceSuit_Head_split.asset";
            var src = smr.sharedMesh;
            if (src.name.EndsWith("_split")) return;
            var mesh = UnityEngine.Object.Instantiate(src);
            mesh.name = src.name + "_split";
            var v = mesh.vertices;
            var tris = mesh.GetTriangles(grey);
            var visor = new List<int>(); var hoses = new List<int>();
            for (int i = 0; i < tris.Length; i += 3)
            {
                Vector3 c = (smr.transform.TransformPoint(v[tris[i]]) + smr.transform.TransformPoint(v[tris[i + 1]]) + smr.transform.TransformPoint(v[tris[i + 2]])) / 3;
                var list = c.z > 0.02f && c.y < 1.8f ? visor : hoses;
                list.Add(tris[i]); list.Add(tris[i + 1]); list.Add(tris[i + 2]);
            }
            mesh.subMeshCount = mats.Length + 1;
            mesh.SetTriangles(visor, grey);
            mesh.SetTriangles(hoses, mats.Length);
            var old = AssetDatabase.LoadAssetAtPath<Mesh>(path);
            if (old != null) { EditorUtility.CopySerialized(mesh, old); mesh = old; }
            else AssetDatabase.CreateAsset(mesh, path);
            smr.sharedMesh = mesh;
            smr.sharedMaterials = mats.Concat(new[] { hoseMat }).ToArray();
            Debug.Log($"[AstronautSetup] helmet: {visor.Count / 3} visor triangles, {hoses.Count / 3} hose triangles");
        }

        /// <summary>Ground speed a locomotion clip was animated for: how fast the planted foot slides backwards under the
        /// body (the clips are in place). Stance = the frames where that foot is within 2 cm of its lowest point.</summary>
        static float ClipSpeed(AnimationClip clip, string name)
        {
            var go = (GameObject)UnityEngine.Object.Instantiate(AssetDatabase.LoadAssetAtPath<GameObject>(ModelPath));
            try
            {
                var feet = new[] { "Foot.L", "Foot.R" }.Select(n => go.GetComponentsInChildren<Transform>().First(t => t.name == n)).ToArray();
                Vector3 axis = name == "Run_Back" ? Vector3.back : name == "Run_Left" ? Vector3.left : name == "Run_Right" ? Vector3.right : Vector3.forward;
                const int N = 200;
                var speeds = new List<float>();
                foreach (var f in feet)
                {
                    var pos = new Vector3[N + 1];
                    for (int i = 0; i <= N; i++) { clip.SampleAnimation(go, clip.length * i / N); pos[i] = go.transform.InverseTransformPoint(f.position); }
                    float minY = pos.Min(p => p.y);
                    float dt = clip.length / N;
                    for (int i = 0; i < N; i++)
                        if (pos[i].y < minY + 0.02f && pos[i + 1].y < minY + 0.02f)
                            speeds.Add(-Vector3.Dot(pos[i + 1] - pos[i], axis) / dt);
                }
                if (speeds.Count == 0) return 1.5f;
                speeds.Sort();
                float med = speeds[speeds.Count / 2];
                return Mathf.Clamp(med, 0.3f, 8f);
            }
            finally { UnityEngine.Object.DestroyImmediate(go); }
        }

        /// <summary>UrcAutonomySite: the astronaut prefab where the rules' astronaut waits (waypoints.csv ASTRONAUT),
        /// facing the mission start, outside "Generated World" so a world rebuild keeps it. The old primitive figure is
        /// removed (UrcSiteBuilder no longer makes it).</summary>
        static bool PlaceInUrcSite()
        {
            if (!File.Exists(UrcScene)) { Debug.LogWarning("[AstronautSetup] no URC scene"); return true; }
            Vector2 at = Vector2.zero, look = Vector2.zero; bool found = false;
            foreach (var line in File.ReadAllLines(Waypoints))
            {
                var f = line.Split(',');
                if (f.Length < 3) continue;
                float X(int i) => float.Parse(f[i].Trim(), System.Globalization.CultureInfo.InvariantCulture);
                if (f[0].Trim() == "ASTRONAUT") { at = new Vector2(X(1), X(2)); found = true; }
                if (f[0].Trim() == "MISSION START") look = new Vector2(X(1), X(2));
            }
            if (!found) { Debug.LogError("[AstronautSetup] ASTRONAUT not in " + Waypoints); return false; }

            var scene = EditorSceneManager.OpenScene(UrcScene, OpenSceneMode.Single);
            foreach (var go in scene.GetRootGameObjects())
            {
                foreach (var t in go.GetComponentsInChildren<Transform>(true).Where(t => t.name.StartsWith("Astronaut (GNSS point")).ToArray())
                    UnityEngine.Object.DestroyImmediate(t.gameObject);
                if (go.GetComponent<AstronautController>() != null) UnityEngine.Object.DestroyImmediate(go);
            }
            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath);
            var inst = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
            Physics.SyncTransforms();
            Vector3 p = new Vector3(at.x, 2000f, at.y);
            if (Physics.Raycast(p, Vector3.down, out var hit, 5000f)) p.y = hit.point.y + 0.02f;
            else { var tr = Terrain.activeTerrains.FirstOrDefault(t => t.terrainData != null); p.y = tr != null ? tr.SampleHeight(p) + tr.transform.position.y + 0.02f : 0; }
            Vector2 d = look - at;
            inst.transform.SetPositionAndRotation(p, Quaternion.Euler(0, Mathf.Atan2(d.x, d.y) * Mathf.Rad2Deg, 0));
            inst.name = "Astronaut";
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
            Debug.Log($"[AstronautSetup] astronaut placed in {UrcScene} at {p:F2}");
            return true;
        }
    }
}
