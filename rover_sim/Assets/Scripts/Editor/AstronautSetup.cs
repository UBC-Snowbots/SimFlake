using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// Builds the playable astronaut (Resources/Actors/Astronaut.prefab) from Quaternius' Ultimate Modular Men pack
    /// (ThirdParty/Quaternius/UltimateModularMen, CC0, 11 outfits on one skeleton) and Ultimate Modular Women pack
    /// (ThirdParty/Quaternius/UltimateModularWomen, CC0, 10 outfits on another skeleton: same bone names, other rest pose):
    ///   - import settings: generic rig; clips (looping) only from one FBX per pack (Spacesuit.fbx, Casual.fbx: the
    ///     body type's skeleton, CharacterParts.Rig), the others give meshes;
    ///   - materials: the pack's colours are linear values, so they are converted to sRGB (the pale, washed-out look of
    ///     the pack's previews) and made matte: Actors/Characters/Materials (men), .../Materials/Women, one per source
    ///     material name, shared within a pack;
    ///   - the part library Resources/Actors/CharacterParts.asset (head / body / legs / feet / extra per outfit, with the
    ///     forearm and hand material of each body for the first-person hands);
    ///   - accessory materials (glass, cardboard, duct tape, gadget plastic);
    ///   - the prefab: skeleton + Animator from Spacesuit.fbx, CharacterLook (default: generic guy, fishbowl helmet,
    ///     cardboard box backpack, taped camera), controller, hotbar items, footprints, suit camera;
    ///   - then puts it in UrcAutonomySite at the rules' astronaut point.
    ///   Menu: SimFlake > Actors > Set Up Astronaut
    ///   Headless: -executeMethod SimFlake.EditorTools.AstronautSetup.SetUpFromCommandLine
    /// Re-running rebuilds all of it (edit this file, not the prefab) and moves nothing else in the scene.
    /// </summary>
    public static class AstronautSetup
    {
        public const string PackDir = "Assets/ThirdParty/Quaternius/UltimateModularMen";
        public const string ModelPath = PackDir + "/Spacesuit.fbx";
        const string Dir = "Assets/Actors/Characters";
        const string MatDir = Dir + "/Materials";
        const string PrefabPath = "Assets/Resources/Actors/Astronaut.prefab";
        const string LibraryPath = "Assets/Resources/Actors/CharacterParts.asset";
        const string UrcScene = "Assets/Scenes/TaskWorlds/UrcAutonomySite.unity";
        const string Waypoints = "Assets/Worlds/UrcSite/waypoints.csv";
        static readonly string[] Looping = { "Idle", "Idle_Neutral", "Walk", "Run", "Run_Back", "Run_Left", "Run_Right", "Wave" };

        /// <summary>One Quaternius pack = one body type: its folder, the FBX whose skeleton and clips the type uses, and
        /// FBX file -> outfit name used in CharacterLook.</summary>
        class Pack
        {
            public string bodyType, dir, rigFile, matDir;
            public Dictionary<string, string> outfits;
            public string RigPath => $"{dir}/{rigFile}.fbx";
        }
        static readonly Pack[] Packs =
        {
            new Pack
            {
                bodyType = "Masculine", dir = PackDir, rigFile = "Spacesuit", matDir = MatDir,
                outfits = new Dictionary<string, string>
                {
                    { "Casual_2", "Casual" }, { "Casual_Hoodie", "Hoodie" }, { "Worker", "Worker" }, { "Farmer", "Farmer" }, { "Beach", "Beach" },
                    { "Punk", "Punk" }, { "Adventurer", "Adventurer" }, { "Suit", "Business" }, { "Swat", "Swat" }, { "King", "King" }, { "Spacesuit", "SpaceSuit" },
                },
            },
            new Pack
            {
                bodyType = "Feminine", dir = "Assets/ThirdParty/Quaternius/UltimateModularWomen", rigFile = "Casual", matDir = MatDir + "/Women",
                outfits = new Dictionary<string, string>
                {
                    { "Casual", "Casual" }, { "Worker", "Worker" }, { "Adventurer", "Adventurer" }, { "Punk", "Punk" }, { "Suit", "Business" },
                    { "Formal", "Formal" }, { "Soldier", "Soldier" }, { "Medieval", "Medieval" }, { "Witch", "Witch" }, { "SciFi", "SciFi" },
                },
            },
        };

        [MenuItem("SimFlake/Actors/Set Up Astronaut (pack import, parts, prefab, URC site)", priority = 270)]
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
            foreach (var pk in Packs) Directory.CreateDirectory(pk.matDir);
            Directory.CreateDirectory(Path.GetDirectoryName(PrefabPath));
            if (AssetDatabase.IsValidFolder("Assets/Actors/Astronaut")) AssetDatabase.DeleteAsset("Assets/Actors/Astronaut");   // the first version's suit materials
            AssetDatabase.Refresh();

            foreach (var pk in Packs)
                foreach (var file in pk.outfits.Keys) ImportModel($"{pk.dir}/{file}.fbx", file == pk.rigFile, pk.matDir);
            var lib = BuildLibrary();
            var acc = AccessoryMaterials();
            var man = lib.GetRig("Masculine");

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

                // suit camera (rule 1.e.iv): its own topic, 640x480 at 15 Hz (two raw 30 Hz streams are near rosbridge's limit)
                var camGo = new GameObject("Suit Camera");
                camGo.transform.SetParent(root.transform, false);
                camGo.transform.localPosition = new Vector3(0, 1.84f, 0.3f);
                var cam = camGo.AddComponent<Camera>();
                cam.fieldOfView = 70; cam.nearClipPlane = 0.02f; cam.farClipPlane = 1500f; cam.enabled = false;
                var cap = camGo.AddComponent<RGBCameraCapture>();
                cap.rgbCamera = cam; cap.width = 640; cap.height = 480; cap.fps = 15;
                cap.imageTopic = "/astronaut/camera/image_raw"; cap.cameraInfoTopic = "/astronaut/camera/camera_info"; cap.frameid = "astronaut_camera_link";

                var ctl = root.AddComponent<AstronautController>();
                ctl.displayName = "Astronaut";
                ctl.animator = anim;
                // the masculine rig (default look); a feminine look swaps in its own rig (CharacterLook, AstronautController.FindRig)
                ctl.idle = man.idle; ctl.walk = man.walk; ctl.run = man.run; ctl.runBack = man.runBack; ctl.runLeft = man.runLeft; ctl.runRight = man.runRight;
                ctl.walkClipSpeed = man.walkClipSpeed; ctl.runClipSpeed = man.runClipSpeed; ctl.backClipSpeed = man.backClipSpeed; ctl.sideClipSpeed = man.sideClipSpeed;
                // templates for items and the hands' fallback colours
                ctl.suitLight = Mat("White"); ctl.suitMain = Mat("Skin"); ctl.suitDark = acc["Gadget"]; ctl.suitAccent = acc["Tape"];
                ctl.suitCamera = cam;

                var look = root.AddComponent<CharacterLook>();
                look.library = lib; look.skeleton = model.transform;
                look.bodyType = "Masculine"; look.head = "Casual"; look.body = "Worker"; look.legs = "Casual"; look.feet = "Worker";
                look.glass = acc["Glass"]; look.cardboard = acc["Cardboard"]; look.tape = acc["Tape"]; look.gadget = acc["Gadget"];
                look.Apply();   // baked into the prefab for the editor; rebuilt at runtime

                root.AddComponent<ActorHotbar>();
                root.AddComponent<Footprints>();
                var items = new GameObject("Items").transform; items.SetParent(root.transform, false);
                var dev = new GameObject("Command Device").AddComponent<CommandDeviceItem>(); dev.transform.SetParent(items, false); dev.itemName = "COMMAND DEVICE";
                var sign = new GameObject("Sign").AddComponent<SignItem>(); sign.transform.SetParent(items, false); sign.itemName = "SIGN"; sign.tagId = 0;
                // no shotgun: it is dropped at runtime (ShotgunItem.DropFor); model + materials: ShotgunSetup

                PrefabUtility.SaveAsPrefabAsset(root, PrefabPath);
            }
            finally { UnityEngine.Object.DestroyImmediate(root); }
            Debug.Log($"[AstronautSetup] prefab {PrefabPath}; clip speeds (m/s): " + string.Join("; ", lib.rigs.Select(r =>
                $"{r.bodyType} walk {r.walkClipSpeed:0.00}, run {r.runClipSpeed:0.00}, back {r.backClipSpeed:0.00}, side {r.sideClipSpeed:0.00}")));
            return PlaceInUrcSite();
        }

        // ------------------------------------------------------------------ import + materials

        static Material Mat(string sourceName) => AssetDatabase.LoadAssetAtPath<Material>($"{MatDir}/{sourceName}.mat");

        static void ImportModel(string path, bool clips, string matDir)
        {
            var imp = (ModelImporter)AssetImporter.GetAtPath(path);
            if (imp == null) throw new Exception("missing " + path);
            imp.animationType = ModelImporterAnimationType.Generic;
            imp.avatarSetup = ModelImporterAvatarSetup.CreateFromThisModel;
            imp.importCameras = false; imp.importLights = false;
            imp.importAnimation = clips;
            imp.materialImportMode = ModelImporterMaterialImportMode.ImportViaMaterialDescription;
            foreach (var kv in imp.GetExternalObjectMap()) imp.RemoveRemap(kv.Key);
            if (clips)
            {
                var cl = imp.defaultClipAnimations;
                foreach (var c in cl)
                {
                    string shortName = c.name.Contains("|") ? c.name.Substring(c.name.IndexOf('|') + 1) : c.name;
                    c.name = shortName;
                    c.loopTime = Looping.Contains(shortName);
                    c.lockRootRotation = c.lockRootHeightY = c.lockRootPositionXZ = false;
                }
                imp.clipAnimations = cl;
            }
            imp.SaveAndReimport();

            // washed-out matte copies of the embedded materials, shared by name across the pack
            foreach (var src in AssetDatabase.LoadAllAssetsAtPath(path).OfType<Material>())
            {
                string p = $"{matDir}/{src.name}.mat";
                var m = AssetDatabase.LoadAssetAtPath<Material>(p);
                if (m == null) { m = new Material(Shader.Find("Standard")); AssetDatabase.CreateAsset(m, p); }
                Color c = src.color.gamma; c.a = 1;
                m.color = c;
                string n = src.name.ToLowerInvariant();
                bool metal = n.Contains("metal") || n == "gold";
                bool shiny = n.Contains("visor") || n.StartsWith("eye") || n == "grey" && path.EndsWith(PackDir + "/Spacesuit.fbx");
                m.SetFloat("_Glossiness", shiny ? 0.8f : metal ? 0.45f : 0.12f);
                m.SetFloat("_Metallic", metal ? 0.5f : 0f);
                EditorUtility.SetDirty(m);
                imp.AddRemap(new AssetImporter.SourceAssetIdentifier(typeof(Material), src.name), m);
            }
            AssetDatabase.SaveAssets();
            imp.SaveAndReimport();
        }

        static Dictionary<string, Material> AccessoryMaterials()
        {
            var r = new Dictionary<string, Material>();
            Material Make(string name, Color c, float smooth, bool transparent = false)
            {
                string p = $"{MatDir}/Accessory_{name}.mat";
                var m = AssetDatabase.LoadAssetAtPath<Material>(p);
                if (m == null) { m = new Material(Shader.Find("Standard")); AssetDatabase.CreateAsset(m, p); }
                m.color = c; m.SetFloat("_Glossiness", smooth); m.SetFloat("_Metallic", 0);
                if (transparent)
                {
                    m.SetFloat("_Mode", 3);
                    m.SetInt("_SrcBlend", (int)BlendMode.One); m.SetInt("_DstBlend", (int)BlendMode.OneMinusSrcAlpha); m.SetInt("_ZWrite", 0);
                    m.DisableKeyword("_ALPHATEST_ON"); m.DisableKeyword("_ALPHABLEND_ON"); m.EnableKeyword("_ALPHAPREMULTIPLY_ON");
                    m.renderQueue = (int)RenderQueue.Transparent;
                }
                EditorUtility.SetDirty(m);
                return r[name] = m;
            }
            Make("Glass", new Color(0.85f, 0.93f, 1f, 0.16f), 0.96f, true);
            Make("Cardboard", new Color(0.72f, 0.56f, 0.38f), 0.05f);
            Make("Tape", new Color(0.66f, 0.67f, 0.68f), 0.45f);
            Make("Gadget", new Color(0.16f, 0.17f, 0.18f), 0.4f);
            AssetDatabase.SaveAssets();
            return r;
        }

        // ------------------------------------------------------------------ part library

        static CharacterParts BuildLibrary()
        {
            var lib = AssetDatabase.LoadAssetAtPath<CharacterParts>(LibraryPath);
            if (lib == null) { lib = ScriptableObject.CreateInstance<CharacterParts>(); AssetDatabase.CreateAsset(lib, LibraryPath); }
            lib.parts.Clear();
            lib.rigs.Clear();
            foreach (var pk in Packs)
            foreach (var kv in pk.outfits)
            {
                var go = AssetDatabase.LoadAssetAtPath<GameObject>($"{pk.dir}/{kv.Key}.fbx");
                foreach (var smr in go.GetComponentsInChildren<SkinnedMeshRenderer>(true))
                {
                    string n = smr.name;
                    var slot = n.EndsWith("_Head") ? CharacterParts.Slot.Head : n.EndsWith("_Body") ? CharacterParts.Slot.Body
                             : n.EndsWith("_Legs") || n.EndsWith("_Pants") ? CharacterParts.Slot.Legs : n.EndsWith("_Feet") ? CharacterParts.Slot.Feet
                             : CharacterParts.Slot.Extra;
                    var part = new CharacterParts.Part
                    {
                        bodyType = pk.bodyType, outfit = kv.Value, slot = slot, mesh = smr.sharedMesh, materials = smr.sharedMaterials,
                        bones = smr.bones.Select(b => b.name).ToArray(), rootBone = smr.rootBone != null ? smr.rootBone.name : "Root",
                    };
                    if (slot == CharacterParts.Slot.Body) ArmMaterials(part);
                    if (pk.bodyType == "Masculine" && kv.Key == "Spacesuit" && slot == CharacterParts.Slot.Head) SplitHelmet(part, smr.transform);
                    lib.parts.Add(part);
                }
            }
            foreach (var pk in Packs) lib.rigs.Add(MakeRig(pk));
            EditorUtility.SetDirty(lib);
            AssetDatabase.SaveAssets();
            Debug.Log($"[AstronautSetup] {lib.parts.Count} parts: " + string.Join(", ", lib.parts.Select(p => $"{p.bodyType}/{p.outfit}/{p.slot}")));
            return lib;
        }

        static CharacterParts.Rig MakeRig(Pack pk)
        {
            string path = pk.RigPath;
            var clips = AssetDatabase.LoadAllAssetsAtPath(path).OfType<AnimationClip>().Where(c => !c.name.StartsWith("__preview__")).ToDictionary(c => c.name);
            AnimationClip C(string n) { if (!clips.TryGetValue(n, out var c)) throw new Exception($"clip {n} missing in {path}"); return c; }
            var model = AssetDatabase.LoadAssetAtPath<GameObject>(path);
            float S(string n) => ClipSpeed(model, C(n), n);
            return new CharacterParts.Rig
            {
                bodyType = pk.bodyType, model = model,
                idle = C("Idle"), walk = C("Walk"), run = C("Run"), runBack = C("Run_Back"), runLeft = C("Run_Left"), runRight = C("Run_Right"),
                walkClipSpeed = S("Walk"), runClipSpeed = S("Run"), backClipSpeed = S("Run_Back"), sideClipSpeed = (S("Run_Left") + S("Run_Right")) / 2,
            };
        }

        /// <summary>Which of a body's materials covers the forearm (sleeve) and which the hand: by the bones the
        /// triangles' vertices mostly follow.</summary>
        static void ArmMaterials(CharacterParts.Part part)
        {
            var mesh = part.mesh;
            BoneWeight[] w;
            try { w = mesh.boneWeights; } catch { return; }
            if (w == null || w.Length == 0) return;
            int Bone(int v) => w[v].boneIndex0;
            var forearm = new HashSet<int>(); var hand = new HashSet<int>();
            for (int i = 0; i < part.bones.Length; i++)
            {
                string b = part.bones[i];
                if (b.StartsWith("LowerArm")) forearm.Add(i);
                else if (b.StartsWith("Wrist") || b.StartsWith("Index") || b.StartsWith("Middle") || b.StartsWith("Ring") || b.StartsWith("Pinky") || b.StartsWith("Thumb")) hand.Add(i);
            }
            int bestS = -1, bestH = -1, nS = 0, nH = 0;
            for (int s = 0; s < mesh.subMeshCount && s < part.materials.Length; s++)
            {
                var tris = mesh.GetTriangles(s);
                int cs = 0, ch = 0;
                for (int t = 0; t < tris.Length; t += 3)
                {
                    int b = Bone(tris[t]);
                    if (forearm.Contains(b)) cs++; else if (hand.Contains(b)) ch++;
                }
                if (cs > nS) { nS = cs; bestS = s; }
                if (ch > nH) { nH = ch; bestH = s; }
            }
            part.sleeveMaterial = bestS; part.handMaterial = bestH;
        }

        /// <summary>The space suit helmet uses one dark material for the visor and for the hoses over the top and back,
        /// which then read as black hair: copy the mesh with the hose triangles in their own submesh (suit grey).
        /// Visor = dark triangles at the front (z > 2 cm in the bind pose) below the helmet's crown.</summary>
        static void SplitHelmet(CharacterParts.Part part, Transform node)
        {
            int dark = Array.FindIndex(part.materials, m => m != null && m.name == "Grey");
            if (dark < 0) { Debug.LogWarning("[AstronautSetup] space suit helmet: no 'Grey' material"); return; }
            var src = part.mesh;
            var mesh = UnityEngine.Object.Instantiate(src);
            mesh.name = src.name + "_split";
            var v = mesh.vertices;
            var tris = mesh.GetTriangles(dark);
            var visor = new List<int>(); var hoses = new List<int>();
            for (int i = 0; i < tris.Length; i += 3)
            {
                Vector3 c = (node.TransformPoint(v[tris[i]]) + node.TransformPoint(v[tris[i + 1]]) + node.TransformPoint(v[tris[i + 2]])) / 3;
                var list = c.z > 0.02f && c.y < 1.8f ? visor : hoses;
                list.Add(tris[i]); list.Add(tris[i + 1]); list.Add(tris[i + 2]);
            }
            mesh.subMeshCount = part.materials.Length + 1;
            mesh.SetTriangles(visor, dark);
            mesh.SetTriangles(hoses, part.materials.Length);
            string path = Dir + "/SpaceSuit_Head_split.asset";
            var old = AssetDatabase.LoadAssetAtPath<Mesh>(path);
            if (old != null) { EditorUtility.CopySerialized(mesh, old); mesh = old; } else AssetDatabase.CreateAsset(mesh, path);
            part.mesh = mesh;
            part.materials = part.materials.Concat(new[] { Mat("SciFi_Main") }).ToArray();
        }

        // ------------------------------------------------------------------ clips

        /// <summary>Ground speed a locomotion clip was animated for: how fast the planted foot slides backwards under the
        /// body (the clips are in place). Stance = the frames where that foot is within 2 cm of its lowest point.</summary>
        static float ClipSpeed(GameObject model, AnimationClip clip, string name)
        {
            var go = (GameObject)UnityEngine.Object.Instantiate(model);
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
