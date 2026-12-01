using System.Collections.Generic;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// Warehouse (Assets/Scenes/Warehouse.unity): an indoor steel-frame warehouse (40 x 28 m, 9 m to the eaves) where the URC
    /// course objects being recreated (claude/urc-interactables.md) are kept, to walk around and look at them (Tab = astronaut,
    /// LMB presses keys) and to develop arm autonomy against them with the rover parked in front.
    /// Now: the Redragon K552 loose on a workbench, and the keyboard panel from the rules' figure (1.d.ii: keyboard mounted
    /// vertically, 2 cm ArUco 4x4_50 tags ids 1-4 at its corners, the Waveshare 4.2-inch e-paper launch-key display above it); the rock pick hammer (1.e.viii) on the floor of the rover test
    /// area (with /sim/hammer/*) and one on its rack bay; empty racks waiting for the next props.
    ///   menu SimFlake > World Generation > Build Warehouse, or
    ///   Unity -batchmode -projectPath rover_sim -executeMethod SimFlake.EditorTools.WarehouseBuilder.BuildFromCommandLine
    /// Rebuilding rewrites the scene and Assets/Worlds/Warehouse. Prop positions are the constants below.
    /// </summary>
    public static class WarehouseBuilder
    {
        public const string ScenePath = "Assets/Scenes/Warehouse.unity";
        const string Dir = "Assets/Worlds/Warehouse";
        const float HalfX = 20f, HalfZ = 14f, Eaves = 9f, Kerb = 1.2f;

        // props (x, z); the panel faces -z (south), toward the rover
        public static readonly Vector2 Bench = new Vector2(-2.2f, 6f), Panel = new Vector2(2.6f, 6f), RoverAt = new Vector2(2.6f, 2.6f), AstronautAt = new Vector2(-3.8f, 3.6f);
        // the hammer lies in the rover test area, front left of the rover, clear of the panel; yaw of its handle (deg)
        public static readonly Vector2 HammerAt = new Vector2(1.4f, 4.8f);
        public const float HammerYaw = 35f;
        public const float PanelCentreY = 0.8f;

        [MenuItem("SimFlake/World Generation/Build Warehouse", priority = 106)]
        public static void BuildMenu()
        {
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
            Build();
        }

        public static void BuildFromCommandLine()
        {
            try { Build(); EditorApplication.Exit(0); }
            catch (System.Exception e) { Debug.LogException(e); EditorApplication.Exit(1); }
        }

        static readonly Dictionary<string, Material> mats = new Dictionary<string, Material>();
        static Material Mat(string name, Color c, float metallic = 0, float smooth = 0.2f, Color emission = default, Texture2D tex = null, Vector2 tiling = default)
        {
            if (mats.TryGetValue(name, out var m)) return m;
            m = new Material(Shader.Find("Standard")) { name = name, color = c };
            m.SetFloat("_Metallic", metallic);
            m.SetFloat("_Glossiness", smooth);
            if (tex != null) { m.mainTexture = tex; m.mainTextureScale = tiling == default ? Vector2.one : tiling; }
            if (emission != default && emission.maxColorComponent > 0)
            {
                m.EnableKeyword("_EMISSION");
                m.SetColor("_EmissionColor", emission);
                m.globalIlluminationFlags = MaterialGlobalIlluminationFlags.None;
            }
            AssetDatabase.CreateAsset(m, $"{Dir}/Materials/{name}.mat");
            mats[name] = m;
            return m;
        }

        static Transform Group(string name, Transform parent = null)
        {
            var t = new GameObject(name).transform;
            if (parent != null) t.SetParent(parent, false);
            return t;
        }

        static GameObject Box(Transform parent, string name, Vector3 centre, Vector3 size, Material m, bool collide = true, float yaw = 0)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = name;
            go.transform.SetParent(parent, false);
            go.transform.localPosition = centre;
            go.transform.localRotation = Quaternion.Euler(0, yaw, 0);
            go.transform.localScale = size;
            go.GetComponent<MeshRenderer>().sharedMaterial = m;
            if (!collide) Object.DestroyImmediate(go.GetComponent<Collider>());
            return go;
        }

        static GameObject Cyl(Transform parent, string name, Vector3 centre, float diameter, float height, Material m, bool collide = true)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            go.name = name;
            go.transform.SetParent(parent, false);
            go.transform.localPosition = centre;
            go.transform.localScale = new Vector3(diameter, height * 0.5f, diameter);
            go.GetComponent<MeshRenderer>().sharedMaterial = m;
            Object.DestroyImmediate(go.GetComponent<Collider>());
            if (collide) { var c = go.AddComponent<CapsuleCollider>(); c.radius = 0.5f; c.height = 2f; }
            return go;
        }

        static void Label(Transform parent, string text, Vector3 pos, float yaw, float size = 0.012f, Color? col = null)
        {
            var font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            var t = new GameObject("Label: " + text.Split('\n')[0]).AddComponent<TextMesh>();
            t.transform.SetParent(parent, false);
            t.transform.localPosition = pos;
            t.transform.localRotation = Quaternion.Euler(0, yaw, 0);
            t.text = text; t.font = font; t.fontSize = 64; t.characterSize = size; t.anchor = TextAnchor.MiddleCenter;
            t.alignment = TextAlignment.Center; t.color = col ?? new Color(0.08f, 0.08f, 0.08f);
            t.GetComponent<MeshRenderer>().sharedMaterial = font.material;
        }

        /// <summary>A white sign board with black text, facing -z of its yaw.</summary>
        static void Placard(Transform parent, string text, Vector3 pos, float yaw, Vector2 size)
        {
            var g = Group("Placard", parent);
            g.localPosition = pos; g.localRotation = Quaternion.Euler(0, yaw, 0);
            Box(g, "board", Vector3.zero, new Vector3(size.x, size.y, 0.006f), Mat("Sign_White", new Color(0.92f, 0.92f, 0.9f), 0, 0.3f), false);
            // TextMesh line height = fontSize x characterSize / 10; a character is ~0.55 of that wide
            var lines = text.Split('\n');
            float lineH = Mathf.Min(size.y * 0.8f / lines.Length, size.x * 0.92f / (lines.Max(l => l.Length) * 0.55f));
            Label(g, text, new Vector3(0, 0, -0.0035f), 0, lineH / 6.4f);
        }

        public static void Build()
        {
            mats.Clear();
            var kbPrefab = PropsSetup.EnsureKeyboard();
            var hammerPrefab = PropsSetup.EnsureHammer();
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            if (AssetDatabase.IsValidFolder(Dir)) AssetDatabase.DeleteAsset(Dir);
            Directory.CreateDirectory(Dir + "/Materials");
            Directory.CreateDirectory(Dir + "/Meshes");
            AssetDatabase.Refresh();

            var root = Group("Warehouse (generated: WarehouseBuilder)");
            BuildShell(root);
            BuildLights(root);
            BuildFurniture(root);
            var props = Group("Props", root);
            BuildKeyboardBench(props, kbPrefab);
            BuildKeyboardPanel(props, kbPrefab, PropsSetup.EnsureEPaper());
            BuildHammers(props, hammerPrefab);

            // rover parked facing the keyboard panel (arm work: ROVER AND WORLD > CONFIGURATION > ARM)
            var rover = (GameObject)PrefabUtility.InstantiatePrefab(AssetDatabase.LoadAssetAtPath<GameObject>(DrivetrainSetup.Chassis2026));
            rover.transform.SetPositionAndRotation(new Vector3(RoverAt.x, 0.6f, RoverAt.y), Quaternion.identity);
            var rs = rover.GetComponentsInChildren<Renderer>().Where(r => r.enabled && !(r is ParticleSystemRenderer)).ToArray();
            if (rs.Length > 0) rover.transform.position += Vector3.up * (0.04f - rs.Min(r => r.bounds.min.y));

            // the astronaut, by the bench (Tab)
            var astro = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/Resources/Actors/Astronaut.prefab");
            if (astro != null)
            {
                var a = (GameObject)PrefabUtility.InstantiatePrefab(astro, scene);
                a.name = "Astronaut";
                var look = Bench - AstronautAt;
                a.transform.SetPositionAndRotation(new Vector3(AstronautAt.x, 0.02f, AstronautAt.y), Quaternion.Euler(0, Mathf.Atan2(look.x, look.y) * Mathf.Rad2Deg, 0));
            }

            var cam = new GameObject("Spectator Camera (right-drag + WASD)").AddComponent<Camera>();
            cam.tag = "MainCamera"; cam.nearClipPlane = 0.02f; cam.farClipPlane = 200f; cam.fieldOfView = 55;
            cam.clearFlags = CameraClearFlags.SolidColor; cam.backgroundColor = new Color(0.2f, 0.21f, 0.22f);
            cam.gameObject.AddComponent<AudioListener>();
            cam.gameObject.AddComponent<FreeFlyCamera>().speed = 3f;
            cam.transform.position = new Vector3(0.3f, 1.75f, 2.4f);
            cam.transform.LookAt(new Vector3(0.2f, 0.8f, 6f));

            // indoor lighting: no sky; flat trilight ambient + lamps + a realtime reflection probe (the plate and steel need reflections)
            RenderSettings.skybox = null;
            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Trilight;
            RenderSettings.ambientSkyColor = new Color(0.68f, 0.69f, 0.71f);
            RenderSettings.ambientEquatorColor = new Color(0.58f, 0.58f, 0.58f);
            RenderSettings.ambientGroundColor = new Color(0.40f, 0.40f, 0.39f);
            RenderSettings.fog = false;
            RenderSettings.defaultReflectionMode = UnityEngine.Rendering.DefaultReflectionMode.Custom;
            var probe = new GameObject("Reflection Probe (realtime, on awake)").AddComponent<ReflectionProbe>();
            probe.transform.position = new Vector3(0, 3f, 0);
            probe.mode = UnityEngine.Rendering.ReflectionProbeMode.Realtime;
            probe.refreshMode = UnityEngine.Rendering.ReflectionProbeRefreshMode.OnAwake;
            probe.timeSlicingMode = UnityEngine.Rendering.ReflectionProbeTimeSlicingMode.NoTimeSlicing;
            probe.size = new Vector3(HalfX * 2, 9.8f, HalfZ * 2);
            probe.center = new Vector3(0, 1.8f, 0);
            probe.boxProjection = true;
            probe.resolution = 256;
            probe.clearFlags = UnityEngine.Rendering.ReflectionProbeClearFlags.SolidColor;
            probe.backgroundColor = new Color(0.3f, 0.3f, 0.3f);
            var ls = new LightingSettings { name = "WarehouseLighting", bakedGI = false, realtimeGI = false };
            AssetDatabase.CreateAsset(ls, Dir + "/WarehouseLighting.lighting");
            Lightmapping.lightingSettings = ls;

            AssetDatabase.SaveAssets();
            EditorSceneManager.SaveScene(scene, ScenePath);
            TitleScreenBuilder.ApplyBuildSettings();
            Debug.Log($"[Warehouse] saved {ScenePath}; Build Settings: {string.Join(", ", EditorBuildSettings.scenes.Select(s => Path.GetFileNameWithoutExtension(s.path)))}");
        }

        // ---- building ------------------------------------------------------------------------------------------------
        static void BuildShell(Transform root)
        {
            var shell = Group("Shell", root);
            var concrete = Mat("Concrete_Floor", Color.white, 0, 0.32f, default, ConcreteTexture(), new Vector2(HalfX * 2 / 4f, HalfZ * 2 / 4f));
            var floor = Box(shell, "Floor (concrete, 4 m slabs)", new Vector3(0, -0.15f, 0), new Vector3(HalfX * 2 + 1, 0.3f, HalfZ * 2 + 1), concrete);
            floor.GetComponent<Collider>().sharedMaterial = AssetDatabase.LoadAssetAtPath<PhysicMaterial>("Assets/Materials/Asphalt.physicMaterial");
            // the cube's top face UV spans 0..1 over the whole floor: the material's tiling makes 4 m slabs
            var kerbMat = Mat("Concrete_Kerb", new Color(0.62f, 0.61f, 0.58f), 0, 0.15f);
            var cladding = Mat("Cladding_Steel", new Color(0.62f, 0.65f, 0.67f), 0.35f, 0.45f);
            var wallMeshLong = SaveMesh(Corrugated(HalfX * 2, Eaves + 0.4f - Kerb), "wall_long");
            var wallMeshShort = SaveMesh(Corrugated(HalfZ * 2, Eaves + 0.4f - Kerb), "wall_short");
            void Wall(string n, Vector3 at, float yaw, float len, Mesh mesh)
            {
                var w = new GameObject(n);
                w.transform.SetParent(shell, false);
                w.transform.localPosition = at; w.transform.localRotation = Quaternion.Euler(0, yaw, 0);
                w.AddComponent<MeshFilter>().sharedMesh = mesh;
                w.AddComponent<MeshRenderer>().sharedMaterial = cladding;
                var bc = w.AddComponent<BoxCollider>();
                bc.center = new Vector3(0, (Eaves + 0.4f - Kerb) * 0.5f, 0.05f); bc.size = new Vector3(len, Eaves + 0.4f - Kerb, 0.1f);
                Box(shell, n + " kerb", new Vector3(at.x, Kerb * 0.5f, at.z), new Vector3(len, Kerb, 0.25f), kerbMat, true, yaw);
            }
            // walls face inward (their -z faces the inside after the yaw)
            Wall("Wall north", new Vector3(0, Kerb, HalfZ), 0, HalfX * 2, wallMeshLong);
            Wall("Wall south", new Vector3(0, Kerb, -HalfZ), 180, HalfX * 2, wallMeshLong);
            Wall("Wall east", new Vector3(HalfX, Kerb, 0), 90, HalfZ * 2, wallMeshShort);
            Wall("Wall west", new Vector3(-HalfX, Kerb, 0), 270, HalfZ * 2, wallMeshShort);

            // portal frames: columns at the long walls, rafters across, purlins along; roof with skylights
            var steel = Mat("Steel_Frame", new Color(0.24f, 0.33f, 0.44f), 0.5f, 0.4f);
            var purlinMat = Mat("Steel_Purlin", new Color(0.7f, 0.72f, 0.72f), 0.6f, 0.45f);
            var frames = Group("Portal frames", shell);
            for (float x = -16; x <= 16.1f; x += 8)
            {
                foreach (float z in new[] { -HalfZ + 0.35f, HalfZ - 0.35f })
                {
                    Box(frames, "column web", new Vector3(x, Eaves * 0.5f, z), new Vector3(0.02f, Eaves, 0.36f), steel);
                    Box(frames, "column flange", new Vector3(x - 0.09f, Eaves * 0.5f, z), new Vector3(0.012f, Eaves, 0.36f), steel, false);
                    Box(frames, "column flange", new Vector3(x + 0.09f, Eaves * 0.5f, z), new Vector3(0.012f, Eaves, 0.36f), steel, false);
                    Box(frames, "base plate", new Vector3(x, 0.01f, z), new Vector3(0.4f, 0.02f, 0.5f), steel, false);
                }
                Box(frames, "rafter", new Vector3(x, Eaves + 0.25f, 0), new Vector3(0.2f, 0.5f, HalfZ * 2), steel, false);
            }
            for (float z = -HalfZ + 1; z < HalfZ; z += 2)
                Box(frames, "purlin", new Vector3(0, Eaves + 0.56f, z), new Vector3(HalfX * 2, 0.12f, 0.06f), purlinMat, false);
            var roofMat = Mat("Roof_Liner", new Color(0.78f, 0.78f, 0.75f), 0.1f, 0.2f);
            Box(shell, "Roof", new Vector3(0, Eaves + 0.68f, 0), new Vector3(HalfX * 2 + 0.6f, 0.12f, HalfZ * 2 + 0.6f), roofMat);
            var sky = Mat("Skylight", new Color(0.9f, 0.92f, 0.95f), 0, 0.6f, new Color(0.95f, 0.97f, 1f) * 1.1f);
            foreach (float x in new[] { -12f, -4f, 4f, 12f })
                foreach (float z in new[] { -7f, 0f, 7f })
                    Box(shell, "Skylight", new Vector3(x, Eaves + 0.61f, z), new Vector3(1.6f, 0.02f, 4.5f), sky, false);

            // doors on the south wall: two roll-up doors (closed) and a personnel door with an exit sign
            var doorMat = Mat("Rollup_Door", new Color(0.72f, 0.74f, 0.76f), 0.4f, 0.4f);
            var yellow = Mat("Safety_Yellow", new Color(0.95f, 0.75f, 0.08f), 0, 0.4f);
            foreach (float x in new[] { -11f, 11f })
            {
                var d = Group("Roll-up door", shell);
                d.localPosition = new Vector3(x, 0, -HalfZ + 0.2f);
                for (int i = 0; i < 50; i++)
                    Box(d, "slat", new Vector3(0, 0.05f + i * 0.1f, (i % 2) * 0.01f), new Vector3(5f, 0.09f, 0.03f), doorMat, i == 0);
                Box(d, "hood", new Vector3(0, 5.3f, 0.25f), new Vector3(5.4f, 0.6f, 0.5f), doorMat, false);
                foreach (float s in new[] { -2.6f, 2.6f })
                {
                    Box(d, "guide", new Vector3(s, 2.6f, 0.05f), new Vector3(0.12f, 5.2f, 0.12f), steel, false);
                    Cyl(d, "bollard", new Vector3(s + Mathf.Sign(s) * 0.25f, 0.5f, 0.6f), 0.15f, 1f, yellow);
                }
            }
            var pd = Group("Personnel door", shell);
            pd.localPosition = new Vector3(0, 0, -HalfZ + 0.15f);
            Box(pd, "door", new Vector3(0, 1.05f, 0), new Vector3(1.0f, 2.1f, 0.06f), Mat("Door_Grey", new Color(0.45f, 0.47f, 0.5f), 0.3f, 0.4f));
            Box(pd, "handle", new Vector3(0.38f, 1.0f, 0.05f), new Vector3(0.14f, 0.025f, 0.03f), purlinMat, false);
            Box(pd, "exit sign", new Vector3(0, 2.45f, 0.08f), new Vector3(0.4f, 0.16f, 0.06f), Mat("Exit_Green", new Color(0.1f, 0.6f, 0.25f), 0, 0.5f, new Color(0.1f, 0.9f, 0.35f) * 1.2f), false);
            Label(pd, "EXIT", new Vector3(0, 2.45f, 0.115f), 180, 0.012f, Color.white);

            // floor markings: yellow walkway lines, a hatched rover area
            var marks = Group("Floor markings", shell);
            foreach (float z in new[] { -2.2f, -0.2f })
                Box(marks, "walkway line", new Vector3(0, 0.002f, z), new Vector3(HalfX * 2 - 1.5f, 0.004f, 0.1f), yellow, false);
            var area = new Rect(0.4f, 0.8f, 4.4f, 7.2f);   // x, z, w, d around the rover and the panel
            Box(marks, "rover area", new Vector3(area.x + area.width * 0.5f, 0.002f, area.y), new Vector3(area.width, 0.004f, 0.08f), yellow, false);
            Box(marks, "rover area", new Vector3(area.x + area.width * 0.5f, 0.002f, area.y + area.height), new Vector3(area.width, 0.004f, 0.08f), yellow, false);
            Box(marks, "rover area", new Vector3(area.x, 0.002f, area.y + area.height * 0.5f), new Vector3(0.08f, 0.004f, area.height), yellow, false);
            Box(marks, "rover area", new Vector3(area.x + area.width, 0.002f, area.y + area.height * 0.5f), new Vector3(0.08f, 0.004f, area.height), yellow, false);
            Label(marks, "ROVER TEST AREA", new Vector3(area.x + area.width * 0.5f, 0.006f, area.y + 0.35f), 0, 0.03f, new Color(0.95f, 0.75f, 0.08f));
            marks.Find("Label: ROVER TEST AREA").localRotation = Quaternion.Euler(90, 0, 0);
        }

        static void BuildLights(Transform root)
        {
            var lights = Group("High-bay lights", root);
            var shade = Mat("Lamp_Shade", new Color(0.5f, 0.52f, 0.55f), 0.7f, 0.5f);
            var lens = Mat("Lamp_Lens", Color.white, 0, 0.8f, new Color(1f, 0.97f, 0.9f) * 1.6f);
            var rod = Mat("Steel_Purlin", Color.white);
            int i = 0;
            foreach (float x in new[] { -12f, 0f, 12f })
                foreach (float z in new[] { -6f, 5f })
                {
                    var l = Group("Lamp", lights);
                    l.localPosition = new Vector3(x, 7.6f, z);
                    Cyl(l, "rod", new Vector3(0, 1.0f, 0), 0.03f, 1.9f, rod, false);
                    Cyl(l, "shade", new Vector3(0, 0.12f, 0), 0.55f, 0.28f, shade, false);
                    Cyl(l, "lens", new Vector3(0, -0.03f, 0), 0.46f, 0.02f, lens, false);
                    var light = new GameObject("Spot").AddComponent<Light>();
                    light.transform.SetParent(l, false);
                    light.transform.localPosition = new Vector3(0, -0.1f, 0);
                    light.transform.localRotation = Quaternion.Euler(90, 0, 0);
                    light.type = LightType.Spot; light.spotAngle = 125; light.innerSpotAngle = 60; light.range = 30; light.intensity = 2.3f;
                    light.color = new Color(1f, 0.96f, 0.9f);
                    // shadows from the two lamps over the props only (cost)
                    light.shadows = (x == 0 && z == 5f) || (x == 12f && z == 5f) ? LightShadows.Soft : LightShadows.None;
                    light.shadowStrength = 0.7f;
                    light.renderMode = LightRenderMode.ForcePixel;
                    i++;
                }
        }

        static void BuildFurniture(Transform root)
        {
            var f = Group("Furniture", root);
            var rackBlue = Mat("Rack_Blue", new Color(0.12f, 0.27f, 0.55f), 0.4f, 0.4f);
            var rackOrange = Mat("Rack_Orange", new Color(0.92f, 0.42f, 0.08f), 0.3f, 0.45f);
            var mdf = Mat("Shelf_Board", new Color(0.62f, 0.5f, 0.36f), 0, 0.2f);
            var wood = Mat("Pallet_Wood", new Color(0.66f, 0.55f, 0.38f), 0, 0.15f);
            var cardboard = Mat("Cardboard", new Color(0.62f, 0.47f, 0.3f), 0, 0.12f);
            // pallet racking along the north wall: bays for the next props
            string[] bays = { "LANDER PARTS (TODO)\nvalve, buttons, switches, knobs", "SAMPLE CACHE + TUBE (TODO)\nURC 1.d.ii", "TOOLBOXES (TODO)\nURC 1.c.iii",
                              "DELIVERY OBJECTS (TODO)\n<= 5 kg, 40 cm, 7.5 cm grip", "LOCKS + KEY, CAM-LOCK HOSE (TODO)", "ROCK PICK HAMMER\nURC 1.e.viii (fetch one: test area)" };
            float bayW = 2.7f, x0 = -bayW * bays.Length * 0.5f;
            var rack = Group("Pallet racking", f);
            rack.localPosition = new Vector3(0, 0, HalfZ - 1.3f);
            for (int b = 0; b <= bays.Length; b++)
                foreach (float z in new[] { -0.5f, 0.5f })
                    Box(rack, "upright", new Vector3(x0 + b * bayW, 2.25f, z), new Vector3(0.08f, 4.5f, 0.08f), rackBlue);
            for (int b = 0; b < bays.Length; b++)
            {
                float cx = x0 + (b + 0.5f) * bayW;
                foreach (float y in new[] { 1.5f, 3.0f })
                {
                    foreach (float z in new[] { -0.5f, 0.5f }) Box(rack, "beam", new Vector3(cx, y, z), new Vector3(bayW - 0.08f, 0.12f, 0.05f), rackOrange, false);
                    Box(rack, "shelf", new Vector3(cx, y + 0.075f, 0), new Vector3(bayW - 0.1f, 0.02f, 1.0f), mdf);
                }
                Placard(rack, bays[b], new Vector3(cx, 1.25f, -0.56f), 0, new Vector2(1.3f, 0.32f));
                // a few boxes on the top shelf so the racks don't look empty
                for (int k = 0; k < 2; k++)
                    Box(rack, "box", new Vector3(cx - 0.6f + k * 1.1f, 3.3f, 0.05f), new Vector3(0.6f + 0.1f * k, 0.42f, 0.55f), cardboard, true, k * 7);
            }
            // pallets of boxes by the east wall, a tool chest by the bench
            for (int k = 0; k < 3; k++)
            {
                var p = Group("Pallet", f);
                p.localPosition = new Vector3(HalfX - 2.2f, 0, -8f + k * 2.1f);
                p.localRotation = Quaternion.Euler(0, k * 4 - 3, 0);
                Box(p, "deck", new Vector3(0, 0.12f, 0), new Vector3(1.2f, 0.04f, 1.0f), wood);
                for (int s = -1; s <= 1; s++) Box(p, "stringer", new Vector3(0, 0.05f, s * 0.45f), new Vector3(1.2f, 0.1f, 0.1f), wood, false);
                for (int s = 0; s < 1 + k % 2; s++) Box(p, "boxes", new Vector3(0, 0.44f + s * 0.6f, 0), new Vector3(1.1f, 0.6f, 0.9f), cardboard);
            }
            var red = Mat("Tool_Chest_Red", new Color(0.7f, 0.06f, 0.05f), 0.4f, 0.55f);
            var chest = Group("Tool chest", f);
            chest.localPosition = new Vector3(Bench.x - 2.0f, 0, Bench.y + 0.3f);
            Box(chest, "body", new Vector3(0, 0.5f, 0), new Vector3(0.7f, 1.0f, 0.46f), red);
            for (int d = 0; d < 6; d++) Box(chest, "drawer handle", new Vector3(0, 0.15f + d * 0.15f, -0.235f), new Vector3(0.5f, 0.012f, 0.012f), Mat("Steel_Purlin", Color.white), false);
            var ext = Group("Fire extinguisher", f);
            ext.localPosition = new Vector3(-HalfX + 0.3f, 0, 2f);
            Cyl(ext, "cylinder", new Vector3(0, 0.95f, 0), 0.16f, 0.55f, red);
            Box(ext, "bracket", new Vector3(-0.1f, 1.0f, 0), new Vector3(0.02f, 0.3f, 0.2f), Mat("Steel_Purlin", Color.white), false);
        }

        // ---- props -------------------------------------------------------------------------------------------------
        static void BuildKeyboardBench(Transform props, GameObject kbPrefab)
        {
            var g = Group("Workbench: Redragon K552 (loose)", props);
            g.localPosition = new Vector3(Bench.x, 0, Bench.y);
            var steel = Mat("Bench_Steel", new Color(0.2f, 0.22f, 0.24f), 0.5f, 0.4f);
            var top = Mat("Bench_Top", new Color(0.55f, 0.43f, 0.3f), 0, 0.35f);
            const float h = 0.9f;
            Box(g, "top (beech)", new Vector3(0, h - 0.02f, 0), new Vector3(2.0f, 0.04f, 0.8f), top);
            foreach (float x in new[] { -0.95f, 0.95f })
                foreach (float z in new[] { -0.35f, 0.35f })
                    Box(g, "leg", new Vector3(x, (h - 0.04f) * 0.5f, z), new Vector3(0.05f, h - 0.04f, 0.05f), steel);
            Box(g, "shelf", new Vector3(0, 0.18f, 0), new Vector3(1.9f, 0.02f, 0.7f), steel);
            Box(g, "back rail", new Vector3(0, h + 0.15f, 0.38f), new Vector3(2.0f, 0.3f, 0.03f), Mat("Pegboard", new Color(0.82f, 0.8f, 0.74f), 0, 0.2f), false);
            var kb = (GameObject)PrefabUtility.InstantiatePrefab(kbPrefab, g);
            kb.name = "Keyboard K552 (bench)";
            kb.transform.localPosition = new Vector3(0.05f, h + 0.0025f, -0.05f);
            kb.transform.localRotation = Quaternion.Euler(0, -6f, 0);
            Placard(g, "REDRAGON K552 KUMARA\n87 keys, Outemu Blue (clicky)\nURC 2027 rule 1.d.ii keyboard\nLMB: press a key", new Vector3(0.62f, h + 0.08f, -0.25f), -10, new Vector2(0.36f, 0.16f));
        }

        static void BuildKeyboardPanel(Transform props, GameObject kbPrefab, GameObject displayPrefab)
        {
            var g = Group("Keyboard panel (rules 1.d.ii figure)", props);
            g.localPosition = new Vector3(Panel.x, 0, Panel.y);
            var steel = Mat("Bench_Steel", Color.white);
            var black = Mat("Panel_Black", new Color(0.03f, 0.03f, 0.03f), 0.1f, 0.35f);
            // the panel faces -z (south); the keyboard is centred at PanelCentreY, the launch-key display above it (our guess at
            // the lander's layout: the rules give neither)
            const float pw = 0.46f, pt = 0.012f, below = 0.115f, above = 0.205f;
            float top = PanelCentreY + above;
            // stand: base, two uprights
            Box(g, "base", new Vector3(0, 0.01f, 0.05f), new Vector3(0.7f, 0.02f, 0.45f), steel);
            foreach (float x in new[] { -0.27f, 0.27f }) Box(g, "upright", new Vector3(x, (top + 0.01f) * 0.5f, 0.03f), new Vector3(0.04f, top + 0.01f, 0.04f), steel);
            Box(g, "panel (black)", new Vector3(0, PanelCentreY + (above - below) * 0.5f, 0.0f), new Vector3(pw, above + below, pt), black);
            foreach (float y in new[] { PanelCentreY, PanelCentreY + 0.14f })
                foreach (float x in new[] { -0.25f, 0.25f }) Box(g, "bracket", new Vector3(x, y, 0.02f), new Vector3(0.05f, 0.05f, 0.03f), steel, false);
            Vector3 face = new Vector3(0, PanelCentreY, -pt * 0.5f);
            var kb = (GameObject)PrefabUtility.InstantiatePrefab(kbPrefab, g);
            kb.name = "Keyboard K552 (panel, mounted)";
            kb.transform.localPosition = face + new Vector3(0, 0, -0.0005f);
            kb.transform.localRotation = Quaternion.Euler(-90, 0, 0);   // keys face -z, the keyboard's back edge up
            var kp = kb.GetComponent<KeyboardProp>();
            kp.mounted = true;
            kp.cableLength = 0;
            PrefabUtility.RecordPrefabInstancePropertyModifications(kp);
            var ros = kb.AddComponent<KeyboardRos>();
            ros.topicName = "keyboard";
            // ArUco 4x4_50 tags (2 cm printed squares incl. a 1-cell white border) diagonally off the keyboard's corners, as in
            // the rules' figure: id 1 top-left, 2 bottom-left, 3 bottom-right, 4 top-right (seen from the front)
            float hx = kp.width * 0.0005f + 0.0115f, hy = kp.depth * 0.0005f + 0.0115f;
            var tags = new[] { (1, -hx, hy), (2, -hx, -hy), (3, hx, -hy), (4, hx, hy) };
            foreach (var (id, x, y) in tags)
            {
                var t = new GameObject($"ArUco {id}").AddComponent<ArucoTag>();
                t.transform.SetParent(g, false);
                t.transform.localPosition = face + new Vector3(x, y, -0.0002f);
                t.transform.localRotation = Quaternion.Euler(-90, 0, 0);
                t.id = id; t.size = 0.02f; t.template = PropsSetup.ArucoPaper;
            }
            // the launch-key e-paper display (Waveshare 4.2"), landscape, 2 cm above the top tags, showing what's typed
            var d = (GameObject)PrefabUtility.InstantiatePrefab(displayPrefab, g);
            d.name = "E-paper display Waveshare 4.2 (launch key)";
            var ep = d.GetComponent<EPaperDisplay>();
            float dh = (ep.spec != null ? ep.spec.board.y : 78.5f) * 0.001f;
            d.transform.localPosition = face + new Vector3(0, hy + 0.01f + 0.02f + dh * 0.5f, 0);
            d.transform.localRotation = Quaternion.Euler(-90, 0, 0);   // faces -z, image top up
            ep.keyboard = kp;
            PrefabUtility.RecordPrefabInstancePropertyModifications(ep);
            Placard(g, "KEYBOARD PANEL (URC 2027 1.d.ii)\nmounted vertically, ArUco 4x4_50 2 cm, ids 1-4\nWaveshare 4.2in e-paper: launch key\n/sim/keyboard/typed, /sim/keyboard/clear", new Vector3(0, top + 0.11f, 0.0f), 0, new Vector2(0.44f, 0.17f));
        }

        static void BuildHammers(Transform props, GameObject prefab)
        {
            // to fetch: lying on the floor in the rover test area, with the sim-only ground truth (/sim/hammer/pose, /lifted)
            var g = Group("Rock pick hammer (fetch, 1.e.viii)", props);
            var h = (GameObject)PrefabUtility.InstantiatePrefab(prefab, g);
            h.name = "Rock pick hammer KEILEOHO (floor)";
            h.transform.SetPositionAndRotation(new Vector3(HammerAt.x, RockPickHammer.LyingHeight + 0.003f, HammerAt.y), RockPickHammer.Lying(HammerYaw));
            h.AddComponent<HammerRos>().topicName = "hammer";
            Label(g, "ROCK PICK HAMMER\nURC 1.e.viii FETCH", new Vector3(HammerAt.x - 0.05f, 0.006f, HammerAt.y - 0.42f), 0, 0.012f, new Color(0.95f, 0.75f, 0.08f));
            g.Find("Label: ROCK PICK HAMMER").localRotation = Quaternion.Euler(90, 0, 0);
            // on display in its rack bay (the sixth, lower shelf), handle along the rack
            const float bayW = 2.7f; const int bays = 6;
            var d = (GameObject)PrefabUtility.InstantiatePrefab(prefab, props);
            d.name = "Rock pick hammer KEILEOHO (rack)";
            d.transform.SetPositionAndRotation(new Vector3(-bayW * bays * 0.5f + 5.5f * bayW, 1.585f + RockPickHammer.LyingHeight + 0.003f, HalfZ - 1.3f - 0.1f), RockPickHammer.Lying(90));
        }

        // ---- generated assets ----------------------------------------------------------------------------------------
        static Mesh SaveMesh(Mesh m, string name)
        {
            m.name = name;
            AssetDatabase.CreateAsset(m, $"{Dir}/Meshes/{name}.asset");
            return m;
        }

        /// <summary>Trapezoidal steel cladding sheet (32 mm ribs every 200 mm), local x along the wall, y up, ribs toward -z (inside).</summary>
        static Mesh Corrugated(float length, float height)
        {
            var v = new List<Vector3>(); var uv = new List<Vector2>(); var t = new List<int>();
            // one period: valley 70 mm, slope 30, crest 70, slope 30 (mm)
            float[] px = { 0f, 0.07f, 0.10f, 0.17f, 0.20f };
            float[] pz = { 0f, 0f, -0.032f, -0.032f, 0f };
            int periods = Mathf.CeilToInt(length / 0.2f);
            var cols = new List<(float x, float z)>();
            for (int p = 0; p < periods; p++)
                for (int k = 0; k < 4; k++)
                {
                    // each corner doubled for hard creases
                    cols.Add((p * 0.2f + px[k] - length * 0.5f, pz[k]));
                    cols.Add((p * 0.2f + px[k + 1] - length * 0.5f, pz[k + 1]));
                }
            for (int c = 0; c < cols.Count; c += 2)
            {
                int i = v.Count;
                var (x0, z0) = cols[c]; var (x1, z1) = cols[c + 1];
                v.Add(new Vector3(x0, 0, z0)); v.Add(new Vector3(x1, 0, z1)); v.Add(new Vector3(x1, height, z1)); v.Add(new Vector3(x0, height, z0));
                uv.Add(new Vector2(x0, 0)); uv.Add(new Vector2(x1, 0)); uv.Add(new Vector2(x1, height)); uv.Add(new Vector2(x0, height));
                // faces toward -z: wind so the normal points at -z
                t.AddRange(new[] { i, i + 2, i + 1, i, i + 3, i + 2 });
            }
            var m = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
            m.SetVertices(v); m.SetUVs(0, uv); m.SetTriangles(t, 0);
            m.RecalculateNormals(); m.RecalculateBounds();
            // make sure the normals face the inside (-z); flip if the winding came out the other way
            if (m.normals.Length > 0 && m.normals[0].z > 0) { t.Reverse(); m.SetTriangles(t, 0); m.RecalculateNormals(); }
            return m;
        }

        /// <summary>Polished concrete slab texture (one 4 m slab, saw-cut joint along two edges), saved as a PNG asset.</summary>
        static Texture2D ConcreteTexture()
        {
            const int N = 1024;
            var tex = new Texture2D(N, N, TextureFormat.RGB24, true);
            var px = new Color32[N * N];
            var rnd = new System.Random(11);
            float[] off = Enumerable.Range(0, 8).Select(_ => (float)rnd.NextDouble() * 100f).ToArray();
            float Noise(float x, float y)
            {
                float s = 0, a = 0.5f, f = 1f / 128f;
                for (int o = 0; o < 6; o++) { s += a * (Mathf.PerlinNoise(x * f + off[o], y * f + off[o + 1 & 7]) - 0.5f); a *= 0.55f; f *= 2.1f; }
                return s;
            }
            for (int y = 0; y < N; y++)
            for (int x = 0; x < N; x++)
            {
                // periodic noise: blend the four wraps so the slab tiles
                float u = x / (float)N, w = y / (float)N;
                float n = Noise(x, y) * (1 - u) * (1 - w) + Noise(x - N, y) * u * (1 - w) + Noise(x, y - N) * (1 - u) * w + Noise(x - N, y - N) * u * w;
                float speck = rnd.NextDouble() < 0.004 ? -0.06f : 0;
                float g = 0.60f + n * 0.22f + speck;
                if (x < 3 || y < 3) g = Mathf.Min(g, 0.34f + 0.05f * Mathf.Min(x, y));   // saw-cut joint
                byte b = (byte)Mathf.Clamp(g * 255, 0, 255);
                px[y * N + x] = new Color32(b, b, (byte)Mathf.Clamp(g * 0.97f * 255, 0, 255), 255);
            }
            tex.SetPixels32(px); tex.Apply();
            string path = $"{Dir}/Concrete_Slab.png";
            File.WriteAllBytes(path, tex.EncodeToPNG());
            Object.DestroyImmediate(tex);
            AssetDatabase.ImportAsset(path);
            var imp = (TextureImporter)AssetImporter.GetAtPath(path);
            imp.wrapMode = TextureWrapMode.Repeat; imp.anisoLevel = 8; imp.mipmapEnabled = true;
            imp.SaveAndReimport();
            return AssetDatabase.LoadAssetAtPath<Texture2D>(path);
        }
    }
}
