using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// Builds <c>Assets/Scenes/TitleScreen.unity</c>: desert ground, mesa sky at sunset, a camera behind the truck and the
    /// <see cref="TitleScreen"/> object (the truck, props and the rover in the bed are made at run time from code). Its
    /// materials are assets in <c>Worlds/TitleScreen/Materials</c> (so player builds include their shader; values from
    /// <see cref="TitleScreen.Specs"/>, rewritten on every build). Also sets the project's Build Settings: the title first,
    /// then every world, so <c>SimFlake &gt; Build Linux Player</c> makes the whole game.
    /// Menu <c>SimFlake &gt; World Generation &gt; Build Title Screen</c>, or headless
    /// <c>-executeMethod SimFlake.EditorTools.TitleScreenBuilder.BuildFromCommandLine</c>. Re-running replaces the scene.
    /// </summary>
    public static class TitleScreenBuilder
    {
        public const string ScenePath = "Assets/Scenes/TitleScreen.unity";
        const string Dir = "Assets/Worlds/TitleScreen";

        /// <summary>Worlds after the title in the build, in this order (the personal player and the Build menu use it).</summary>
        public static readonly string[] Worlds =
        {
            "Assets/Scenes/TaskWorlds/UrcAutonomySite.unity",
            "Assets/Scenes/ChassisPlayground.unity",
            "Assets/Scenes/TaskWorlds/BadlandsTraversal.unity",
            "Assets/Scenes/TaskWorlds/WaypointTask.unity",
            "Assets/Scenes/SoilYard.unity",
            "Assets/Scenes/Warehouse.unity",
            "Assets/Scenes/ArmScene.unity",
            "Assets/Scenes/SampleScene.unity",
        };

        [MenuItem("SimFlake/World Generation/Build Title Screen", priority = 105)]
        public static void BuildMenu() => Build();

        public static void BuildFromCommandLine()
        {
            try { Build(); EditorApplication.Exit(0); }
            catch (System.Exception e) { Debug.LogException(e); EditorApplication.Exit(1); }
        }

        static void Build()
        {
            Directory.CreateDirectory(Dir + "/Materials");
            AssetDatabase.Refresh();
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            // materials (rewritten from the table every time)
            var mats = TitleScreen.Specs.Select(sp =>
            {
                string path = $"{Dir}/Materials/{sp.name}.mat";
                var fresh = TitleScreen.MakeMaterial(sp.name);
                var m = AssetDatabase.LoadAssetAtPath<Material>(path);
                if (m == null) { AssetDatabase.CreateAsset(fresh, path); return fresh; }
                m.CopyPropertiesFromMaterial(fresh); m.shaderKeywords = fresh.shaderKeywords; m.globalIlluminationFlags = fresh.globalIlluminationFlags;
                EditorUtility.SetDirty(m);
                return m;
            }).ToList();

            // ground: the URC site's hardpack detail texture, tinted desert tan, 2 m per repeat
            var groundMat = AssetDatabase.LoadAssetAtPath<Material>($"{Dir}/Materials/Ground.mat");
            if (groundMat == null) { groundMat = new Material(Shader.Find("Standard")) { name = "Ground" }; AssetDatabase.CreateAsset(groundMat, $"{Dir}/Materials/Ground.mat"); }
            groundMat.mainTexture = AssetDatabase.LoadAssetAtPath<Texture2D>("Assets/Worlds/UrcSite/Source/Layers/Hardpack_Detail.jpg");
            groundMat.color = new Color(0.86f, 0.70f, 0.52f);
            groundMat.mainTextureScale = new Vector2(400, 400);
            var nrm = AssetDatabase.LoadAssetAtPath<Texture2D>("Assets/Worlds/UrcSite/Source/Layers/Hardpack_Normal.jpg");
            if (nrm != null) { groundMat.SetTexture("_BumpMap", nrm); groundMat.EnableKeyword("_NORMALMAP"); groundMat.SetTextureScale("_BumpMap", new Vector2(400, 400)); }
            groundMat.SetFloat("_Glossiness", 0.05f);
            EditorUtility.SetDirty(groundMat);
            var ground = GameObject.CreatePrimitive(PrimitiveType.Plane);
            ground.name = "Ground";
            ground.transform.localScale = new Vector3(80, 1, 80);      // 800 m: fog hides the edge
            ground.GetComponent<Renderer>().sharedMaterial = groundMat;

            // sky, sun, fog: the desert mesas at sunset
            var env = SkyBuilder.Apply(SkyBuilder.Desert);
            env.timeOfDay = SkyEnvironment.TimeOfDay.Sunset;
            env.Apply();

            // the truck and its staging area are built at run time (TitleScreen); it sits at the origin facing +z
            var title = new GameObject("Title Screen").AddComponent<TitleScreen>();
            var spot = new GameObject("Truck").transform;
            spot.SetParent(title.transform, false);
            spot.localRotation = Quaternion.Euler(0, TruckYaw, 0);
            title.truckSpot = spot;
            title.materials = mats;
            title.ground = ground.GetComponent<MeshFilter>();
            SceneryMaterials(title);

            // camera behind and left of the open tailgate, the truck to the right of the menu panel, the comms station between them
            var cam = new GameObject("Main Camera") { tag = "MainCamera" }.AddComponent<Camera>();
            cam.gameObject.AddComponent<AudioListener>();
            cam.fieldOfView = 38; cam.nearClipPlane = 0.05f; cam.farClipPlane = 4000;
            var p = spot.TransformPoint(CameraFrom);
            cam.transform.position = p;
            cam.transform.LookAt(spot.TransformPoint(CameraAt));
            title.viewCamera = cam;

            EditorSceneManager.SaveScene(scene, ScenePath);
            AssetDatabase.SaveAssets();

            ApplyBuildSettings();
            Debug.Log($"[TitleScreen] built {ScenePath}; Build Settings: {string.Join(", ", EditorBuildSettings.scenes.Select(s => Path.GetFileNameWithoutExtension(s.path)))}");
        }

        /// <summary>Build Settings: the title first, then the worlds that exist (world builders call this too).</summary>
        public static void ApplyBuildSettings()
        {
            EditorBuildSettings.scenes = new[] { ScenePath }.Concat(Worlds.Where(File.Exists))
                .Select(s => new EditorBuildSettingsScene(s, true)).ToArray();
        }

        // Materials for the scenery TitleScreen scatters at run time: the URC site's shrub cards, and its sandstone texture in
        // three pebble colours (tan sandstone, red-brown ironstone, grey; the pebbles in the team's badlands camp photo).
        static void SceneryMaterials(TitleScreen title)
        {
            const string Props = "Assets/Worlds/UrcSite/Source/Props";
            Material Asset(string name, Shader shader)
            {
                string path = $"{Dir}/Materials/{name}.mat";
                var m = AssetDatabase.LoadAssetAtPath<Material>(path);
                if (m == null) { m = new Material(shader) { name = name }; AssetDatabase.CreateAsset(m, path); }
                m.shader = shader;
                return m;
            }
            var shrub = Asset("Shrub", Shader.Find("SimFlake/DesertShrub"));
            shrub.mainTexture = AssetDatabase.LoadAssetAtPath<Texture2D>(Props + "/ShrubAtlas.png");
            EditorUtility.SetDirty(shrub);
            title.shrubMaterial = shrub;

            var albedo = AssetDatabase.LoadAssetAtPath<Texture2D>(Props + "/Rock_Albedo.jpg");
            var normal = AssetDatabase.LoadAssetAtPath<Texture2D>(Props + "/Rock_Normal.jpg");
            title.rockMaterials.Clear();
            foreach (var (name, c) in new[] { ("Stone_Tan", new Color(0.60f, 0.51f, 0.39f)), ("Stone_Ironstone", new Color(0.40f, 0.24f, 0.16f)),
                                              ("Stone_Grey", new Color(0.44f, 0.42f, 0.39f)) })
            {
                var m = Asset(name, Shader.Find("Standard"));
                m.color = c * (1f / 0.76f);     // the texture is light grey (0.76): texture x colour = the colour
                m.mainTexture = albedo; m.SetTexture("_BumpMap", normal); m.EnableKeyword("_NORMALMAP"); m.SetFloat("_BumpScale", 1.2f);
                m.SetFloat("_Glossiness", 0.06f);
                EditorUtility.SetDirty(m);
                title.rockMaterials.Add(m);
            }
        }

        // framing (truck space: x right, y up, z forward, the bed's rear edge at z = 0)
        const float TruckYaw = 340f;
        static readonly Vector3 CameraFrom = new Vector3(-1.4f, 1.55f, -4.1f), CameraAt = new Vector3(-1.1f, 1.0f, 1.2f);
    }
}
