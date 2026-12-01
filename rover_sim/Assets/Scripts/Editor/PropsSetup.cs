using System.IO;
using UnityEditor;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// Assets for interactable props (the URC course objects, claude/urc-interactables.md): switch specs, material templates and
    /// prefabs under Assets/Prefabs/Props/. The props build their meshes in code at run time; the prefab holds the settings.
    ///   menu SimFlake > Props > Set Up Props, or -executeMethod SimFlake.EditorTools.PropsSetup.SetUpFromCommandLine
    /// Spec assets are created if missing and never overwritten (tuning survives); materials and prefabs are rewritten.
    /// </summary>
    public static class PropsSetup
    {
        public const string Dir = "Assets/Prefabs/Props/Keyboard";
        public const string KeyboardPrefab = Dir + "/Keyboard_K552.prefab";
        public const string OutemuBlue = Dir + "/Switch_OutemuBlue.asset";
        public const string MatDir = Dir + "/Materials";
        public const string HammerDir = "Assets/Prefabs/Props/Hammer";
        public const string HammerPrefab = HammerDir + "/RockPick_KEILEOHO.prefab";
        public const string EPaperDir = "Assets/Prefabs/Props/EPaper";
        public const string EPaperPrefab = EPaperDir + "/EPaper_Waveshare42.prefab";
        public const string EPaperSpecPath = EPaperDir + "/EPaper_Waveshare42.asset";
        public const string LockDir = "Assets/Prefabs/Props/Lock";
        public const string LockPrefab = LockDir + "/Lock_Tubular7Pin.prefab";
        public const string KeyPrefab = LockDir + "/Key_Tubular7Pin.prefab";

        [MenuItem("SimFlake/Props/Set Up Props (keyboard, display, hammer, locks)", priority = 330)]
        public static void SetUp() { EnsureKeyboard(); EnsureEPaper(); EnsureHammer(); EnsureLock(); }

        public static void SetUpFromCommandLine()
        {
            try { SetUp(); EditorApplication.Exit(0); }
            catch (System.Exception e) { Debug.LogException(e); EditorApplication.Exit(1); }
        }

        /// <summary>Standard material template (a .mat, so player builds include the shader and the emission variant).</summary>
        public static Material Template(string name, Color c, float metallic, float smooth, bool emission = false, string dir = MatDir)
        {
            Directory.CreateDirectory(dir);
            string path = $"{dir}/{name}.mat";
            var m = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (m == null) { m = new Material(Shader.Find("Standard")); AssetDatabase.CreateAsset(m, path); }
            m.color = c;
            m.SetFloat("_Metallic", metallic);
            m.SetFloat("_Glossiness", smooth);
            if (emission)
            {
                m.EnableKeyword("_EMISSION");
                m.SetColor("_EmissionColor", Color.black);
                m.globalIlluminationFlags = MaterialGlobalIlluminationFlags.None;
            }
            EditorUtility.SetDirty(m);
            return m;
        }

        public static GameObject EnsureKeyboard()
        {
            Directory.CreateDirectory(Dir);
            var spec = AssetDatabase.LoadAssetAtPath<KeySwitchSpec>(OutemuBlue);
            if (spec == null)
            {
                spec = ScriptableObject.CreateInstance<KeySwitchSpec>();
                AssetDatabase.CreateAsset(spec, OutemuBlue);
                Debug.Log("[Props] created " + OutemuBlue);
            }
            var go = new GameObject("Keyboard_K552");
            var kb = go.AddComponent<KeyboardProp>();
            kb.switchSpec = spec;
            kb.keycapMaterial = Template("Keycap_ABS", Color.white, 0, 0.45f, true);
            kb.plateMaterial = Template("Plate_Metal", new Color(0.19f, 0.19f, 0.205f), 0.7f, 0.42f);
            kb.caseMaterial = Template("Case_Plastic", new Color(0.035f, 0.035f, 0.038f), 0, 0.3f);
            kb.switchMaterial = Template("Switch_Housing", new Color(0.03f, 0.03f, 0.032f), 0, 0.55f);
            Template("Aruco_Paper", Color.white, 0, 0.12f);
            var prefab = PrefabUtility.SaveAsPrefabAsset(go, KeyboardPrefab);
            Object.DestroyImmediate(go);
            AssetDatabase.SaveAssets();
            Debug.Log("[Props] saved " + KeyboardPrefab);
            return prefab;
        }

        /// <summary>The rock pick hammer (URC 2027 1.e.viii): settings only, it builds itself on Awake. Rewritten every time.</summary>
        public static GameObject EnsureHammer()
        {
            Directory.CreateDirectory(HammerDir);
            var go = new GameObject("RockPick_KEILEOHO");
            var h = go.AddComponent<RockPickHammer>();
            h.steelMaterial = Template("Hammer_Steel", h.steelColor, 0.9f, h.steelSmoothness, false, HammerDir + "/Materials");
            h.gripMaterial = Template("Hammer_Grip", h.gripColor, 0, 0.28f, false, HammerDir + "/Materials");
            var prefab = PrefabUtility.SaveAsPrefabAsset(go, HammerPrefab);
            Object.DestroyImmediate(go);
            AssetDatabase.SaveAssets();
            Debug.Log("[Props] saved " + HammerPrefab);
            return prefab;
        }

        /// <summary>The launch-key e-paper display (URC 2027 1.d.ii: Waveshare 4.2"). Spec asset created once (never overwritten);
        /// prefab and materials rewritten. It builds itself on Awake.</summary>
        public static GameObject EnsureEPaper()
        {
            Directory.CreateDirectory(EPaperDir);
            var spec = AssetDatabase.LoadAssetAtPath<EPaperSpec>(EPaperSpecPath);
            if (spec == null)
            {
                spec = ScriptableObject.CreateInstance<EPaperSpec>();
                AssetDatabase.CreateAsset(spec, EPaperSpecPath);
                Debug.Log("[Props] created " + EPaperSpecPath);
            }
            var go = new GameObject("EPaper_Waveshare42");
            var d = go.AddComponent<EPaperDisplay>();
            d.spec = spec;
            string mats = EPaperDir + "/Materials";
            d.screenMaterial = Template("EPaper_Screen", Color.white, 0, spec.smoothness, false, mats);
            d.boardMaterial = Template("EPaper_Board", spec.boardColor, 0, 0.55f, false, mats);
            d.glassMaterial = Template("EPaper_Glass", new Color(0.32f, 0.33f, 0.34f), 0.2f, 0.85f, false, mats);
            var prefab = PrefabUtility.SaveAsPrefabAsset(go, EPaperPrefab);
            Object.DestroyImmediate(go);
            AssetDatabase.SaveAssets();
            Debug.Log("[Props] saved " + EPaperPrefab);
            return prefab;
        }

        /// <summary>The lander's tubular cam lock and its key (URC 2027 1.d.ii). Settings only, they build themselves on Awake.
        /// Rewritten every time.</summary>
        public static (GameObject lockPrefab, GameObject keyPrefab) EnsureLock()
        {
            Directory.CreateDirectory(LockDir);
            string mats = LockDir + "/Materials";
            Template("Aruco_Paper", Color.white, 0, 0.12f);
            var go = new GameObject("Lock_Tubular7Pin");
            var l = go.AddComponent<TubularLock>();
            l.bezelMaterial = Template("Lock_Bronze", new Color(0.42f, 0.3f, 0.2f), 0.8f, 0.5f, false, mats);
            l.faceMaterial = Template("Lock_Chrome", new Color(0.66f, 0.7f, 0.76f), 0.8f, 0.45f, false, mats);
            l.darkMaterial = Template("Lock_Dark", new Color(0.03f, 0.03f, 0.03f), 0.2f, 0.3f, false, mats);
            l.steelMaterial = Template("Lock_Steel", new Color(0.6f, 0.6f, 0.6f), 0.85f, 0.5f, false, mats);
            l.paperMaterial = ArucoPaper;
            var lockPrefab = PrefabUtility.SaveAsPrefabAsset(go, LockPrefab);
            Object.DestroyImmediate(go);
            go = new GameObject("Key_Tubular7Pin");
            var k = go.AddComponent<TubularKey>();
            k.metalMaterial = Template("Key_Nickel", k.metalColor, 0.85f, 0.68f, false, mats);
            k.paperMaterial = ArucoPaper;
            var keyPrefab = PrefabUtility.SaveAsPrefabAsset(go, KeyPrefab);
            Object.DestroyImmediate(go);
            AssetDatabase.SaveAssets();
            Debug.Log("[Props] saved " + LockPrefab + ", " + KeyPrefab);
            return (lockPrefab, keyPrefab);
        }

        public static Material ArucoPaper => AssetDatabase.LoadAssetAtPath<Material>($"{MatDir}/Aruco_Paper.mat");
    }
}
