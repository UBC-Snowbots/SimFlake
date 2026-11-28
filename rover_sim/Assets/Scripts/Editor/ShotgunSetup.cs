using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// The astronaut's shotgun and the damage effects' materials:
    ///   - import settings for ThirdParty/OpenGameArt/DoubleBarrelShotgun (CC0; maps made by tools/shotgun/prepare_shotgun.py);
    ///   - materials Actors/Items/Shotgun_Wood + Shotgun_Steel (Standard: albedo, metallic + smoothness, occlusion), one per OBJ material;
    ///   - prefab Resources/Actors/Shotgun.prefab: origin = where the right hand grips the wrist of the stock, +z = out of
    ///     the muzzle, children Muzzle (between the barrels' ends) and Forend (left hand), 0.66 m long;
    ///   - Resources/Effects/ParticleAdditive + ParticleAlpha (legacy particle shaders, kept in player builds by Resources);
    ///   - a ShotgunItem in the astronaut prefab's Items (third hotbar slot) if it has none.
    /// Menu: SimFlake > Actors > Set Up Shotgun. Headless: -executeMethod SimFlake.EditorTools.ShotgunSetup.SetUpFromCommandLine
    /// (AstronautSetup adds the item too when it rebuilds the astronaut.)
    /// </summary>
    public static class ShotgunSetup
    {
        const string Dir = "Assets/ThirdParty/OpenGameArt/DoubleBarrelShotgun";
        const string ModelPath = Dir + "/doubleBarrel.obj";
        const string MatDir = "Assets/Actors/Items";
        const string PrefabPath = "Assets/Resources/Actors/Shotgun.prefab";
        const string AstronautPrefab = "Assets/Resources/Actors/Astronaut.prefab";
        const string FxDir = "Assets/Resources/Effects";
        const float Length = 0.66f;

        // Points on the gun in the OBJ file's coordinates (x = towards the muzzle, y = up): measured from the mesh.
        static readonly Vector3 ObjGrip = new Vector3(-1.62f, -0.19f, -0.11f);     // wrist of the stock, behind the trigger guard
        static readonly Vector3 ObjForend = new Vector3(0.85f, -0.10f, -0.11f);    // under the barrels, on the wooden forend
        static readonly Vector3 ObjMuzzle = new Vector3(1.84f, 0.19f, -0.11f);     // between the two muzzles
        const float ObjMinX = -2.6944f, ObjMaxX = 1.8338f;

        [MenuItem("SimFlake/Actors/Set Up Shotgun (model, prefab, astronaut item)", priority = 271)]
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
            if (!File.Exists(ModelPath)) { Debug.LogError($"[ShotgunSetup] {ModelPath} missing (tools/shotgun/prepare_shotgun.py)"); return false; }
            EffectMaterials();
            Import();
            var wood = MakeMaterial("Shotgun_Wood");
            var steel = MakeMaterial("Shotgun_Steel");
            Remap(wood, steel);
            var prefab = Prefab(wood, steel);
            AddToAstronaut(AstronautPrefab);
            AssetDatabase.SaveAssets();
            Debug.Log($"[ShotgunSetup] done: {PrefabPath}");
            return prefab != null;
        }

        static void EffectMaterials()
        {
            Directory.CreateDirectory(FxDir);
            foreach (var (name, shader) in new[] { ("ParticleAdditive", "Legacy Shaders/Particles/Additive"), ("ParticleAlpha", "Legacy Shaders/Particles/Alpha Blended") })
            {
                string p = $"{FxDir}/{name}.mat";
                if (AssetDatabase.LoadAssetAtPath<Material>(p) != null) continue;
                var m = new Material(Shader.Find(shader));
                if (m.HasProperty("_TintColor")) m.SetColor("_TintColor", new Color(0.5f, 0.5f, 0.5f, 0.5f));
                AssetDatabase.CreateAsset(m, p);
            }
        }

        static void Import()
        {
            var mi = (ModelImporter)AssetImporter.GetAtPath(ModelPath);
            bool dirty = false;
            if (mi.materialImportMode != ModelImporterMaterialImportMode.ImportStandard) { mi.materialImportMode = ModelImporterMaterialImportMode.ImportStandard; dirty = true; }
            if (mi.materialLocation != ModelImporterMaterialLocation.InPrefab) { mi.materialLocation = ModelImporterMaterialLocation.InPrefab; dirty = true; }
            if (mi.importAnimation) { mi.importAnimation = false; dirty = true; }
            if (mi.addCollider) { mi.addCollider = false; dirty = true; }
            if (dirty) mi.SaveAndReimport();
            foreach (var (tex, srgb) in new[] { ("Shotgun_Wood_Albedo", true), ("Shotgun_Wood_MetallicSmoothness", false), ("Shotgun_Steel_Albedo", true),
                                                ("Shotgun_Steel_MetallicSmoothness", false), ("Shotgun_Occlusion", false) })
            {
                var ti = (TextureImporter)AssetImporter.GetAtPath($"{Dir}/{tex}.png");
                if (ti == null) continue;
                if (ti.sRGBTexture != srgb || ti.maxTextureSize != 2048)
                {
                    ti.sRGBTexture = srgb; ti.maxTextureSize = 2048;
                    ti.SaveAndReimport();
                }
            }
        }

        // One per OBJ material ("Wood", "_Metal"): their UV islands overlap, so each has its own maps.
        static Material MakeMaterial(string name)
        {
            Directory.CreateDirectory(MatDir);
            string path = $"{MatDir}/{name}.mat";
            var m = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (m == null) { m = new Material(Shader.Find("Standard")); AssetDatabase.CreateAsset(m, path); }
            m.SetTexture("_MainTex", AssetDatabase.LoadAssetAtPath<Texture2D>($"{Dir}/{name}_Albedo.png"));
            m.SetTexture("_MetallicGlossMap", AssetDatabase.LoadAssetAtPath<Texture2D>($"{Dir}/{name}_MetallicSmoothness.png"));
            m.EnableKeyword("_METALLICGLOSSMAP");
            m.SetFloat("_GlossMapScale", 1f);
            m.SetFloat("_SmoothnessTextureChannel", 0);   // metallic alpha
            m.SetTexture("_OcclusionMap", AssetDatabase.LoadAssetAtPath<Texture2D>($"{Dir}/Shotgun_Occlusion.png"));
            m.SetFloat("_OcclusionStrength", 1f);
            m.color = Color.white;
            EditorUtility.SetDirty(m);
            return m;
        }

        static void Remap(Material wood, Material steel)
        {
            var mi = (ModelImporter)AssetImporter.GetAtPath(ModelPath);
            var ids = mi.GetExternalObjectMap();
            bool dirty = false;
            foreach (var (src, m) in new[] { ("Wood", wood), ("_Metal", steel) })
            {
                var id = new AssetImporter.SourceAssetIdentifier(typeof(Material), src);
                if (ids.TryGetValue(id, out var cur) && cur == m) continue;
                mi.AddRemap(id, m); dirty = true;
            }
            if (dirty) mi.SaveAndReimport();
        }

        static GameObject Prefab(Material wood, Material steel)
        {
            var src = AssetDatabase.LoadAssetAtPath<GameObject>(ModelPath);
            var root = new GameObject("Shotgun");
            try
            {
                var model = (GameObject)PrefabUtility.InstantiatePrefab(src);
                PrefabUtility.UnpackPrefabInstance(model, PrefabUnpackMode.Completely, InteractionMode.AutomatedAction);
                model.name = "Model";
                model.transform.SetParent(root.transform, false);
                foreach (var r in model.GetComponentsInChildren<Renderer>())
                {
                    var names = r.sharedMaterials.Select(x => x != null ? x.name : "?").ToArray();
                    r.sharedMaterials = names.Select(n => n.Contains("Wood") ? wood : steel).ToArray();
                    Debug.Log($"[ShotgunSetup] {r.name}: {string.Join(", ", names)} -> {string.Join(", ", r.sharedMaterials.Select(x => x.name))}");
                }
                foreach (var c in model.GetComponentsInChildren<Collider>()) UnityEngine.Object.DestroyImmediate(c);

                // Unity's OBJ import may mirror x; find out from the bounds, then put the muzzle on +z
                var b = new Bounds(); bool first = true;
                foreach (var mf in model.GetComponentsInChildren<MeshFilter>())
                    foreach (var v in mf.sharedMesh.vertices)
                    {
                        var p = model.transform.InverseTransformPoint(mf.transform.TransformPoint(v));
                        if (first) { b = new Bounds(p, Vector3.zero); first = false; } else b.Encapsulate(p);
                    }
                bool mirrored = Mathf.Abs(b.min.x + ObjMaxX) < 0.02f;
                if (!mirrored && Mathf.Abs(b.min.x - ObjMinX) > 0.02f) Debug.LogWarning($"[ShotgunSetup] unexpected model bounds {b.min:F3} .. {b.max:F3}");
                Vector3 ToMesh(Vector3 o) => mirrored ? new Vector3(-o.x, o.y, o.z) : o;
                float s = Length / (ObjMaxX - ObjMinX);
                var rot = Quaternion.Euler(0, mirrored ? 90 : -90, 0);   // muzzle (mesh -x or +x) -> +z
                Vector3 grip = rot * (ToMesh(ObjGrip) * s);
                model.transform.localRotation = rot;
                model.transform.localScale = Vector3.one * s;
                model.transform.localPosition = -grip;
                Child(root, "Muzzle", rot * (ToMesh(ObjMuzzle) * s) - grip);
                Child(root, "Forend", rot * (ToMesh(ObjForend) * s) - grip);
                Debug.Log($"[ShotgunSetup] OBJ x mirrored on import: {mirrored}; scale {s:F4}; muzzle {root.transform.Find("Muzzle").localPosition:F3}, forend {root.transform.Find("Forend").localPosition:F3}");
                Directory.CreateDirectory(Path.GetDirectoryName(PrefabPath));
                return PrefabUtility.SaveAsPrefabAsset(root, PrefabPath);
            }
            finally { UnityEngine.Object.DestroyImmediate(root); }
        }

        static void Child(GameObject root, string name, Vector3 p)
        {
            var t = new GameObject(name).transform;
            t.SetParent(root.transform, false);
            t.localPosition = p;
        }

        /// <summary>Put a ShotgunItem under the actor's Items (after the others) unless there is one.</summary>
        public static void AddToAstronaut(string prefabPath)
        {
            var root = PrefabUtility.LoadPrefabContents(prefabPath);
            try
            {
                var existing = root.GetComponentInChildren<ShotgunItem>(true);
                if (existing != null)
                {
                    if (existing.secret) return;
                    existing.secret = true;
                    PrefabUtility.SaveAsPrefabAsset(root, prefabPath);
                    Debug.Log("[ShotgunSetup] marked the shotgun secret in " + prefabPath);
                    return;
                }
                var items = root.transform.Find("Items");
                if (items == null) { Debug.LogError("[ShotgunSetup] astronaut prefab has no Items"); return; }
                AddItem(items);
                PrefabUtility.SaveAsPrefabAsset(root, prefabPath);
                Debug.Log("[ShotgunSetup] added the shotgun to " + prefabPath);
            }
            finally { PrefabUtility.UnloadPrefabContents(root); }
        }

        public static ShotgunItem AddItem(Transform items)
        {
            var gun = new GameObject("Shotgun").AddComponent<ShotgunItem>();
            gun.transform.SetParent(items, false);
            gun.itemName = "SHOTGUN";
            gun.secret = true;
            return gun;
        }
    }
}
