using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;

/// <summary>
/// Run-time level of detail for the many small static renderers the scenes have none for (for now the URC boulders).
/// Each boulder gets a one-LOD LODGroup, so it is culled once it is smaller than <see cref="CullScreenSize"/> of the
/// screen height. Only drawing is affected: colliders (and so lidar) are untouched. Sensor cameras obey LODGroups too,
/// which is fine at the default 0.4 %.
/// Terrain trees (the URC shrubs) get the same in the player only: each LOD-less tree prototype prefab is swapped for a
/// hidden run-time copy with a one-LOD LODGroup at <see cref="ShrubCullScreenSize"/>. The copy keeps the prefab's
/// colliders, so the TerrainCollider (and lidar) still see the shrubs. In the editor this is skipped so the TerrainData
/// assets on disk are never modified.
/// </summary>
public static class RenderDetail
{
    /// <summary>Fraction of the screen height below which a renderer is culled; 0 = never cull. Call <see cref="Apply"/> after changing it.</summary>
    public static float CullScreenSize = 0.004f;

    /// <summary>Same for terrain trees (shrubs); 0 = never cull. Call <see cref="Apply"/> after changing it.</summary>
    public static float ShrubCullScreenSize = 0.01f;

    const string BouldersName = "Boulders (from the aerial photo)";
    static readonly List<LODGroup> groups = new List<LODGroup>();
    static bool hooked;

    // shrubs: original prototype prefab -> run-time copy with a LODGroup (shared by all terrains using that prefab)
    static readonly Dictionary<GameObject, LODGroup> shrubClones = new Dictionary<GameObject, LODGroup>();
    static readonly List<Terrain> shrubTerrains = new List<Terrain>();
    static GameObject shrubHolder;
    static bool editorSkipLogged;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (!hooked) { SceneManager.sceneLoaded += (s, m) => Scan(); hooked = true; }
        Scan();
    }

    /// <summary>Picks up boulders not handled yet and applies the current <see cref="CullScreenSize"/> to all groups.</summary>
    public static void Apply()
    {
        if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null) return;
        groups.RemoveAll(g => g == null);
        AddMissing();
        foreach (var g in groups) Set(g, CullScreenSize);
        AddMissingShrubs();
        foreach (var g in shrubClones.Values) if (g != null) Set(g, ShrubCullScreenSize);
        foreach (var t in shrubTerrains) if (t != null && t.terrainData != null) t.terrainData.RefreshPrototypes();
    }

    static void Scan()
    {
        if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null) return;
        groups.RemoveAll(g => g == null);
        int added = AddMissing();
        if (added > 0) Debug.Log($"[RenderDetail] {added} boulders, cull below {CullScreenSize * 100f:0.###}% of screen");
        int shrubs = AddMissingShrubs();
        if (shrubs > 0) Debug.Log($"[RenderDetail] {shrubs} terrains' tree prototypes ({shrubClones.Count} prefabs) given LODGroups, cull below {ShrubCullScreenSize * 100f:0.###}% of screen");
    }

    static int AddMissing()
    {
        var root = GameObject.Find(BouldersName);
        if (root == null) return 0;
        int added = 0;
        foreach (Transform child in root.transform)
        {
            if (child.GetComponentInChildren<LODGroup>(true) != null) continue;
            var rs = child.GetComponentsInChildren<Renderer>(true);
            if (rs.Length == 0) continue;
            var g = child.gameObject.AddComponent<LODGroup>();
            g.fadeMode = LODFadeMode.None;
            g.animateCrossFading = false;
            g.SetLODs(new[] { new LOD(Mathf.Max(0f, CullScreenSize), rs) });
            g.RecalculateBounds();
            groups.Add(g);
            added++;
        }
        return added;
    }

    static void Set(LODGroup g, float height)
    {
        var lods = g.GetLODs();
        if (lods.Length == 0) return;
        lods[0].screenRelativeTransitionHeight = Mathf.Max(0f, height);
        g.SetLODs(lods);
    }

    /// <summary>Swaps LOD-less tree prototypes of active terrains for LODGroup copies. Returns the number of terrains changed.</summary>
    static int AddMissingShrubs()
    {
        shrubTerrains.RemoveAll(t => t == null);
        int changed = 0;
        foreach (var t in Terrain.activeTerrains)
        {
            var td = t != null ? t.terrainData : null;
            if (td == null || shrubTerrains.Contains(t)) continue;
            var protos = td.treePrototypes;
            bool any = false;
            foreach (var p in protos) if (p.prefab != null && p.prefab.GetComponent<LODGroup>() == null) { any = true; break; }
            if (!any) continue;
            if (Application.isEditor)
            {
                // the TerrainData is the asset on disk here: changing its prototypes would modify (and could save) it
                if (!editorSkipLogged) Debug.Log("[RenderDetail] shrub LODGroups skipped in the editor (player builds only)");
                editorSkipLogged = true;
                return 0;
            }
            var np = new TreePrototype[protos.Length];
            for (int i = 0; i < protos.Length; i++)
            {
                var p = protos[i];
                var prefab = p.prefab;
                if (prefab != null && prefab.GetComponent<LODGroup>() == null) prefab = ShrubClone(prefab).gameObject;
                np[i] = new TreePrototype { prefab = prefab, bendFactor = p.bendFactor, navMeshLod = p.navMeshLod };
            }
            td.treePrototypes = np;
            td.RefreshPrototypes();
            shrubTerrains.Add(t);
            changed++;
        }
        return changed;
    }

    static LODGroup ShrubClone(GameObject prefab)
    {
        if (shrubClones.TryGetValue(prefab, out var g) && g != null) return g;
        if (shrubHolder == null)
        {
            // inactive parent: the copies never run Awake, render or collide as scene objects; Terrain only reads them
            shrubHolder = new GameObject("[RenderDetail shrub prototypes]") { hideFlags = HideFlags.DontSave };
            shrubHolder.SetActive(false);
            Object.DontDestroyOnLoad(shrubHolder);
        }
        var clone = Object.Instantiate(prefab, shrubHolder.transform, false);
        clone.name = prefab.name;
        clone.hideFlags = HideFlags.DontSave;
        g = clone.AddComponent<LODGroup>();
        g.fadeMode = LODFadeMode.None;
        g.animateCrossFading = false;
        g.SetLODs(new[] { new LOD(Mathf.Max(0f, ShrubCullScreenSize), clone.GetComponentsInChildren<Renderer>(true)) });
        // RecalculateBounds needs active renderers, so size the group from the meshes in the clone's local space
        var root = clone.transform.worldToLocalMatrix;
        bool has = false;
        var b = new Bounds();
        foreach (var mf in clone.GetComponentsInChildren<MeshFilter>(true))
        {
            if (mf.sharedMesh == null) continue;
            var mb = mf.sharedMesh.bounds;
            var m = root * mf.transform.localToWorldMatrix;
            for (int c = 0; c < 8; c++)
            {
                var v = m.MultiplyPoint3x4(mb.center + Vector3.Scale(mb.extents, new Vector3((c & 1) == 0 ? -1 : 1, (c & 2) == 0 ? -1 : 1, (c & 4) == 0 ? -1 : 1)));
                if (has) b.Encapsulate(v); else { b = new Bounds(v, Vector3.zero); has = true; }
            }
        }
        if (has)
        {
            g.localReferencePoint = b.center;
            g.size = Mathf.Max(b.size.x, Mathf.Max(b.size.y, b.size.z));
        }
        shrubClones[prefab] = g;
        return g;
    }
}
