using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;

/// <summary>
/// Run-time level of detail for the many small static renderers the scenes have none for (for now the URC boulders).
/// Each boulder gets a one-LOD LODGroup, so it is culled once it is smaller than <see cref="CullScreenSize"/> of the
/// screen height. Only drawing is affected: colliders (and so lidar) are untouched. Sensor cameras obey LODGroups too,
/// which is fine at the default 0.4 %.
/// </summary>
public static class RenderDetail
{
    /// <summary>Fraction of the screen height below which a renderer is culled; 0 = never cull. Call <see cref="Apply"/> after changing it.</summary>
    public static float CullScreenSize = 0.004f;

    const string BouldersName = "Boulders (from the aerial photo)";
    static readonly List<LODGroup> groups = new List<LODGroup>();
    static bool hooked;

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
        foreach (var g in groups) Set(g);
    }

    static void Scan()
    {
        if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null) return;
        groups.RemoveAll(g => g == null);
        int added = AddMissing();
        if (added > 0) Debug.Log($"[RenderDetail] {added} boulders, cull below {CullScreenSize * 100f:0.###}% of screen");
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

    static void Set(LODGroup g)
    {
        var lods = g.GetLODs();
        if (lods.Length == 0) return;
        lods[0].screenRelativeTransitionHeight = Mathf.Max(0f, CullScreenSize);
        g.SetLODs(lods);
    }
}
