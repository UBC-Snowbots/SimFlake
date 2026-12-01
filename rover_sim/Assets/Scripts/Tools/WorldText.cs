using UnityEngine;

/// <summary>
/// The material for TextMesh labels in the world (builders' labels and placards, number plates): Resources/WorldText.mat with
/// the SimFlake/WorldText shader, which is depth-tested and lit. Don't use <c>font.material</c> (GUI/Text Shader): it ignores
/// depth, so labels drew through walls and props in camera images. Builders call this at edit time (it creates or updates the
/// asset); run-time code gets the same asset. One font for now: the built-in LegacyRuntime.ttf.
/// </summary>
public static class WorldText
{
    public const string ResourceName = "WorldText";
    static Material cached;

    public static Material Material(Font font)
    {
#if UNITY_EDITOR
        if (!Application.isPlaying) return EditorAsset(font);
#endif
        if (cached == null) cached = Resources.Load<Material>(ResourceName);
        if (cached == null) return font.material;
        var tex = font.material.mainTexture;
        if (cached.mainTexture != tex) cached.mainTexture = tex;
        return cached;
    }

    /// <summary>Scenes built before this fix store the font's own material on their labels: swap it on load (once per scene, no rebuild
    /// needed). Only TextMeshes still on GUI/Text Shader are touched.</summary>
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        UnityEngine.SceneManagement.SceneManager.sceneLoaded += (s, m) => FixLabels();
        FixLabels();
    }

    public static int FixLabels()
    {
        int n = 0;
        foreach (var tm in Object.FindObjectsOfType<TextMesh>(true))
        {
            var r = tm.GetComponent<MeshRenderer>();
            if (r == null || tm.font == null || r.sharedMaterial == null || r.sharedMaterial.shader.name != "GUI/Text Shader") continue;
            var m = Material(tm.font);
            if (m == tm.font.material) return n;   // no WorldText material in this build
            r.sharedMaterial = m;
            n++;
        }
        if (n > 0) Debug.Log($"[WorldText] {n} labels moved to the depth-tested material (scene built before the fix)");
        return n;
    }

#if UNITY_EDITOR
    static Material EditorAsset(Font font)
    {
        const string path = "Assets/Resources/" + ResourceName + ".mat";
        var m = UnityEditor.AssetDatabase.LoadAssetAtPath<Material>(path);
        if (m == null)
        {
            var shader = Shader.Find("SimFlake/WorldText");
            if (shader == null) { Debug.LogWarning("[WorldText] shader SimFlake/WorldText missing; using the font's own material"); return font.material; }
            m = new Material(shader) { name = ResourceName };
            UnityEditor.AssetDatabase.CreateAsset(m, path);
        }
        var tex = font.material.mainTexture;
        if (m.mainTexture != tex) { m.mainTexture = tex; UnityEditor.EditorUtility.SetDirty(m); }
        return m;
    }
#endif
}
