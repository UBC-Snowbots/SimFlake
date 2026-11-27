using UnityEngine;

/// <summary>
/// One hotbar item an actor carries (<see cref="ActorHotbar"/>). Items are components on children of the actor, in
/// hotbar order (sibling order). To add an item: subclass this, put it on a new child of the actor prefab.
///
/// An item has two looks, both built in code so items need no art assets:
///   world model   what other cameras (the rover's) see: placed every frame relative to the body (<see cref="PoseWorld"/>)
///   view model    what the player sees in first person, held by the procedural hands (<see cref="BuildViewModel"/>)
/// </summary>
public abstract class ActorItem : MonoBehaviour
{
    public string itemName = "ITEM";

    /// <summary>The actor carrying it (set by the hotbar).</summary>
    public AstronautController Owner { get; internal set; }
    public bool Selected { get; private set; }

    /// <summary>16:9-free square icon for the hotbar slot (made once, in code).</summary>
    public abstract Texture2D Icon { get; }
    /// <summary>One line under the hotbar: state + what the mouse buttons do.</summary>
    public abstract string Status { get; }

    /// <summary>Left mouse button pressed.</summary>
    public virtual void Primary() { }
    /// <summary>Right mouse button pressed.</summary>
    public virtual void Secondary() { }

    /// <summary>True while the item wants both arms up in front of the chest (a raised sign).</summary>
    public virtual bool RaisedInFront => false;
    /// <summary>World position + rotation of the item, given the body. Called after the animation each frame.</summary>
    public abstract void PoseWorld(AstronautController body, Transform rightHand, Transform leftHand);
    /// <summary>Build the first-person model under <paramref name="grip"/> (the right glove's grip point).</summary>
    public abstract GameObject BuildViewModel(Transform grip);
    /// <summary>Where the first-person right hand should be (camera space) and how far its fingers close (0..1).</summary>
    public virtual void ViewPose(out Vector3 rightHand, out Vector3 leftHand, out float grip, out bool leftHolds)
    {
        rightHand = new Vector3(0.22f, -0.24f, 0.45f); leftHand = new Vector3(-0.25f, -0.27f, 0.45f); grip = 0.9f; leftHolds = false;
    }

    protected GameObject worldModel;

    Renderer[] worldRenderers;
    /// <summary>Show / hide the world model for the camera about to render (the first-person view uses the view model).</summary>
    public void SetWorldVisible(bool v)
    {
        if (worldModel == null) return;
        if (worldRenderers == null) worldRenderers = worldModel.GetComponentsInChildren<Renderer>(true);
        foreach (var r in worldRenderers) if (r != null) r.forceRenderingOff = !v;
    }

    internal void SetSelected(bool s)
    {
        Selected = s;
        if (worldModel != null) worldModel.SetActive(s);
        OnSelectedChanged(s);
    }
    protected virtual void OnSelectedChanged(bool s) { }

    protected Material Mat(Color c, float smooth = 0.3f, float metal = 0f)
    {
        var m = new Material(Owner != null && Owner.suitLight != null ? Owner.suitLight : new Material(Shader.Find("Standard")));
        m.color = c; m.SetFloat("_Glossiness", smooth); m.SetFloat("_Metallic", metal);
        m.mainTexture = null;
        return m;
    }

    /// <summary>A primitive without a collider (items never push the world around).</summary>
    protected static GameObject Box(Transform parent, string name, Vector3 pos, Vector3 size, Material m, PrimitiveType type = PrimitiveType.Cube)
    {
        var g = GameObject.CreatePrimitive(type);
        g.name = name;
        Destroy(g.GetComponent<Collider>());
        g.transform.SetParent(parent, false);
        g.transform.localPosition = pos;
        g.transform.localScale = size;
        g.GetComponent<Renderer>().sharedMaterial = m;
        return g;
    }

    /// <summary>Small icon texture filled by a function of (u, v) in 0..1.</summary>
    protected static Texture2D MakeIcon(System.Func<float, float, Color> f, int n = 48)
    {
        var t = new Texture2D(n, n, TextureFormat.RGBA32, false) { filterMode = FilterMode.Point, hideFlags = HideFlags.HideAndDontSave };
        var px = new Color[n * n];
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++) px[y * n + x] = f((x + 0.5f) / n, (y + 0.5f) / n);
        t.SetPixels(px); t.Apply();
        return t;
    }
}
