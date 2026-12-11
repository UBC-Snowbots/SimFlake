using UnityEngine;

/// <summary>
/// One hotbar item an actor carries (<see cref="ActorHotbar"/>). Items are components on children of the actor, in
/// hotbar order (sibling order). To add an item: subclass this, put it on a new child of the actor prefab.
///
/// The item's model is built in code (no art assets) and held in the body's hands: <see cref="ArmTargets"/> says where
/// the hands go (the body's arms follow by IK), <see cref="PoseWorld"/> places the model in the hand. There is no separate
/// first-person model: the player sees the same body and item the rover's cameras see.
/// </summary>
public abstract class ActorItem : MonoBehaviour
{
    public string itemName = "ITEM";
    [Tooltip("Secret item (the shotgun): while any actor carries one, the Esc menu shows the secret settings (ROVER AND WORLD > DAMAGE).")]
    public bool secret;

    /// <summary>True while any actor in the world carries a secret item.</summary>
    public static bool AnySecretCarried
    {
        get
        {
            foreach (var a in Actor.All)
                if (a != null)
                    foreach (var it in a.GetComponentsInChildren<ActorItem>(true)) if (it.secret) return true;
            return false;
        }
    }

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
    /// <summary>R pressed.</summary>
    public virtual void Reload() { }
    /// <summary>Every frame while selected: which mouse buttons are held (both false while the menu is open or the
    /// actor isn't controlled). Not called while the actor is scripted (tests set the item's state directly).</summary>
    public virtual void Held(bool primary, bool secondary) { }
    /// <summary>First-person view magnification wanted by the item (1 = none; iron sights). Mouse look slows down by the same factor.</summary>
    public virtual float Zoom => 1f;
    /// <summary>First person: degrees the view tips down for the item (to watch a reload); the aim (Look) stays put.</summary>
    public virtual float ViewDip => 0f;
    /// <summary>The item draws its own aim (iron sights): no HUD crosshair.</summary>
    public virtual bool HidesCrosshair => false;

    /// <summary>Where one of the body's hands should go while the item is held. The body's own arms do it (inverse
    /// kinematics), so the player in first person and every other camera (the rover's) see the same pose.</summary>
    public struct HandTarget
    {
        public bool active;        // this hand does something for the item
        public bool ik;            // move the arm (else only close the fingers, the arm keeps its animation)
        public Vector3 position;   // wrist, world
        public Vector3 fingers;    // direction the fingers point, world
        public Vector3 thumb;      // direction the thumb points, world
        public float grip;         // 0 open .. 1 fist
        public bool hasPole;       // elbow towards 'pole' (else down, out and a little back)
        public Vector3 pole;
        public float animBlend;    // 0 = the arm goes to the target .. 1 = it keeps its animation (in-between: on the way)
    }

    /// <summary>How a thing held in the hands swings when the body runs (<see cref="AstronautController.Carried"/>): mass (kg),
    /// how far its centre of mass is ahead of the hold along it (m), its length (m) and the distance between the hands
    /// along it (m; 0 = one grip). Mass 0: it doesn't swing.</summary>
    public struct Heft { public float mass, comAhead, length, handSpan; }
    public virtual Heft HeldHeft => default;

    /// <summary>The hands stay on the item when the body runs flat out in parkour mode (a gun, a hammer: the item is placed
    /// by itself, not in the hand), instead of pumping (or swinging free at a jog) with the arms.</summary>
    public virtual bool HandsStayRunning => false;

    /// <summary>Fill in what the hands should do this frame (called after the body's animation, before
    /// <see cref="PoseWorld"/>). Default: nothing, the arms swing with the walk.</summary>
    public virtual void ArmTargets(AstronautController body, ref HandTarget right, ref HandTarget left) { }

    /// <summary>Place the item in the world (it is held by the body's hand: use <see cref="AstronautController.HandFrame"/>).</summary>
    public abstract void PoseWorld(AstronautController body);

    protected GameObject worldModel;
    /// <summary>The suit material items copy when they have no owner (another player's astronaut shown here: multiplayer).</summary>
    public static Material PuppetTemplate;
    /// <summary>The model in the hand (null before it is built).</summary>
    public GameObject WorldModel => worldModel;

    /// <summary>What other players need to draw this item as it is (multiplayer: sent with every pose snapshot while it
    /// is in hand; setting it on another machine's copy shows that). The model's pose is sent separately. Default: nothing.</summary>
    public virtual int NetState { get => 0; set { } }

    internal void SetSelected(bool s)
    {
        Selected = s;
        if (worldModel != null) worldModel.SetActive(s);
        OnSelectedChanged(s);
    }
    protected virtual void OnSelectedChanged(bool s) { }

    protected Material Mat(Color c, float smooth = 0.3f, float metal = 0f)
    {
        var template = Owner != null && Owner.suitLight != null ? Owner.suitLight : PuppetTemplate;
        var m = new Material(template != null ? template : new Material(Shader.Find("Standard")));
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
