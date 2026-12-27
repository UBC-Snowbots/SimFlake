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
        public bool hasDigits;     // each finger by itself instead of 'grip':
        public Vector4 digits;     // index, middle, ring, little finger, 0 straight .. 1 closed
        public float thumbCurl;
        public Vector3 thumbTip;   // the thumb's tip goes here (a button), for the hand at 'position'
        public float thumbWeight;  // 0 = the thumb just curls .. 1 = its tip is there
        public int phase;          // a new number: the hand travels smoothly to the target (else it is exactly there every frame)
        public float blendTime;    // how long that takes, s (0 = by distance)
    }

    // ---------------------------------------------------------------- where it lives when it isn't in the hand (AstronautHands.cs)

    /// <summary>The item works out its own place in the world (from the eye) instead of being put into the hand where the hand is:
    /// while the hand is on its way (drawing it) it is moved along with the hand.</summary>
    public virtual bool PlacesItself => HandsStayRunning;
    /// <summary>Where it is worn on the body while it isn't in hand (world pose now): the hand takes it from there and puts it back. Default:
    /// long guns across the back, butt up behind the right shoulder; short ones on the right hip, muzzle down.</summary>
    public virtual void StowPlace(AstronautController body, out Vector3 pos, out Quaternion rot)
    {
        if (HeldHeft.length > 0.35f) body.OnBody(false, new Vector3(0.12f, 0.2f, -0.15f), Quaternion.LookRotation(new Vector3(-0.42f, -0.9f, 0.05f), Vector3.back), out pos, out rot);
        else body.OnBody(true, new Vector3(0.2f, 0.06f, 0.0f), Quaternion.LookRotation(new Vector3(0, -1f, -0.12f), Vector3.forward), out pos, out rot);
    }
    /// <summary>How the hand takes it at its place: grip point, finger and thumb direction in the item's own frame. False = as it is held in use.</summary>
    public virtual bool TakeHold(out Vector3 grip, out Vector3 fingers, out Vector3 thumb) { grip = fingers = thumb = Vector3.zero; return false; }
    /// <summary>Being put down in the world: where (the hand takes it there, then <see cref="OnStowed"/>).</summary>
    public virtual bool PutDownAt(out Vector3 pos, out Quaternion rot) { pos = Vector3.zero; rot = Quaternion.identity; return false; }
    /// <summary>The hand has let go of it at its place.</summary>
    public virtual void OnStowed() { }
    /// <summary>How closed the hand is round it.</summary>
    public virtual float HoldGrip => 0.9f;
    /// <summary>Seconds from its place on the body up to its hold; how much longer than usual putting it away takes.</summary>
    public virtual float DrawTime => 0.3f;
    public virtual float StowSlowness => 1f;
    /// <summary>A thing too big to turn any way round: how it is turned (world) between its place on the body (k = 0) and its hold (1). The hand keeps
    /// hold of it, it turns in the fist. False = the shortest way, in the hand.</summary>
    public virtual bool StowTurn(AstronautController body, float k, out Quaternion turn) { turn = Quaternion.identity; return false; }
    /// <summary>It can be seen on the body when it isn't in the hand (else it is inside something: a pocket).</summary>
    public virtual bool WornVisible => true;
    /// <summary>What using it does to the body (leaning, shoulders, head).</summary>
    public virtual void Body(AstronautController body, ref AstronautController.Bearing b) { }

    Vector3 wornOff; Quaternion wornTurn = Quaternion.identity; float wornAge = 1f;
    const float WornSettle = 0.16f;
    /// <summary>The hand let go of it here: it settles into its place from there.</summary>
    internal void WornFrom(Vector3 p, Quaternion r)
    {
        if (Owner == null || PutDownAt(out _, out _)) return;
        StowPlace(Owner, out var sp, out var sr);
        Quaternion i = Quaternion.Inverse(sr);
        wornOff = i * (p - sp); wornTurn = i * r; wornAge = 0;
    }
    /// <summary>Its pose on the body now; false = not to be seen.</summary>
    internal bool Worn(AstronautController body, float dt, out Vector3 p, out Quaternion r)
    {
        StowPlace(body, out p, out r);
        if (wornAge < WornSettle)
        {
            wornAge += dt;
            float k = 1f - AstronautController.MinJerk(wornAge / WornSettle);
            p += r * (wornOff * k); r *= Quaternion.Slerp(Quaternion.identity, wornTurn, k);
            return true;
        }
        return WornVisible;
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
        // an astronaut's hands take it out and put it away (AstronautHands.cs shows and hides it); another player's copy just appears
        if (worldModel != null && Owner == null) worldModel.SetActive(s);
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
