using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

/// <summary>
/// What an actor looks like: one head, body, legs and feet from any outfit of <see cref="CharacterParts"/>, plus cheap
/// home-made accessories built from primitives (a fishbowl helmet, a cardboard box life-support pack held on with duct
/// tape, the suit camera taped to wherever it is mounted). Everything is rebuilt by <see cref="Apply"/>, so a character
/// creator only has to change the fields and call it.
/// The skeleton (and Animator) is the actor's own model; the parts are skinned onto its bones by name. Each body type
/// (Masculine = the men's pack, Feminine = the women's pack) has its own skeleton (<see cref="CharacterParts.Rig"/>): when <see cref="bodyType"/> changes, Apply
/// swaps the model for that type's (same name, place and layer) and <see cref="Changed"/> tells the controller,
/// footprints and preview to pick up the new bones, Animator and clips.
/// </summary>
[DefaultExecutionOrder(-10)]   // before AstronautController collects the renderers
public class CharacterLook : MonoBehaviour
{
    public CharacterParts library;
    [Tooltip("The skeleton the parts are skinned onto (the actor's model)")]
    public Transform skeleton;

    [Tooltip("Masculine / Feminine: which pack's skeleton and parts (they don't mix, see CharacterParts)")]
    public string bodyType = CharacterParts.DefaultBodyType;
    [Header("Parts (outfit names of that body type, see CharacterParts)")]
    public string head = "Casual";
    public string body = "Worker";
    public string legs = "Casual";
    public string feet = "Worker";
    public string extra = "";

    [Header("Home-made accessories")]
    public bool fishbowlHelmet = true;
    public bool boxBackpack = true;
    public bool tapedCamera = true;
    public Material glass, cardboard, tape, gadget;

    [Header("Colours (alpha 0 = the pack's own colour)")]
    [Tooltip("Replaces the pack's Skin / Skin_Darker colour")]
    public Color skinTone = Clear;
    [Tooltip("Replaces the colour of hair, eyebrows and moustache")]
    public Color hairColour = Clear;
    [Tooltip("Multiplies every other colour of that part (white = unchanged)")]
    public Color bodyTint = Clear, legsTint = Clear, feetTint = Clear;

    [Tooltip("Load the look saved by the character creator (Esc > CHARACTER) on Awake")]
    public bool useSavedLook = true;
    /// <summary>Suit camera the taped camera goes on when there is no AstronautController (the creator's preview).</summary>
    [NonSerialized] public Transform suitCameraOverride;

    /// <summary>The look was rebuilt (renderers and the first-person hands' materials change).</summary>
    public event Action Changed;

    /// <summary>Materials for first-person hands: the body's forearm (sleeve) and hand.</summary>
    public Material SleeveMaterial { get; private set; }
    public Material HandMaterial { get; private set; }

    /// <summary>What sits right around the eyes (head, helmet, hose, the shoulder straps): first person leaves these out
    /// of the player's own view (they would fill the screen); every other camera sees them.</summary>
    public readonly List<GameObject> HeadObjects = new List<GameObject>();

    /// <summary>The current skeleton's rig (clips), or null if the library has none for it.</summary>
    public CharacterParts.Rig Rig => library != null ? library.GetRig(skeletonBodyType) : null;

    [SerializeField, HideInInspector] List<GameObject> built = new List<GameObject>();
    [Tooltip("Body type of the model in 'skeleton' (set by AstronautSetup and by a swap)")]
    [SerializeField, HideInInspector] string skeletonBodyType = CharacterParts.DefaultBodyType;
    Dictionary<string, Transform> bones;

    static readonly Color Clear = new Color(0, 0, 0, 0);

    void Awake()
    {
        if (useSavedLook) { var d = LoadSaved(); if (d != null) Set(d, false); }
        Apply();
    }

    // ------------------------------------------------------------------ saving (character creator)

    /// <summary>Everything the character creator sets, as saved to <see cref="SavePath"/>.</summary>
    [Serializable]
    public class Data
    {
        public string bodyType = CharacterParts.DefaultBodyType;
        public string head = "Casual", body = "Worker", legs = "Casual", feet = "Worker", extra = "";
        public bool fishbowlHelmet = true, boxBackpack = true, tapedCamera = true;
        public Color skinTone = Clear, hairColour = Clear, bodyTint = Clear, legsTint = Clear, feetTint = Clear;
        public Data Copy() => (Data)MemberwiseClone();
    }

    public Data Get() => new Data
    {
        bodyType = bodyType, head = head, body = body, legs = legs, feet = feet, extra = extra,
        fishbowlHelmet = fishbowlHelmet, boxBackpack = boxBackpack, tapedCamera = tapedCamera,
        skinTone = skinTone, hairColour = hairColour, bodyTint = bodyTint, legsTint = legsTint, feetTint = feetTint,
    };

    public void Set(Data d, bool apply = true)
    {
        bodyType = string.IsNullOrEmpty(d.bodyType) ? CharacterParts.DefaultBodyType : d.bodyType;
        head = d.head; body = d.body; legs = d.legs; feet = d.feet; extra = d.extra ?? "";
        fishbowlHelmet = d.fishbowlHelmet; boxBackpack = d.boxBackpack; tapedCamera = d.tapedCamera;
        skinTone = d.skinTone; hairColour = d.hairColour; bodyTint = d.bodyTint; legsTint = d.legsTint; feetTint = d.feetTint;
        if (apply) Apply();
    }

    /// <summary>~/.config/unity3d/DefaultCompany/rover_sim/character.json on Linux (players and the editor share it);
    /// <c>--character-save &lt;file&gt;</c> uses another file (tests).</summary>
    public static string SavePath
    {
        get
        {
            if (savePath != null) return savePath;
            var a = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(a, "--character-save");
            return savePath = i >= 0 && i + 1 < a.Length ? a[i + 1] : System.IO.Path.Combine(Application.persistentDataPath, "character.json");
        }
        set => savePath = value;
    }
    static string savePath;

    /// <summary>Test runs that render the default look don't read the user's save (unless given one: --character-save).</summary>
    static bool IgnoreSave
    {
        get
        {
            var a = Environment.GetCommandLineArgs();
            if (Array.IndexOf(a, "--character-save") >= 0) return false;
            return Array.IndexOf(a, "--hands-anim") >= 0 || Array.IndexOf(a, "--gun-motion") >= 0 || Array.IndexOf(a, "--actor-shots") >= 0 || Array.IndexOf(a, "--shotgun-shots") >= 0 || Array.IndexOf(a, "--parkour-shots") >= 0 || Array.IndexOf(a, "--item-shots") >= 0 || Array.IndexOf(a, "--gun-anim-shots") >= 0 || Array.IndexOf(a, "--pistol-anim") >= 0 || Array.IndexOf(a, "--ragdoll-shots") >= 0 || Array.IndexOf(a, "--gun-run-shots") >= 0 || Array.IndexOf(a, "--loco-shots") >= 0;
        }
    }

    /// <summary>The saved look, or null (none yet, unreadable, or a test run).</summary>
    public static Data LoadSaved()
    {
        if (IgnoreSave) return null;
        try
        {
            if (!System.IO.File.Exists(SavePath)) return null;
            return JsonUtility.FromJson<Data>(System.IO.File.ReadAllText(SavePath));
        }
        catch (Exception e) { Debug.LogWarning($"[CharacterLook] can't read {SavePath}: {e.Message}"); return null; }
    }

    public static bool Save(Data d)
    {
        try
        {
            System.IO.Directory.CreateDirectory(System.IO.Path.GetDirectoryName(SavePath));
            System.IO.File.WriteAllText(SavePath, JsonUtility.ToJson(d, true));
            return true;
        }
        catch (Exception e) { Debug.LogWarning($"[CharacterLook] can't save {SavePath}: {e.Message}"); return false; }
    }

    public static void DeleteSave()
    {
        try { if (System.IO.File.Exists(SavePath)) System.IO.File.Delete(SavePath); } catch (Exception) { }
    }

    public void Apply()
    {
        if (library == null) library = CharacterParts.Load();
        if (skeleton == null) { var a = GetComponentInChildren<Animator>(); skeleton = a != null ? a.transform : transform; }
        foreach (var g in built) if (g != null) DestroyObj(g);
        built.Clear();
        HeadObjects.Clear();
        SwapSkeletonIfNeeded();
        bones = new Dictionary<string, Transform>();
        foreach (var t in skeleton.GetComponentsInChildren<Transform>(true)) if (!bones.ContainsKey(t.name)) bones[t.name] = t;
        // the model's own meshes stand down, the chosen parts take over
        foreach (var r in skeleton.GetComponentsInChildren<SkinnedMeshRenderer>(true))
            if (!r.name.StartsWith("Part ")) r.gameObject.SetActive(false);

        SleeveMaterial = HandMaterial = null;
        if (library != null)
        {
            Add(CharacterParts.Slot.Head, head);
            var b = Add(CharacterParts.Slot.Body, body);
            Add(CharacterParts.Slot.Legs, legs);
            Add(CharacterParts.Slot.Feet, feet);
            if (!string.IsNullOrEmpty(extra)) Add(CharacterParts.Slot.Extra, extra);
            if (b != null)
            {
                if (b.sleeveMaterial >= 0 && b.sleeveMaterial < b.materials.Length) SleeveMaterial = b.materials[b.sleeveMaterial];
                if (b.handMaterial >= 0 && b.handMaterial < b.materials.Length) HandMaterial = b.materials[b.handMaterial];
            }
        }
        BuildAccessories();
        ApplyColours();
        Changed?.Invoke();
    }

    // ------------------------------------------------------------------ colours (per renderer, shared .mat untouched)

    static readonly int ColorId = Shader.PropertyToID("_Color");
    MaterialPropertyBlock block;

    static bool IsSkin(string m) => m.StartsWith("Skin", StringComparison.OrdinalIgnoreCase);
    static bool IsHair(string m) => m.StartsWith("Hair", StringComparison.OrdinalIgnoreCase) ||
        m.StartsWith("Eyebrow", StringComparison.OrdinalIgnoreCase) || m.StartsWith("Moustache", StringComparison.OrdinalIgnoreCase);
    // heads whose hair uses a generic colour material: Punk's "Red" is the mohawk (and the lips: same material, they
    // follow the hair), "Red_Dark" the shaved sides
    // (key "<body type>/<outfit>")
    static readonly Dictionary<string, string[]> HairByOutfit = new Dictionary<string, string[]>(StringComparer.OrdinalIgnoreCase)
    {
        { "Masculine/Punk", new[] { "Red", "Red_Dark" } },
        { "Feminine/Punk", new[] { "Pink" } },
    };
    static bool IsFixed(string m) => m.StartsWith("Eye", StringComparison.OrdinalIgnoreCase) || m.StartsWith("Visor", StringComparison.OrdinalIgnoreCase);

    void ApplyColours()
    {
        block ??= new MaterialPropertyBlock();
        foreach (var g in built)
        {
            if (g == null || !g.TryGetComponent(out SkinnedMeshRenderer r)) continue;
            bool isHead = g.name.StartsWith("Part Head");
            string[] extraHair = null;
            if (isHead) HairByOutfit.TryGetValue(skeletonBodyType + "/" + (head ?? ""), out extraHair);
            Color tint = g.name.StartsWith("Part Body") ? bodyTint : g.name.StartsWith("Part Legs") ? legsTint : g.name.StartsWith("Part Feet") ? feetTint : Clear;
            var mats = r.sharedMaterials;
            for (int i = 0; i < mats.Length; i++)
            {
                var m = mats[i];
                block.Clear();
                if (m != null && m.HasProperty(ColorId))
                {
                    Color c = m.GetColor(ColorId);
                    string n = m.name;
                    if (IsSkin(n)) { if (skinTone.a > 0) c = n.IndexOf("Darker", StringComparison.OrdinalIgnoreCase) >= 0 ? skinTone * 0.8f : skinTone; }
                    else if (IsHair(n) || (extraHair != null && Array.IndexOf(extraHair, n) >= 0)) { if (hairColour.a > 0) c = n.IndexOf("Dark", StringComparison.OrdinalIgnoreCase) >= 0 ? hairColour * 0.7f : hairColour; }
                    else if (!IsFixed(n) && tint.a > 0) c *= tint;
                    c.a = m.GetColor(ColorId).a;
                    if (c != m.GetColor(ColorId)) block.SetColor(ColorId, c);
                }
                r.SetPropertyBlock(block, i);
            }
        }
    }

    /// <summary>The model in <see cref="skeleton"/> is replaced by the body type's own (its bind pose differs).</summary>
    void SwapSkeletonIfNeeded()
    {
        if (library == null || skeleton == null || skeleton == transform) return;
        string want = string.IsNullOrEmpty(bodyType) ? CharacterParts.DefaultBodyType : bodyType;
        if (string.Equals(want, skeletonBodyType, StringComparison.OrdinalIgnoreCase)) return;
        var rig = library.GetRig(want);
        if (rig == null || rig.model == null) { Debug.LogWarning($"[{name}] no skeleton for body type '{want}'"); return; }
        var old = skeleton;
        var go = Instantiate(rig.model, old.parent, false);
        go.name = old.name;
        go.transform.SetLocalPositionAndRotation(old.localPosition, old.localRotation);
        foreach (var t in go.GetComponentsInChildren<Transform>(true)) t.gameObject.layer = old.gameObject.layer;
        if (!go.TryGetComponent(out Animator anim)) anim = go.AddComponent<Animator>();
        if (old.TryGetComponent(out Animator oldAnim)) { anim.cullingMode = oldAnim.cullingMode; anim.applyRootMotion = oldAnim.applyRootMotion; }
        else { anim.cullingMode = AnimatorCullingMode.AlwaysAnimate; anim.applyRootMotion = false; }
        old.gameObject.SetActive(false);   // Destroy waits for the end of the frame: no second set of bones meanwhile
        DestroyObj(old.gameObject);
        skeleton = go.transform;
        skeletonBodyType = rig.bodyType;
    }

    CharacterParts.Part Add(CharacterParts.Slot slot, string outfit)
    {
        var p = library.Get(slot, outfit, skeletonBodyType);
        if (p == null || p.mesh == null) { if (!string.IsNullOrEmpty(outfit)) Debug.LogWarning($"[{name}] no {skeletonBodyType} {slot} part '{outfit}'"); return null; }
        var go = new GameObject($"Part {slot} ({p.outfit})");
        go.transform.SetParent(skeleton, false);
        var smr = go.AddComponent<SkinnedMeshRenderer>();
        smr.sharedMesh = p.mesh;
        smr.sharedMaterials = p.materials;
        var bs = new Transform[p.bones.Length];
        for (int i = 0; i < bs.Length; i++) bones.TryGetValue(p.bones[i], out bs[i]);
        smr.bones = bs;
        bones.TryGetValue(p.rootBone, out var root);
        smr.rootBone = root;
        smr.updateWhenOffscreen = true;
        built.Add(go);
        if (slot == CharacterParts.Slot.Head) HeadObjects.Add(go);
        return p;
    }

    Transform Bone(string n) => bones.TryGetValue(n, out var t) ? t : null;

    // ------------------------------------------------------------------ accessories (garage-built, on purpose)

    GameObject Prim(PrimitiveType type, Transform parent, string n, Vector3 worldPos, Quaternion worldRot, Vector3 scale, Material m, bool shadows = true)
    {
        var g = GameObject.CreatePrimitive(type);
        g.name = n;
        DestroyObj(g.GetComponent<Collider>());
        g.transform.SetParent(parent, false);
        g.transform.SetPositionAndRotation(worldPos, worldRot);
        g.transform.localScale = scale;
        // parents are bones (scale 1 in world after the model's 100x armature scale is undone by the bone chain? not
        // guaranteed): set the world size explicitly
        var ls = parent.lossyScale;
        g.transform.localScale = new Vector3(scale.x / ls.x, scale.y / ls.y, scale.z / ls.z);
        var r = g.GetComponent<Renderer>();
        r.sharedMaterial = m;
        if (!shadows) r.shadowCastingMode = ShadowCastingMode.Off;
        return g;
    }

    void BuildAccessories()
    {
        Transform headB = Bone("Head"), chest = Bone("Chest"), neck = Bone("Neck");
        Vector3 up = transform.up, fwd = transform.forward, right = transform.right;
        Quaternion rot = transform.rotation;
        if (fishbowlHelmet && headB != null && neck != null)
        {
            // a clear sphere over the head, a grey collar where it meets the shoulders
            Vector3 c = headB.position + up * 0.13f + fwd * 0.03f;
            var holder = new GameObject("Fishbowl helmet").transform; holder.SetParent(headB, false); holder.position = c; holder.rotation = rot;
            Prim(PrimitiveType.Sphere, holder, "bowl", c, rot, Vector3.one * 0.44f, glass, false);
            Prim(PrimitiveType.Cylinder, holder, "collar", c - up * 0.2f, rot, new Vector3(0.3f, 0.025f, 0.3f), tape);
            Prim(PrimitiveType.Cube, holder, "tape", c - up * 0.17f + fwd * 0.13f, rot * Quaternion.Euler(-35, 0, 0), new Vector3(0.12f, 0.05f, 0.004f), tape);
            built.Add(holder.gameObject);
            HeadObjects.Add(holder.gameObject);
        }
        if (boxBackpack && chest != null)
        {
            // cardboard box "life support", duct tape straps over the shoulders, a hose to the helmet
            Vector3 c = chest.position - fwd * 0.27f - up * 0.05f;
            var holder = new GameObject("Box backpack").transform; holder.SetParent(chest, false); holder.position = c; holder.rotation = rot;
            Prim(PrimitiveType.Cube, holder, "box", c, rot * Quaternion.Euler(0, 0, 2), new Vector3(0.4f, 0.46f, 0.26f), cardboard);
            Prim(PrimitiveType.Cube, holder, "lid tape", c + up * 0.231f, rot, new Vector3(0.06f, 0.004f, 0.27f), tape);
            Prim(PrimitiveType.Cube, holder, "side tape", c + right * 0.201f, rot, new Vector3(0.004f, 0.47f, 0.06f), tape);
            foreach (float s in new[] { -1f, 1f })
            {
                // over the shoulder and down the front
                Vector3 top = c + up * 0.22f + right * s * 0.13f + fwd * 0.12f, front = chest.position + up * -0.05f + right * s * 0.13f + fwd * 0.115f;
                HeadObjects.Add(Prim(PrimitiveType.Cube, holder, "strap top", top + fwd * 0.07f + up * 0.02f, rot * Quaternion.Euler(-12, 0, 0), new Vector3(0.06f, 0.01f, 0.22f), tape));
                HeadObjects.Add(Prim(PrimitiveType.Cube, holder, "strap front", front, rot * Quaternion.Euler(8, 0, 0), new Vector3(0.06f, 0.36f, 0.01f), tape));
            }
            // from the box's top to the back of the helmet collar (not into the bowl)
            Vector3 neckBack = (headB != null ? headB.position : c + up * 0.5f) - up * 0.07f - fwd * 0.12f + right * 0.06f;
            Vector3 h0 = c + up * 0.23f + right * 0.1f, h1 = neckBack;
            HeadObjects.Add(Prim(PrimitiveType.Cylinder, holder, "hose", (h0 + h1) / 2, Quaternion.FromToRotation(Vector3.up, h1 - h0), new Vector3(0.035f, (h1 - h0).magnitude / 2, 0.035f), gadget));
            built.Add(holder.gameObject);
        }
        var ctl = GetComponent<AstronautController>();
        var suitCam = ctl != null && ctl.suitCamera != null ? ctl.suitCamera.transform : suitCameraOverride;
        if (tapedCamera && suitCam != null)
        {
            // an action camera taped on behind the suit camera's lens, so it moves with the mount (M)
            var cam = suitCam;
            var holder = new GameObject("Taped camera").transform; holder.SetParent(cam, false);
            Quaternion cr = cam.rotation;
            Prim(PrimitiveType.Cube, holder, "camera", cam.position - cam.forward * 0.03f, cr, new Vector3(0.06f, 0.042f, 0.03f), gadget);
            Prim(PrimitiveType.Cylinder, holder, "lens", cam.position - cam.forward * 0.012f, cr * Quaternion.Euler(90, 0, 0), new Vector3(0.025f, 0.006f, 0.025f), glass, false);
            Prim(PrimitiveType.Cube, holder, "tape", cam.position - cam.forward * 0.03f, cr, new Vector3(0.025f, 0.05f, 0.035f), tape);
            built.Add(holder.gameObject);
        }
    }

    static void DestroyObj(UnityEngine.Object o)
    {
        if (o == null) return;
        if (Application.isPlaying) Destroy(o); else DestroyImmediate(o);
    }
}
