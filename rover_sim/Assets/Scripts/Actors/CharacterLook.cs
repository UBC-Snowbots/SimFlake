using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

/// <summary>
/// What an actor looks like: one head, body, legs and feet from any outfit of <see cref="CharacterParts"/>, plus cheap
/// home-made accessories built from primitives (a fishbowl helmet, a cardboard box life-support pack held on with duct
/// tape, the suit camera taped to wherever it is mounted). Everything is rebuilt by <see cref="Apply"/>, so a character
/// creator only has to change the fields and call it.
/// The skeleton (and Animator) is the actor's own model; the parts are skinned onto its bones by name.
/// </summary>
[DefaultExecutionOrder(-10)]   // before AstronautController collects the renderers
public class CharacterLook : MonoBehaviour
{
    public CharacterParts library;
    [Tooltip("The skeleton the parts are skinned onto (the actor's model)")]
    public Transform skeleton;

    [Header("Parts (outfit names, see CharacterParts)")]
    public string head = "Casual2";
    public string body = "Worker";
    public string legs = "Casual2";
    public string feet = "Worker";
    public string extra = "";

    [Header("Home-made accessories")]
    public bool fishbowlHelmet = true;
    public bool boxBackpack = true;
    public bool tapedCamera = true;
    public Material glass, cardboard, tape, gadget;

    /// <summary>The look was rebuilt (renderers and the first-person hands' materials change).</summary>
    public event Action Changed;

    /// <summary>Materials for first-person hands: the body's forearm (sleeve) and hand.</summary>
    public Material SleeveMaterial { get; private set; }
    public Material HandMaterial { get; private set; }

    /// <summary>What sits right around the eyes (head, helmet, hose, the shoulder straps): first person leaves these out
    /// of the player's own view (they would fill the screen); every other camera sees them.</summary>
    public readonly List<GameObject> HeadObjects = new List<GameObject>();

    [SerializeField, HideInInspector] List<GameObject> built = new List<GameObject>();
    Dictionary<string, Transform> bones;

    void Awake() { Apply(); }

    public void Apply()
    {
        if (library == null) library = CharacterParts.Load();
        if (skeleton == null) { var a = GetComponentInChildren<Animator>(); skeleton = a != null ? a.transform : transform; }
        foreach (var g in built) if (g != null) DestroyObj(g);
        built.Clear();
        HeadObjects.Clear();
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
        Changed?.Invoke();
    }

    CharacterParts.Part Add(CharacterParts.Slot slot, string outfit)
    {
        var p = library.Get(slot, outfit);
        if (p == null || p.mesh == null) { if (!string.IsNullOrEmpty(outfit)) Debug.LogWarning($"[{name}] no {slot} part '{outfit}'"); return null; }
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
        if (tapedCamera && ctl != null && ctl.suitCamera != null)
        {
            // an action camera taped on behind the suit camera's lens, so it moves with the mount (M)
            var cam = ctl.suitCamera.transform;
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
