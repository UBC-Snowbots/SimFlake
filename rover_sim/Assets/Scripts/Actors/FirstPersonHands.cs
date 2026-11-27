using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

/// <summary>
/// First-person gloves for the astronaut, built from primitives in code (no art assets) and drawn only by the view
/// camera (<see cref="AstronautController"/> switches them per camera, so the rover's cameras never see them floating).
/// Animated in code: each glove goes where the held item wants it (<see cref="ActorItem.ViewPose"/>), the fingers curl
/// round the item, and the whole thing bobs with the walk phase, lags the mouse, dips on landing and drops out of view
/// while switching items.
/// </summary>
[DefaultExecutionOrder(60)]   // after AstronautController has placed the camera
public class FirstPersonHands : MonoBehaviour
{
    class Hand
    {
        public Transform root, palm, grip, sleeve;
        public readonly List<Transform[]> fingers = new List<Transform[]>();
        public Transform[] thumb;
        public float curl;
        public Vector3 pos;
        public Quaternion rot = Quaternion.identity;
        public float side;     // +1 right, -1 left
    }

    AstronautController owner;
    Transform cam;
    Hand right, left;
    readonly List<Renderer> renderers = new List<Renderer>();
    ActorItem shownItem;
    GameObject shownModel;
    Vector2 sway;
    bool visible = true;
    Material glove, sleeve, cuff;

    public void Init(AstronautController a)
    {
        owner = a;
        if (a.TryGetComponent(out CharacterLook look)) look.Changed += Rebuild;
        Rebuild();
    }

    // Hands in the character's own colours: skin (or glove) from the body part's hand, sleeves from its forearm.
    void Rebuild()
    {
        if (owner == null) return;
        var old = new List<Transform>();
        foreach (Transform c in transform) old.Add(c);
        foreach (var c in old) { c.SetParent(null); Destroy(c.gameObject); }
        if (shownModel != null) { Destroy(shownModel); shownModel = null; shownItem = null; }
        var look = owner.GetComponent<CharacterLook>();
        var fallback = owner.suitMain != null ? owner.suitMain : new Material(Shader.Find("Standard"));
        glove = look != null && look.HandMaterial != null ? look.HandMaterial : fallback;
        sleeve = look != null && look.SleeveMaterial != null ? look.SleeveMaterial : owner.suitLight != null ? owner.suitLight : glove;
        cuff = sleeve;
        right = BuildHand(1); left = BuildHand(-1);
        CollectRenderers();
    }

    public void Attach(Transform camera)
    {
        cam = camera;
        transform.SetParent(null, false);
    }

    public void SetVisible(bool v)
    {
        if (v == visible) return;
        visible = v;
        foreach (var r in renderers) if (r != null) r.enabled = v;
    }

    void CollectRenderers()
    {
        renderers.Clear();
        foreach (var r in GetComponentsInChildren<Renderer>(true))
        {
            r.shadowCastingMode = ShadowCastingMode.Off;
            r.receiveShadows = false;
            r.enabled = visible;
            renderers.Add(r);
        }
    }

    static Transform Part(Transform parent, string name, PrimitiveType type, Vector3 pos, Vector3 scale, Material m, Quaternion? rot = null)
    {
        var g = GameObject.CreatePrimitive(type);
        g.name = name;
        Destroy(g.GetComponent<Collider>());
        g.transform.SetParent(parent, false);
        g.transform.localPosition = pos;
        g.transform.localRotation = rot ?? Quaternion.identity;
        g.transform.localScale = scale;
        g.GetComponent<Renderer>().sharedMaterial = m;
        return g.transform;
    }

    static Transform Joint(Transform parent, string name, Vector3 pos)
    {
        var t = new GameObject(name).transform;
        t.SetParent(parent, false);
        t.localPosition = pos;
        return t;
    }

    // Local frame of a glove: +z = fingers, +y = back of the hand, palm towards -y. Thumb on the inside (-x right, +x left).
    Hand BuildHand(float side)
    {
        var h = new Hand { side = side };
        h.root = new GameObject(side > 0 ? "Right glove" : "Left glove").transform;
        h.root.SetParent(transform, false);
        // padded glove: a rounded back of the hand over a flatter palm, a short gauntlet with an orange ring
        h.palm = Part(h.root, "back of hand", PrimitiveType.Sphere, new Vector3(0, 0.002f, 0.05f), new Vector3(0.09f, 0.042f, 0.1f), glove);
        Part(h.root, "palm", PrimitiveType.Cube, new Vector3(0, -0.006f, 0.05f), new Vector3(0.08f, 0.026f, 0.085f), glove);
        Part(h.root, "knuckle pad", PrimitiveType.Capsule, new Vector3(0, 0.016f, 0.085f), new Vector3(0.02f, 0.042f, 0.02f), sleeve, Quaternion.Euler(0, 0, 90));
        Part(h.root, "wrist ring", PrimitiveType.Cylinder, new Vector3(0, 0, -0.012f), new Vector3(0.078f, 0.006f, 0.078f), cuff, Quaternion.Euler(90, 0, 0));
        Part(h.root, "gauntlet", PrimitiveType.Cylinder, new Vector3(0, 0, -0.045f), new Vector3(0.082f, 0.028f, 0.082f), sleeve, Quaternion.Euler(90, 0, 0));
        float[] fx = { 0.03f, 0.01f, -0.01f, -0.03f };     // index .. little from the thumb side
        float[] len = { 0.042f, 0.046f, 0.043f, 0.034f };
        for (int i = 0; i < 4; i++)
        {
            float x = -fx[i] * side;   // index next to the thumb
            var k1 = Joint(h.root, "knuckle" + i, new Vector3(x, 0, 0.092f));
            Part(k1, "seg1", PrimitiveType.Capsule, new Vector3(0, 0, len[i] / 2), new Vector3(0.021f, len[i] / 2 + 0.006f, 0.021f), glove, Quaternion.Euler(90, 0, 0));
            var k2 = Joint(k1, "joint" + i, new Vector3(0, 0, len[i]));
            Part(k2, "seg2", PrimitiveType.Capsule, new Vector3(0, 0, len[i] * 0.4f), new Vector3(0.019f, len[i] * 0.4f + 0.006f, 0.019f), glove, Quaternion.Euler(90, 0, 0));
            h.fingers.Add(new[] { k1, k2 });
        }
        var t1 = Joint(h.root, "thumb", new Vector3(-0.042f * side, -0.008f, 0.03f));
        t1.localRotation = Quaternion.Euler(10, -35 * side, 0);
        Part(t1, "seg1", PrimitiveType.Capsule, new Vector3(0, 0, 0.022f), new Vector3(0.024f, 0.026f, 0.024f), glove, Quaternion.Euler(90, 0, 0));
        var t2 = Joint(t1, "thumb tip", new Vector3(0, 0, 0.042f));
        Part(t2, "seg2", PrimitiveType.Capsule, new Vector3(0, 0, 0.016f), new Vector3(0.021f, 0.02f, 0.021f), glove, Quaternion.Euler(90, 0, 0));
        h.thumb = new[] { t1, t2 };
        h.grip = Joint(h.root, "grip", new Vector3(-0.005f * side, -0.035f, 0.075f));
        // sleeve: placed every frame between the wrist and a shoulder point below the screen
        h.sleeve = Part(transform, side > 0 ? "right sleeve" : "left sleeve", PrimitiveType.Capsule, Vector3.zero, Vector3.one, sleeve);
        return h;
    }

    void LateUpdate()
    {
        if (owner == null || cam == null) return;
        var item = owner.Hotbar != null ? owner.Hotbar.Current : null;

        // switching items: the hands drop out of view, the model is swapped at the bottom, then they come back up
        float sinceSwitch = owner.Hotbar != null ? Time.time - owner.Hotbar.SwitchedAt : 10f;
        float dip = sinceSwitch < 0.4f ? Mathf.Sin(Mathf.Clamp01(sinceSwitch / 0.4f) * Mathf.PI) : 0f;
        if (item != shownItem && (sinceSwitch > 0.2f || shownModel == null))
        {
            if (shownModel != null) Destroy(shownModel);
            shownModel = null;
            shownItem = item;
            if (item != null) shownModel = item.BuildViewModel(right.grip);
            CollectRenderers();
        }

        Vector3 rp = new Vector3(0.22f, -0.3f, 0.42f), lp = new Vector3(-0.24f, -0.34f, 0.4f);
        float grip = 0.4f; bool leftHolds = false;
        if (shownItem != null) shownItem.ViewPose(out rp, out lp, out grip, out leftHolds);

        // motion: walk bob, breathing, mouse lag, landing, switching
        float move = owner.Grounded ? owner.MoveBlend * Mathf.Clamp01(owner.Velocity.magnitude / owner.runSpeed + 0.3f) : 0.2f;
        float ph = owner.Phase * Mathf.PI * 2;
        Vector3 bob = new Vector3(Mathf.Sin(ph) * 0.014f, -Mathf.Abs(Mathf.Cos(ph)) * 0.016f, Mathf.Cos(ph * 2) * 0.004f) * move;
        bob.y += Mathf.Sin(Time.time * 1.7f) * 0.004f;
        sway = Vector2.Lerp(sway, -owner.MouseDelta * 0.006f, 1 - Mathf.Exp(-Time.deltaTime * 10f));
        sway = Vector2.ClampMagnitude(sway, 0.05f);
        Vector3 off = bob + new Vector3(sway.x, sway.y, 0) + Vector3.down * (owner.LandImpact * 0.04f + dip * 0.35f + owner.Crouch * 0.01f);
        if (!owner.Grounded) off.y += 0.02f;

        PoseHand(right, rp + off, Quaternion.Euler(-4, -12, -90), grip);
        bool holdingSign = leftHolds;
        Quaternion lrot = holdingSign ? Quaternion.Euler(0, 15, 90) : Quaternion.Euler(12, 18, 25);
        PoseHand(left, lp + off * 0.8f + new Vector3(0, -0.01f * Mathf.Sin(ph + 1f), 0) * move, lrot, holdingSign ? 0.75f : 0.35f);

        // the item stays upright in camera space whatever the glove's roll
        right.grip.rotation = cam.rotation;
        right.grip.position = right.root.TransformPoint(new Vector3(-0.005f, -0.035f, 0.06f));
        if (shownItem is CommandDeviceItem dev)
        {
            float p = dev.Pressed;
            right.thumb[0].localRotation = Quaternion.Euler(10 + p * 25, 35, 0);
            right.thumb[1].localRotation = Quaternion.Euler(20 + p * 40, 0, 0);
        }
    }

    void PoseHand(Hand h, Vector3 camLocal, Quaternion camLocalRot, float curl)
    {
        // smooth towards the target (hands have some weight)
        Vector3 target = cam.TransformPoint(camLocal);
        Quaternion trot = cam.rotation * camLocalRot;
        float k = 1 - Mathf.Exp(-Time.deltaTime * 22f);
        h.pos = h.pos == Vector3.zero ? target : Vector3.Lerp(h.pos, target, k);
        h.rot = Quaternion.Slerp(h.rot, trot, k);
        // keep the hand on a leash to the camera (fast turns)
        if (Vector3.Distance(h.pos, target) > 0.15f) h.pos = target + (h.pos - target).normalized * 0.15f;
        h.root.SetPositionAndRotation(h.pos, h.rot);

        h.curl = Mathf.Lerp(h.curl, curl, k);
        for (int i = 0; i < h.fingers.Count; i++)
        {
            float c = h.curl * (1 + i * 0.05f);
            h.fingers[i][0].localRotation = Quaternion.Euler(c * 80f, 0, 0);
            h.fingers[i][1].localRotation = Quaternion.Euler(c * 95f, 0, 0);
        }
        h.thumb[0].localRotation = Quaternion.Euler(10 + h.curl * 20, -35 * h.side + h.curl * 25 * h.side, 0);
        h.thumb[1].localRotation = Quaternion.Euler(h.curl * 30, 0, 0);

        // sleeve from the cuff back to a shoulder point below the bottom edge of the screen
        Vector3 wrist = h.root.TransformPoint(new Vector3(0, 0, -0.08f));
        Vector3 shoulder = cam.TransformPoint(new Vector3(0.22f * h.side, -0.5f, -0.1f));
        Vector3 d = wrist - shoulder;
        h.sleeve.position = (wrist + shoulder) / 2;
        h.sleeve.rotation = Quaternion.FromToRotation(Vector3.up, d);
        h.sleeve.localScale = new Vector3(0.085f, d.magnitude / 2 + 0.02f, 0.085f);
    }

    void OnDestroy() { if (shownModel != null) Destroy(shownModel); }
}
