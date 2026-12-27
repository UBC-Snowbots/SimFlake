using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The cache container (URC 2027 1.d.ii): the sample tube goes in, the lid closes, the lock turns, and the rover carries it to the
/// lander's drawer. The rules give the handle (at least 10 cm long, at most 5 cm across) and the mass (under 5 kg); the body
/// follows the one used at URC 2022 (photos, claude/servicing.md): a black sheet-metal box marked URC, ~230 x 130 x 160 mm (scaled from
/// a photo, ~10 %), the handle along the lid. Its lid, lock and inside aren't visible there, so those are a PLACEHOLDER: a foam insert
/// holding the tube upright, a lid hinged at the back, a 120 x 25 mm handle, a quarter-turn wing lock on the front.
/// Local frame: origin = the middle of its base, +y = up, the lock toward -z, the lid's hinge at +z.
/// The lock holds the lid only when it is shut; lifting an unlocked cache by its handle just opens the lid. A free body.
/// </summary>
public class CacheContainer : MonoBehaviour, IPropControl
{
    public static readonly List<CacheContainer> All = new List<CacheContainer>();
    public string controlName = "cache";
    public const float W = 0.23f, D = 0.13f, H = 0.150f, LidT = 0.010f, Foam = 0.062f, HandleUp = 0.036f;
    [Tooltip("Total mass, kg; 0 = what the parts weigh. The rules allow up to 5.")] public float totalMass = 0f;
    public float startLidDeg = 110f;
    [Tooltip("Starts shut and locked.")] public bool startLocked = false;
    [Header("Feel (estimates)")]
    [Tooltip("Lid hinge friction, N m.")] public float lidFriction = 0.05f;
    [Tooltip("Lock turning friction, N m.")] public float lockFriction = 0.08f;

    public Rigidbody Body { get; private set; }
    public Rigidbody Lid { get; private set; }
    public Rigidbody Wing { get; private set; }
    public float LidDeg => lid.Angle;
    public float LockDeg => Mathf.Max(0, -wing.Angle);
    public bool Locked => holding;
    public float Mass => Body.mass + Lid.mass + Wing.mass;
    public Vector3 HandlePoint => lidSpace.TransformPoint(new Vector3(0, H + LidT + HandleUp, 0));
    public Vector3 HingePoint => transform.TransformPoint(HingeAt);
    public Vector3 WingPoint => wingSpace.TransformPoint(new Vector3(0, WingY, -D / 2 - 0.021f));
    public Vector3 HoleTop => transform.TransformPoint(new Vector3(0, Foam, 0));
    public SampleTube Tube { get; private set; }
    public const float WingY = H - 0.023f;
    static readonly Vector3 HingeAt = new Vector3(0, H, D / 2 + 0.003f);

    public string ControlName => controlName;
    public float ControlPosition => LidDeg * Mathf.Deg2Rad;
    public string ControlState => state;
    public event Action<IPropControl, string> StateChanged;
    string state = "";
    PropHinge lid, wing;
    Transform lidSpace, wingSpace;
    bool holding;

    void OnEnable() { if (!All.Contains(this)) All.Add(this); }
    void OnDisable() => All.Remove(this);

    void Start() { SoilProp.Add(Body, new[] { Lid, Wing }, true); MechSound.Add(this); ImpactSound.Add(Body, SimFlake.Audio.Things.Cache); }

    void Awake()
    {
        var pm = PropPart.Friction("Cache (aluminium)", 0.4f, 0.35f);
        var rubber = PropPart.Friction("Cache handle (rubber)", 0.8f, 0.7f);
        var alu = PropJoints.Mat(null, new Color(0.035f, 0.037f, 0.04f), 0.2f, 0.45f);       // painted black
        var foam = PropJoints.Mat(null, new Color(0.10f, 0.10f, 0.11f), 0, 0.1f);
        var black = PropJoints.Mat(null, new Color(0.05f, 0.05f, 0.055f), 0, 0.3f);
        var red = PropJoints.Mat(null, new Color(0.75f, 0.08f, 0.06f), 0, 0.4f);
        const float t = 0.002f, al = 2700f, pe = 45f;

        var b = new PropPart(transform, pm);
        b.Box("base", new Vector3(0, t, 0), new Vector3(W, 2 * t, D), alu, al);
        foreach (float s in new[] { -1f, 1f })
        {
            b.Box("side", new Vector3(s * (W - t) / 2, H / 2, 0), new Vector3(t, H, D), alu, al);
            b.Box("wall", new Vector3(0, H / 2, s * (D - t) / 2), new Vector3(W, H, t), alu, al);
        }
        // foam insert: four blocks round a square hole for the tube, their top edges leading it in
        const float hole = 0.0095f, lead = 0.010f;
        float x1 = W / 2 - t, z1 = D / 2 - t;
        b.Lead("foam", new Vector3(-x1, 2 * t, -z1), new Vector3(-hole, Foam, z1), Vector3.right, lead, foam, pe);
        b.Lead("foam", new Vector3(hole, 2 * t, -z1), new Vector3(x1, Foam, z1), Vector3.left, lead, foam, pe);
        b.Lead("foam", new Vector3(-hole, 2 * t, hole), new Vector3(hole, Foam, z1), Vector3.back, lead, foam, pe);
        b.Lead("foam", new Vector3(-hole, 2 * t, -z1), new Vector3(hole, Foam, -hole), Vector3.forward, lead, foam, pe);
        b.Rod("lock boss", new Vector3(0, WingY, -D / 2), new Vector3(0, WingY, -D / 2 - 0.008f), 0.012f, alu, al);

        // lid: turns about +x at the top back edge (opening is positive)
        var l = new PropPart(transform, "cache lid", HingeAt, Quaternion.LookRotation(Vector3.right, Vector3.up), pm);
        lidSpace = l.Space;
        l.Box("lid", new Vector3(0, H + LidT / 2, 0), new Vector3(W + 0.004f, LidT, D + 0.004f), alu, al * 0.22f);      // folded 2 mm
        l.Box("lid lip over the lock", new Vector3(0, H - 0.001f, -D / 2 - 0.004f), new Vector3(0.03f, 0.016f, 0.002f), alu, al, false);
        float hy = H + LidT + HandleUp;
        foreach (float s in new[] { -1f, 1f })
            l.Box("handle post", new Vector3(s * 0.054f, H + LidT + HandleUp / 2, 0), new Vector3(0.010f, HandleUp, 0.018f), alu, al);
        l.Material = rubber;
        l.Rod("handle (120 x 25 mm)", new Vector3(-0.06f, hy, 0), new Vector3(0.06f, hy, 0), 0.0125f, black, 500f);

        // wing lock: turns about +z; clockwise from the front locks (Unity-negative about +z)
        var g = new PropPart(transform, "cache lock wing", new Vector3(0, WingY, -D / 2 - 0.009f), Quaternion.identity, PropPart.Friction("Wing (plastic)", 0.45f, 0.4f));
        wingSpace = g.Space;
        g.Box("wing", new Vector3(0, WingY, -D / 2 - 0.021f), new Vector3(0.045f, 0.012f, 0.024f), red, 1400f);

        Letters(b.Space, new Vector3(0, 0.062f, -D / 2 - 0.0006f), Quaternion.identity);
        Letters(b.Space, new Vector3(0, 0.062f, D / 2 + 0.0006f), Quaternion.Euler(0, 180, 0));

        Body = b.Finish(); Lid = l.Finish(); Wing = g.Finish();
        if (totalMass > Mass)      // ballast: in the box's base and walls
        {
            float k = (totalMass - Lid.mass - Wing.mass) / Body.mass;
            Body.mass *= k; Body.inertiaTensor *= k;
        }
        lid = new PropHinge(Lid, Body, 0, 115f, lidFriction);
        wing = new PropHinge(Wing, Body, -90f, 0, lockFriction);
        // the lid's rim rests on the box through the hinge's stop: shut, the two don't push each other apart
        foreach (var x in Lid.GetComponentsInChildren<Collider>()) foreach (var y in Wing.GetComponentsInChildren<Collider>()) Physics.IgnoreCollision(x, y);
        foreach (var x in Lid.GetComponentsInChildren<Collider>()) foreach (var y in b.Space.GetComponentsInChildren<Collider>()) Physics.IgnoreCollision(x, y);
        foreach (var y in b.Space.GetComponentsInChildren<Collider>()) foreach (var x in Wing.GetComponentsInChildren<Collider>()) Physics.IgnoreCollision(x, y);
        lid.Pose(startLocked ? 0 : startLidDeg);
        if (startLocked) wing.Pose(-90f);

        var push = Lid.gameObject.AddComponent<PushPart>();
        push.partName = controlName + " lid"; push.hand = 4f;
        push.Apply = f => { Lid.WakeUp(); lid.AddTorque(-f * D); };
        var turn = Wing.gameObject.AddComponent<TurnPart>();
        turn.partName = controlName + " lock"; turn.hand = lockFriction * 2.5f;
        turn.Apply = q => { Wing.WakeUp(); wing.AddTorque(-q); };
    }

    static void Letters(Transform on, Vector3 at, Quaternion rot)
    {
        var font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        var t = new GameObject("URC").AddComponent<TextMesh>();
        t.transform.SetParent(on, false);
        t.transform.localPosition = at; t.transform.localRotation = rot;
        t.text = "URC"; t.font = font; t.fontSize = 90; t.fontStyle = FontStyle.Bold; t.characterSize = 0.0078f;
        t.anchor = TextAnchor.MiddleCenter; t.color = new Color(0.93f, 0.30f, 0.10f);
        t.GetComponent<MeshRenderer>().sharedMaterial = WorldText.Material(font);
    }

    void FixedUpdate()
    {
        CamLatch.Apply(lid, LockDeg > 60f, 115f, 8f, ref holding);
        Tube = null;
        foreach (var s in SampleTube.All)
        {
            var q = transform.InverseTransformPoint(s.transform.position);
            if (Mathf.Abs(q.x) < 0.015f && Mathf.Abs(q.z) < 0.015f && q.y > 0 && q.y < 0.02f && Vector3.Dot(s.transform.up, transform.up) > 0.95f) Tube = s;
        }
        string w = (holding ? "locked" : LidDeg < 3f ? "shut" : "open") + (Tube != null ? " with tube" : "");
        if (w != state) { state = w; StateChanged?.Invoke(this, w); }
    }

    /// <summary>The cache standing in this drawer's pocket, or null.</summary>
    public static CacheContainer In(LanderDrawer d)
    {
        foreach (var c in All) if (d.InPocket(c.transform.position)) return c;
        return null;
    }
}
