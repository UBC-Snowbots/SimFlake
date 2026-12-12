using System;
using UnityEngine;

/// <summary>
/// The lander's drawer (URC 2027 1.d.ii "Open a drawer on the lander. Insert the cache into a tight-fitting space in the drawer, and
/// close the drawer"). The rules give no sizes; the shape follows a photo of the real lander at URC 2025 (claude/servicing.md): a
/// white sheet-metal box on ball-bearing side slides, a dark bar pull between two red brackets, an orange nest inside. Scaled from the
/// rover beside it: ~0.36 m wide, 0.20 m tall, ~0.35 m of travel.
/// Local frame: origin = the middle of the opening on the lander's front surface, +z = into the lander, +y = up. Opens toward -z.
/// Feel (estimates): running friction <see cref="friction"/> N and the slides' hold-in detent, <see cref="holdIn"/> N over the first
/// <see cref="holdInRange"/> m (side-mount ball-bearing slides click shut so drawers don't roll open).
/// </summary>
public class LanderDrawer : MonoBehaviour, IPropControl
{
    public string controlName = "drawer";
    public Vector2 front = new Vector2(0.39f, 0.215f);
    [Tooltip("Outside width, height, depth of the drawer box, m.")] public Vector3 box = new Vector3(0.346f, 0.19f, 0.36f);
    public float travel = 0.35f;
    [Header("Feel (estimates)")]
    public float friction = 3f;
    public float holdIn = 15f, holdInRange = 0.010f;
    [Header("Nest: the cache's tight-fitting space")]
    [Tooltip("The cache's footprint (its width, its depth), m.")] public Vector2 cacheSize = new Vector2(0.14f, 0.10f);
    [Tooltip("Gap on each side, m. Estimate (the rules: 'tight-fitting').")] public float clearance = 0.003f;
    public float nestHeight = 0.07f, pocketZ = 0.17f;
    public float handForce = 25f;

    public Rigidbody Part { get; private set; }
    /// <summary>How far it is open, m.</summary>
    public float Open => Vector3.Dot(transform.position - Part.transform.position, transform.forward);
    /// <summary>The bar pull's middle (world) and the pocket's floor centre.</summary>
    public Vector3 PullPoint => space.TransformPoint(pull);
    public Vector3 PocketFloor => space.TransformPoint(new Vector3(0, -box.y * 0.5f + 0.002f, pocketZ));
    public string ControlName => controlName;
    public float ControlPosition => Open;
    public string ControlState => state;
    public event Action<IPropControl, string> StateChanged;
    string state = "closed";
    Transform space;
    readonly Vector3 pull = new Vector3(0, -0.045f, -0.055f);

    void Awake()
    {
        var pm = PropPart.Friction("Drawer (painted sheet)", 0.4f, 0.35f);
        var white = PropJoints.Mat(null, new Color(0.86f, 0.87f, 0.89f), 0.1f, 0.45f);
        var orange = PropJoints.Mat(null, new Color(0.95f, 0.42f, 0.04f), 0, 0.35f);
        var red = PropJoints.Mat(null, new Color(0.70f, 0.07f, 0.07f), 0.1f, 0.4f);
        var dark = PropJoints.Mat(null, new Color(0.08f, 0.07f, 0.07f), 0.2f, 0.35f);
        var steel = PropJoints.Mat(null, new Color(0.66f, 0.67f, 0.68f), 0.8f, 0.55f);
        const float alu = 2700f, print = 300f, st = 7850f, t = 0.002f;     // print: a 3D-printed part, ~25 % infill

        // the part's +z = the way it opens
        var p = new PropPart(transform, "drawer", Vector3.zero, Quaternion.LookRotation(Vector3.back, Vector3.up), pm);
        space = p.Space;
        float w = box.x, h = box.y, d = box.z;
        p.Box("front", new Vector3(0, 0, -0.006f), new Vector3(front.x, front.y, 0.012f), white, alu * 0.3f);   // folded sheet, not solid
        p.Box("floor", new Vector3(0, -h / 2, d / 2), new Vector3(w, t, d), white, alu);
        foreach (float s in new[] { -1f, 1f })
        {
            p.Box("side", new Vector3(s * w / 2, 0, d / 2), new Vector3(t, h, d), white, alu);
            p.Box("slide (moving member)", new Vector3(s * (w / 2 + 0.005f), -0.06f, d / 2), new Vector3(0.006f, 0.035f, d), steel, st * 0.35f, false);
            var fixedRail = PropJoints.Piece(transform, "slide (fixed member)", KeyboardMeshes.Box(new Vector3(0.004f, 0.045f, d)), steel, new Vector3(s * (w / 2 + 0.011f), -0.06f, d / 2 + 0.004f));
            fixedRail.gameObject.isStatic = false;
        }
        p.Box("back", new Vector3(0, 0, d), new Vector3(w, h, t), white, alu);
        // the pull: a bar between two red brackets standing off the front
        foreach (float s in new[] { -1f, 1f })
            p.Box("pull bracket (red)", new Vector3(s * 0.115f, -0.035f, -0.012f - 0.024f), new Vector3(0.018f, 0.055f, 0.048f), red, print * 3);
        p.Rod("pull bar", new Vector3(-0.107f, pull.y, pull.z), new Vector3(0.107f, pull.y, pull.z), 0.007f, dark, 1200f);

        // the nest: four blocks round the pocket, their inner top edges bevelled to lead the cache in; a gap in front for its lock
        float px = cacheSize.x / 2 + clearance, pz = cacheSize.y / 2 + clearance, y0 = -h / 2 + t / 2, y1 = y0 + nestHeight, bevel = 0.010f;
        float x1 = w / 2 - 0.002f, za = 0.002f, zb = d - 0.002f, gap = 0.032f;
        p.Lead("nest left", new Vector3(-x1, y0, za), new Vector3(-px, y1, zb), Vector3.right, bevel, orange, print);
        p.Lead("nest right", new Vector3(px, y0, za), new Vector3(x1, y1, zb), Vector3.left, bevel, orange, print);
        p.Lead("nest back", new Vector3(-px, y0, pocketZ + pz), new Vector3(px, y1, zb), Vector3.back, bevel, orange, print);
        p.Lead("nest front left", new Vector3(-px, y0, za), new Vector3(-gap, y1, pocketZ - pz), Vector3.forward, bevel, orange, print);
        p.Lead("nest front right", new Vector3(gap, y0, za), new Vector3(px, y1, pocketZ - pz), Vector3.forward, bevel, orange, print);
        Part = p.Finish();

        joint = PropJoints.Slider(Part, null, travel);
        // friction in the joint's drive, so it holds against a pull below it (see PropHinge)
        joint.xDrive = new JointDrive { positionSpring = 0, positionDamper = 1e5f, maximumForce = friction };
        var push = Part.gameObject.AddComponent<PushPart>();
        push.partName = controlName; push.hand = handForce;
        push.Apply = f => { Part.WakeUp(); Part.AddForce(transform.forward * f); };
    }
    ConfigurableJoint joint;

    void Start() => PropJoints.IgnoreMount(this, PropJoints.MountOf(transform));

    void FixedUpdate()
    {
        float x = Open;
        // the hold-in detent: a bump that pulls it shut over the last millimetres (zero at both ends)
        if (!Part.IsSleeping() && x > 0.0002f && x < holdInRange)
            Part.AddForce(transform.forward * (holdIn * Mathf.Sin(Mathf.PI * Mathf.Min(x / holdInRange * 1.5f, 0.5f + x / holdInRange * 0.5f))));
        string s = x < 0.004f ? "closed" : x > travel * 0.8f ? "open" : "ajar";
        var c = CacheContainer.In(this);
        if (c != null) s += " with cache";
        if (s != state) { state = s; StateChanged?.Invoke(this, s); }
    }

    /// <summary>Is this point (a cache's base centre) down in the pocket?</summary>
    public bool InPocket(Vector3 world)
    {
        var q = space.InverseTransformPoint(world) - new Vector3(0, -box.y / 2, pocketZ);
        return Mathf.Abs(q.x) < clearance + 0.004f && Mathf.Abs(q.z) < clearance + 0.004f && q.y > -0.005f && q.y < 0.012f;
    }
}
