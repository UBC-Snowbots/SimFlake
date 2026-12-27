using System;
using UnityEngine;

/// <summary>
/// PLACEHOLDER lander knobs and the ¼-turn lever valve (URC 2027 1.d.ii "turn knobs", "Turn a ¼-turn lever valve handle":
/// no sizes, torques or orientation given). One component, three looks:
///   - <see cref="Style.Knob"/>: a round knob with a pointer line (a potentiometer: smooth, e.g. 300°);
///   - <see cref="Style.Selector"/>: a bar knob with detents (a 22 mm industrial selector switch);
///   - <see cref="Style.Lever"/>: a ball valve's lever handle on a pipe (¼ turn, stops at both ends). Lever across the pipe =
///     closed, along it = open.
///   - <see cref="Style.Handle"/>: a black L-handle on a round base (the real lander has one on a red base, photo URC 2025).
/// Sizes, torques and detents are estimates; change the fields when the real lander is known. Built in code at run time.
/// Local frame: origin = the turning part's hub (on the panel's surface for knobs, on the valve stem for the lever), +z = the
/// turning axis into the panel, the pointer along +y at position 0.
/// <see cref="Position"/> (deg) runs from 0 to <see cref="rangeDeg"/> in the <see cref="clockwise"/> sense seen from the front.
/// Forces (implicit where stiff, <see cref="PropJoints"/>): Coulomb friction (breakaway / running), detent springs every
/// <see cref="detentStep"/> deg capped at <see cref="detentTorque"/>, the joint's stops at the ends.
/// </summary>
public class RotaryControl : MonoBehaviour, ITurnable, IPropControl
{
    public enum Style { Knob, Selector, Lever, Handle }
    public string controlName = "knob";
    public Style style = Style.Knob;
    [Header("Travel")]
    [Tooltip("Position 0's pointer direction, deg clockwise from up (seen from the front).")]
    public float zeroDeg = -150f;
    public float rangeDeg = 300f;
    public bool clockwise = true;
    [Tooltip("Where it starts, deg from 0 along the range.")]
    public float startDeg = 0f;
    [Header("Feel (estimates)")]
    [Tooltip("Detent every this many deg (0 = smooth).")] public float detentStep = 0f;
    public float detentTorque = 0.05f;
    [Tooltip("Running friction, N m.")] public float frictionTorque = 0.02f;
    [Tooltip("Breakaway (static) friction, N m; 0 = same as running.")] public float breakawayTorque = 0f;
    [Tooltip("What a gloved hand applies to it with PropPoke, N m.")] public float handTorque = 0.3f;
    [Header("Size (mm, estimates)")]
    public float diameter = 30f, height = 18f, leverLength = 130f;
    public float mass = 0.02f;
    public Color color = new Color(0.06f, 0.06f, 0.06f);
    public Color gripColor = new Color(0.85f, 0.1f, 0.08f);
    [Tooltip("Selector skirt and Handle base.")] public Color baseColor = new Color(0.06f, 0.06f, 0.06f);
    [Tooltip("The position marks printed on the panel.")] public Color tickColor = new Color(0.92f, 0.92f, 0.9f);
    public Material template;

    public Rigidbody Part { get; private set; }
    public float Position { get; private set; }
    /// <summary>Nearest detent index (selector), or -1.</summary>
    public int Detent => detentStep > 0 ? Mathf.RoundToInt(Position / detentStep) : -1;
    public string TurnName => controlName;
    public float HandTorque => handTorque;
    public string ControlName => controlName;
    public float ControlPosition => Position * Mathf.Deg2Rad;
    public string ControlState => state;
    public event Action<IPropControl, string> StateChanged;

    float turnNm; bool turning;
    ConfigurableJoint joint; float friction = -1;
    float dirSign => clockwise ? 1f : -1f;
    string state = "";

    void Awake()
    {
        var old = transform.Find("Generated (RotaryControl)");
        if (old != null) Destroy(old.gameObject);
        var root = new GameObject("Generated (RotaryControl)").transform;
        root.SetParent(transform, false);
        float mm = 0.001f;
        var body = PropJoints.Mat(template, color, style == Style.Lever ? 0.8f : 0.05f, style == Style.Lever ? 0.5f : 0.4f);
        var white = PropJoints.Mat(template, new Color(0.92f, 0.92f, 0.9f), 0, 0.3f);
        var pm = new PhysicMaterial("Control") { staticFriction = 0.7f, dynamicFriction = 0.6f, frictionCombine = PhysicMaterialCombine.Average };

        var go = new GameObject(style == Style.Lever ? "lever" : "knob");
        go.transform.SetParent(root, false);
        go.transform.localRotation = Quaternion.AngleAxis(-zeroDeg, Vector3.forward);   // pointer at zeroDeg clockwise from up
        var t = go.transform;
        float r = diameter * 0.5f * mm, h = height * mm;
        Vector3 inertia, com;
        switch (style)
        {
            case Style.Lever:
            {
                // steel flat bar from the hub along +y, a vinyl grip on its outer half, the hub nut
                float L = leverLength * mm, w = 20 * mm, th = 3 * mm;
                PropJoints.Piece(t, "bar", KeyboardMeshes.Box(new Vector3(w, L, th)), body, new Vector3(0, L * 0.5f - 8 * mm, -th * 0.5f));
                PropJoints.Piece(t, "grip", KeyboardMeshes.Box(new Vector3(w + 3 * mm, L * 0.5f, th + 3 * mm)), PropJoints.Mat(template, gripColor, 0, 0.35f), new Vector3(0, L * 0.75f - 8 * mm, -th * 0.5f));
                PropJoints.Piece(t, "nut", PropJoints.Cylinder(7 * mm, -th - 6 * mm, 0, 6), body);
                PropJoints.BoxCol(t, "bar box", new Vector3(0, L * 0.5f - 8 * mm, -th * 0.5f), new Vector3(w + 3 * mm, L, th + 3 * mm), pm);
                com = new Vector3(0, L * 0.45f, -th * 0.5f);
                inertia = new Vector3(mass * L * L / 12f, mass * w * w / 12f, mass * (L * L + w * w) / 12f);
                break;
            }
            case Style.Selector:
            {
                PropJoints.Piece(t, "skirt", PropJoints.Cylinder(r, -h * 0.35f, 0, 32), PropJoints.Mat(template, baseColor, 0.05f, 0.4f));
                PropJoints.Piece(t, "bar", KeyboardMeshes.Box(new Vector3(r * 0.45f, r * 1.9f, h)), body, new Vector3(0, 0, -h * 0.5f));
                PropJoints.Piece(t, "pointer", KeyboardMeshes.Box(new Vector3(1.5f * mm, r * 0.7f, 0.3f * mm)), white, new Vector3(0, r * 0.5f, -h - 0.1f * mm));
                PropJoints.Hull(t, "skirt hull", PropJoints.Cylinder(r, -h * 0.35f, 0, 8), pm);
                PropJoints.BoxCol(t, "bar box", new Vector3(0, 0, -h * 0.5f), new Vector3(r * 0.45f, r * 1.9f, h), pm);
                com = new Vector3(0, 0, -h * 0.4f);
                inertia = new Vector3(mass * (3 * r * r + h * h) / 12f, mass * (3 * r * r + h * h) / 12f, mass * r * r * 0.5f);
                break;
            }
            case Style.Handle:
            {
                // the base stays; a hub and an arm standing off it turn, the arm along +y
                float L = leverLength * mm, a = 14 * mm;
                PropJoints.Piece(root, "base", PropJoints.Cylinder(r, -8 * mm, 0, 32), PropJoints.Mat(template, baseColor, 0, 0.4f));
                PropJoints.Piece(t, "hub", PropJoints.Cylinder(0.6f * r, -h, -8 * mm, 24), body);
                PropJoints.Piece(t, "arm", KeyboardMeshes.Box(new Vector3(a, L, a)), body, new Vector3(0, L * 0.5f - a * 0.5f, -h + a * 0.5f));
                PropJoints.Hull(t, "hub hull", PropJoints.Cylinder(0.6f * r, -h, -8 * mm, 8), pm);
                PropJoints.BoxCol(t, "arm box", new Vector3(0, L * 0.5f - a * 0.5f, -h + a * 0.5f), new Vector3(a, L, a), pm);
                com = new Vector3(0, L * 0.4f, -h * 0.6f);
                inertia = new Vector3(mass * L * L / 12f, mass * h * h / 12f, mass * L * L / 12f);
                break;
            }
            default:
            {
                var knob = PropGeometry.Loft(new[]
                {
                    new PropGeometry.Section(Vector3.zero, Vector3.right, r, Vector3.up, r, 2),
                    new PropGeometry.Section(new Vector3(0, 0, -h * 0.25f), Vector3.right, r, Vector3.up, r, 2),
                    new PropGeometry.Section(new Vector3(0, 0, -h * 0.3f), Vector3.right, r * 0.82f, Vector3.up, r * 0.82f, 2),
                    new PropGeometry.Section(new Vector3(0, 0, -h), Vector3.right, r * 0.75f, Vector3.up, r * 0.75f, 2),
                }, 32, "knob");
                knob.RecalculateNormals();
                PropJoints.Piece(t, "knob", knob, body);
                PropJoints.Piece(t, "pointer", KeyboardMeshes.Box(new Vector3(1.6f * mm, r * 0.6f, 0.3f * mm)), white, new Vector3(0, r * 0.4f, -h - 0.1f * mm));
                PropJoints.Hull(t, "knob hull", PropJoints.Cylinder(r, -h, 0, 8), pm);
                com = new Vector3(0, 0, -h * 0.5f);
                inertia = new Vector3(mass * (3 * r * r + h * h) / 12f, mass * (3 * r * r + h * h) / 12f, mass * r * r * 0.5f);
                break;
            }
        }
        Part = PropJoints.Body(go, mass, com, inertia);
        Part.interpolation = RigidbodyInterpolation.Interpolate;
        Part.solverIterations = 32; Part.maxDepenetrationVelocity = 3f;     // Body's 0.1 m/s let a gripper's pads sink through the lever
        Part.useGravity = style == Style.Lever;   // the lever's weight acts on the valve; knobs are balanced
        var tick = PropJoints.Mat(template, tickColor, 0, 0.3f);
        // ticks round the knob for the detent positions / the range ends (printed on the panel)
        if (style != Style.Lever)
        {
            int n = detentStep > 0 ? Mathf.RoundToInt(rangeDeg / detentStep) + 1 : 2;
            for (int i = 0; i < n; i++)
            {
                float a = zeroDeg + dirSign * (n > 1 ? rangeDeg * i / (n - 1) : 0);
                var q = Quaternion.AngleAxis(-a, Vector3.forward);
                PropJoints.Piece(root, "tick", KeyboardMeshes.Box(new Vector3(1.2f * mm, 4 * mm, 0.2f * mm)), tick, q * new Vector3(0, r + 4 * mm, -0.1f * mm), q);
            }
        }
        // joint: built at the middle of the range with symmetric limits (Unity clamps twist limits to ±177°, and a symmetric range
        // doesn't depend on PhysX's twist sign), then turned to where it starts
        go.transform.localRotation = Quaternion.AngleAxis(-(zeroDeg + dirSign * rangeDeg * 0.5f), Vector3.forward);
        joint = PropJoints.Hinge(Part, null, -rangeDeg * 0.5f, rangeDeg * 0.5f);
        joint.rotationDriveMode = RotationDriveMode.XYAndZ;
        // (an interpolated body keeps its own pose: set both)
        go.transform.localRotation = Quaternion.AngleAxis(-(zeroDeg + dirSign * startDeg), Vector3.forward);
        Part.rotation = go.transform.rotation;
        Position = startDeg;
        state = StateWord();
    }

    void Start() { PropJoints.IgnoreMount(this, PropJoints.MountOf(transform)); MechSound.Add(this); }

    public void Turn(float torqueNm) { turning = true; turnNm = torqueNm; }
    public void ReleaseTurn() { turning = false; turnNm = 0; }
    int stillSteps;

    string StateWord()
    {
        if (style == Style.Lever) return Position > rangeDeg - 5 ? "open" : Position < 5 ? "closed" : "between";
        if (detentStep > 0) return "position " + Detent;
        return Mathf.RoundToInt(Position / rangeDeg * 10) * 10 + "%";
    }

    void FixedUpdate()
    {
        if (Part == null || PropJoints.Rest(Part, ref stillSteps, turning)) return;
        Vector3 ax = transform.forward;
        Vector3 zero = Quaternion.AngleAxis(-zeroDeg, ax) * transform.up;
        float p = dirSign * PropJoints.ClockwiseDeg(zero, Part.transform.up, ax);
        if (rangeDeg > 180 && p < -(360 - rangeDeg) * 0.5f) p += 360;   // ranges past half a turn: wrap in the gap
        Position = p;
        float dt = Time.fixedDeltaTime;
        float I = PropJoints.AxisInertia(Part, ax) + Part.mass * Vector3.ProjectOnPlane(Part.worldCenterOfMass - Part.position, ax).sqrMagnitude;
        float w = -Vector3.Dot(Part.angularVelocity, ax) * dirSign * Mathf.Rad2Deg;   // deg/s along the range
        float wr = w * Mathf.Deg2Rad;
        // torques along the range (N m): the hand, detent springs (PhysX adds the lever's weight and the friction)
        float hand = turning ? turnNm : 0;
        float detent = 0;
        if (detentStep > 0)
        {
            float target = Mathf.Clamp(Mathf.Round(Position / detentStep) * detentStep, 0, rangeDeg);
            float k = detentTorque / (detentStep * 0.25f * Mathf.Deg2Rad);   // full torque a quarter step off
            detent = Mathf.Clamp(PropJoints.ImplicitSpring((Position - target) * Mathf.Deg2Rad, wr, k, 0, I, dt, hand), -detentTorque, detentTorque);
        }
        bool stuck = Mathf.Abs(wr) < 0.02f;
        float limit = stuck && breakawayTorque > 0 ? breakawayTorque : frictionTorque;
        // friction is the joint's drive (as PropHinge), solved with the contacts: added as a torque it can't know what a gripper
        // pushes with this step, and the part crept under loads below breakaway
        if (limit != friction)
        {
            friction = limit;
            joint.angularXDrive = new JointDrive { positionSpring = 0, positionDamper = 1000f, maximumForce = limit };
        }
        Part.AddTorque(-ax * dirSign * (hand + detent), ForceMode.Force);

        string s = StateWord();
        if (s != state) { state = s; StateChanged?.Invoke(this, s); }
    }
}
