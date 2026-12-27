using System;
using UnityEngine;

/// <summary>
/// PLACEHOLDER lander toggle switch (URC 2027 1.d.ii "flip switches": nothing else is specified). A panel toggle with a bat
/// lever (25 mm, ±12° throw, over-centre spring); sizes and forces are estimates. Built in code at run time.
/// Local frame: origin on the panel's surface, +z = into the panel, +y = up. Lever up = on.
/// The lever is a Rigidbody on a hinge about local x; the over-centre spring pushes it toward whichever side it's on with
/// <see cref="flipTorque"/> (bang-bang: no stiffness, so it's stable on a 2.5 g lever). Anything pushing the lever across the
/// centre flips it. <see cref="Press"/> pushes the lever's tip toward the other side (LMB).
/// <see cref="guard"/>: a red flip-up cover over it, as on the real lander (photo URC 2022: ~47 mm tall). Hinged at the top, it clicks
/// open and shut; shut, the lever can't leave "off"; shutting it on a switch that is on pushes it off.
/// </summary>
public class ToggleSwitch : MonoBehaviour, IPressable, IPropControl, IHandForce
{
    /// <summary>What a finger gives it (LMB), N at the tip: half as much again as it takes.</summary>
    public float HandForce => 1.5f * flipTorque / (leverLength * 0.001f);
    public string controlName = "switch";
    [Header("Size (mm, estimates)")]
    public float leverLength = 25f, leverDiameter = 4.5f, bushingDiameter = 12f, bushingProud = 9f;
    [Header("Mechanism (estimates)")]
    [Tooltip("Lever throw each side of centre, deg.")] public float throwDeg = 12f;
    [Tooltip("Over-centre spring torque, N m (~6 N at the tip of a 25 mm lever; a catalogue panel toggle: 700 +- 250 gf).")] public float flipTorque = 0.15f;
    public float frictionTorque = 0.002f;
    public float leverMass = 0.0025f;
    public bool startOn;
    [Tooltip("A red flip-up cover over the lever.")] public bool guard;
    [Tooltip("How far the cover opens, deg.")] public float coverOpen = 105f;
    [Tooltip("The cover's over-centre spring, N m, and its hinge friction.")] public float coverSpring = 0.010f, coverFriction = 0.004f;
    public Material template;

    public Rigidbody Lever { get; private set; }
    /// <summary>Lever angle from centre, deg, + = up (on).</summary>
    public float AngleDeg { get; private set; }
    public bool On { get; private set; }
    public int Flips { get; private set; }
    public string PressName => controlName;
    public string ControlName => controlName;
    public float ControlPosition => AngleDeg * Mathf.Deg2Rad;
    public string ControlState => On ? "on" : "off";
    public event Action<IPropControl, string> StateChanged;

    /// <summary>The guard's body and how far it is open, deg (0 = shut, <see cref="coverOpen"/> = up). Without a guard: null, up.</summary>
    public Rigidbody Cover { get; private set; }
    public float CoverDeg => cover != null ? cover.Angle : coverOpen;
    /// <summary>The middle of the cover's lower edge, where a finger lifts it (world).</summary>
    public Vector3 CoverLip => coverSpace.TransformPoint(new Vector3(0, -0.024f, -0.022f));
    public Vector3 CoverHinge => transform.TransformPoint(CoverAt);
    const float LeverInertia = 2e-5f;
    const float CoverClear = 40f, CoverPushes = 25f;
    static readonly Vector3 CoverAt = new Vector3(0, 0.022f, -0.006f);
    PropHinge cover; Transform coverSpace; ConfigurableJoint leverJoint; bool blocked; float coverDir = 1, lastPush = -1;

    float pressN, pushDir; bool pressing;
    float pivotZ;

    void Awake()
    {
        var old = transform.Find("Generated (ToggleSwitch)");
        if (old != null) Destroy(old.gameObject);
        var root = new GameObject("Generated (ToggleSwitch)").transform;
        root.SetParent(transform, false);
        float mm = 0.001f;
        var chrome = PropJoints.Mat(template, new Color(0.72f, 0.73f, 0.75f), 0.9f, 0.6f);
        // bushing and nut on the panel
        PropJoints.Piece(root, "nut", PropJoints.Cylinder(bushingDiameter * 0.75f * mm, -2.5f * mm, 0, 6), chrome);
        PropJoints.Piece(root, "bushing", PropJoints.Cylinder(bushingDiameter * 0.5f * mm, -bushingProud * mm, 0, 24), chrome);
        var pm = new PhysicMaterial("Switch") { staticFriction = 0.5f, dynamicFriction = 0.4f, frictionCombine = PhysicMaterialCombine.Average };
        PropJoints.Hull(root, "bushing hull", PropJoints.Cylinder(bushingDiameter * 0.5f * mm, -bushingProud * mm, 0, 8), pm);
        // the lever pivots inside the bushing; its local z = the switch's x (the hinge axis), its local x = out of the panel
        pivotZ = -bushingProud * mm + 3f * mm;
        var lv = new GameObject("lever");
        lv.transform.SetParent(root, false);
        lv.transform.localPosition = new Vector3(0, 0, pivotZ);
        lv.transform.localRotation = Quaternion.LookRotation(Vector3.right, Vector3.up);
        float L = leverLength * mm, r = leverDiameter * 0.5f * mm;
        var bat = PropGeometry.Loft(new[]
        {
            new PropGeometry.Section(Vector3.zero, Vector3.up, r, Vector3.forward, r, 2),
            new PropGeometry.Section(new Vector3(L, 0, 0), Vector3.up, r * 0.8f, Vector3.forward, r * 0.8f, 2),
        }, 16, "bat");
        bat.RecalculateNormals();
        PropJoints.Piece(lv.transform, "bat", bat, chrome);
        PropJoints.Piece(lv.transform, "ball", PropJoints.Cylinder(r * 1.25f, -r, r, 16), chrome, new Vector3(L, 0, 0), Quaternion.Euler(0, 90, 0));
        var bc = lv.AddComponent<CapsuleCollider>();
        bc.direction = 0; bc.radius = r * 1.1f; bc.height = L; bc.center = new Vector3(L * 0.6f, 0, 0);
        bc.sharedMaterial = pm;
        // far more inertia than 2.5 g has (5e-7): what a body passes on in a step is at most inertia x its top speed (200 rad/s), so the real
        // lever gave a gripper a seventh of its spring. It still flips in ~15 ms.
        Lever = PropJoints.Body(lv, leverMass, new Vector3(L * 0.5f, 0, 0), new Vector3(leverMass * r * r * 0.5f, LeverInertia, LeverInertia));
        Lever.interpolation = RigidbodyInterpolation.Interpolate;
        Lever.maxDepenetrationVelocity = 3f; Lever.solverIterations = 32;       // the defaults (0.1 m/s) let it sink through a pad that pushes it
        foreach (var c in root.GetComponentsInChildren<MeshCollider>()) Physics.IgnoreCollision(c, bc);
        leverJoint = PropJoints.Hinge(Lever, null, -throwDeg, throwDeg);
        // start on one side (after the joint: its zero is the centre)
        lv.transform.localRotation = Quaternion.AngleAxis(startOn ? throwDeg : -throwDeg, Vector3.right) * Quaternion.LookRotation(Vector3.right, Vector3.up);
        Lever.rotation = lv.transform.rotation;
        On = startOn;
        if (guard) BuildCover(root);
    }

    void BuildCover(Transform root)
    {
        var red = PropJoints.Mat(template, new Color(0.78f, 0.07f, 0.05f), 0, 0.5f);
        // opening (the lower edge toward -z and up) is positive about +x
        var c = new PropPart(root, "cover", CoverAt, Quaternion.LookRotation(Vector3.right, Vector3.up), PropPart.Friction("Switch cover", 0.5f, 0.4f));
        coverSpace = c.Space;
        var prof = new[] { new Vector2(0.022f, -0.002f), new Vector2(0.022f, -0.014f), new Vector2(-0.008f, -0.038f), new Vector2(-0.024f, -0.038f), new Vector2(-0.024f, -0.003f) };
        c.Prism("cover", Array.ConvertAll(prof, q => new Vector3(-0.010f, q.x, q.y)), Array.ConvertAll(prof, q => new Vector3(0.010f, q.x, q.y)), red, 1100f * 0.35f);   // a shell
        Cover = c.Finish();
        cover = new PropHinge(Cover, null, 0, coverOpen, coverFriction);
        foreach (var a in Cover.GetComponentsInChildren<Collider>()) foreach (var b in root.GetComponentsInChildren<Collider>()) if (a != b) Physics.IgnoreCollision(a, b);
        var push = Cover.gameObject.AddComponent<PushPart>();
        push.partName = controlName + " cover"; push.hand = 2f;
        // a push flips it over to its other side, a pull opens it
        push.Apply = f =>
        {
            if (Time.fixedTime - lastPush > 0.1f) coverDir = f < 0 || CoverDeg < 50f ? 1 : -1;
            lastPush = Time.fixedTime;
            PushCover(coverDir * Mathf.Abs(f) * 0.03f);
        };
    }

    /// <summary>A finger's torque on the cover, N m, + = open.</summary>
    public void PushCover(float nm) { if (Cover == null) return; Cover.WakeUp(); cover.AddTorque(nm); }

    /// <summary>The cover's click, and what it does to the lever. Returns true while it pushes the lever off.</summary>
    bool StepCover()
    {
        if (cover == null) return false;
        float a = CoverDeg;
        bool stop = !On && a < CoverClear;
        if (stop != blocked)
        {
            blocked = stop;
            PropJoints.SetHingeLimits(leverJoint, -throwDeg, stop ? -throwDeg + 1f : throwDeg);
            Lever.WakeUp(); stillSteps = 0;
        }
        if (!Cover.IsSleeping() && a > 1f && a < coverOpen - 1f)
        {
            float t = a < 50f ? -coverSpring : coverSpring;
            if (On && a < CoverClear) t += 0.06f * Mathf.Clamp01((CoverClear - a) / (CoverClear - CoverPushes));   // the lever in its way
            cover.AddTorque(t);
        }
        return On && a < CoverPushes;
    }

    void Start() { PropJoints.IgnoreMount(this, PropJoints.MountOf(transform)); MechSound.Add(this); }

    // a push goes toward the side the lever isn't on when the push starts (latched: re-aimed every step it fights itself past centre)
    public void Press(float forceN, float fingerMassKg)
    {
        if (!pressing) pushDir = AngleDeg >= 0 ? -1 : 1;
        pressing = true; pressN = Mathf.Max(0, forceN);
    }
    public void ReleasePress() { pressing = false; pressN = 0; }
    int stillSteps;

    void FixedUpdate()
    {
        if (Lever == null) return;
        bool pushedOff = StepCover();
        if (PropJoints.Rest(Lever, ref stillSteps, pressing || pushedOff)) return;
        Vector3 hinge = transform.right;
        Vector3 dir = Lever.transform.right;                 // lever direction (out of the panel at centre)
        AngleDeg = Vector3.SignedAngle(-transform.forward, Vector3.ProjectOnPlane(dir, hinge), hinge);   // + = toward +y
        float dt = Time.fixedDeltaTime;
        float I = PropJoints.AxisInertia(Lever, hinge) + Lever.mass * Mathf.Pow(Vector3.Distance(Lever.worldCenterOfMass, Lever.position), 2);
        float w = Vector3.Dot(Lever.angularVelocity, hinge);
        // positive rotation about +x takes the lever (pointing -z) toward +y: same sense as AngleDeg
        float spring = Mathf.Abs(AngleDeg) < 0.3f ? 0 : Mathf.Sign(AngleDeg) * flipTorque;
        float press = 0;
        if (pressing) press = pushDir * pressN * leverLength * 0.001f;
        if (pushedOff) press = -2f * flipTorque;
        float fric = PropJoints.Coulomb(w, spring + press, I, dt, frictionTorque);
        Lever.AddTorque(hinge * (spring + press + fric), ForceMode.Force);

        bool on = AngleDeg > 0;
        if (on != On) { On = on; Flips++; StateChanged?.Invoke(this, ControlState); }
    }
}
