using System;
using UnityEngine;

/// <summary>
/// PLACEHOLDER lander toggle switch (URC 2027 1.d.ii "flip switches": nothing else is specified). A panel toggle with a bat
/// lever (25 mm, ±12° throw, over-centre spring); sizes and forces are estimates. Built in code at run time.
/// Local frame: origin on the panel's surface, +z = into the panel, +y = up. Lever up = on.
/// The lever is a Rigidbody on a hinge about local x; the over-centre spring pushes it toward whichever side it's on with
/// <see cref="flipTorque"/> (bang-bang: no stiffness, so it's stable on a 2.5 g lever). Anything pushing the lever across the
/// centre flips it. <see cref="Press"/> pushes the lever's tip toward the other side (LMB).
/// </summary>
public class ToggleSwitch : MonoBehaviour, IPressable, IPropControl
{
    public string controlName = "switch";
    [Header("Size (mm, estimates)")]
    public float leverLength = 25f, leverDiameter = 4.5f, bushingDiameter = 12f, bushingProud = 9f;
    [Header("Mechanism (estimates)")]
    [Tooltip("Lever throw each side of centre, deg.")] public float throwDeg = 12f;
    [Tooltip("Over-centre spring torque, N m (~1.6 N at the tip of a 25 mm lever).")] public float flipTorque = 0.04f;
    public float frictionTorque = 0.002f;
    public float leverMass = 0.0025f;
    public bool startOn;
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
        Lever = PropJoints.Body(lv, leverMass, new Vector3(L * 0.5f, 0, 0), new Vector3(leverMass * r * r * 0.5f, leverMass * L * L / 12f, leverMass * L * L / 12f));
        Lever.interpolation = RigidbodyInterpolation.Interpolate;
        foreach (var c in root.GetComponentsInChildren<MeshCollider>()) Physics.IgnoreCollision(c, bc);
        PropJoints.Hinge(Lever, null, -throwDeg, throwDeg);
        // start on one side (after the joint: its zero is the centre)
        lv.transform.localRotation = Quaternion.AngleAxis(startOn ? throwDeg : -throwDeg, Vector3.right) * Quaternion.LookRotation(Vector3.right, Vector3.up);
        Lever.rotation = lv.transform.rotation;
        On = startOn;
    }

    void Start() => PropJoints.IgnoreMount(this, PropJoints.MountOf(transform));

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
        if (Lever == null || PropJoints.Rest(Lever, ref stillSteps, pressing)) return;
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
        float fric = PropJoints.Coulomb(w, spring + press, I, dt, frictionTorque);
        Lever.AddTorque(hinge * (spring + press + fric), ForceMode.Force);

        bool on = AngleDeg > 0;
        if (on != On) { On = on; Flips++; StateChanged?.Invoke(this, ControlState); }
    }
}
