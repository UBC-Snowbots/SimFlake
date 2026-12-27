using System;
using UnityEngine;

/// <summary>
/// PLACEHOLDER lander push button (URC 2027 1.d.ii "Push buttons": nothing else is specified). Modelled on a common 22 mm
/// industrial momentary push button (bezel ~30 mm, cap ~24 mm, ~4 mm stroke); force and travel numbers are estimates, change them
/// when the real lander's buttons are known. Built in code at run time.
/// Local frame: origin on the panel's surface, +z = into the panel (the press direction); the button stands out toward -z.
/// The cap is a Rigidbody on a slider joint, pushed back out by its spring (implicit, <see cref="PropJoints"/>); anything that
/// touches it presses it. <see cref="Down"/> closes at <see cref="actuation"/> and opens above <see cref="reset"/>.
/// </summary>
public class PushButton : MonoBehaviour, IPressable, IPropControl, IHandForce
{
    /// <summary>What a finger gives it (LMB), N: enough to bottom it.</summary>
    public float HandForce => 8f;
    public string controlName = "button";
    public Color capColor = new Color(0.1f, 0.55f, 0.2f);
    [Header("Size (mm, estimates: 22 mm industrial button)")]
    public float bezelOD = 30f, bezelProud = 5f, capDiameter = 24f, capProud = 3f;
    [Header("Switch (estimates)")]
    [Tooltip("Stroke, mm.")] public float travel = 4f;
    [Tooltip("Contact closes / opens at, mm.")] public float actuation = 2.5f, reset = 1.8f;
    [Tooltip("Spring force at the top / bottom of the stroke, N.")] public float forceTop = 2.5f, forceBottom = 5f;
    [Tooltip("Plunger friction, N.")] public float friction = 0.15f;
    public float capMass = 0.008f;
    public Material template;

    public Rigidbody Cap { get; private set; }
    public float TravelMm { get; private set; }
    public bool Down { get; private set; }
    public int Presses { get; private set; }
    public string PressName => controlName;
    public string ControlName => controlName;
    public float ControlPosition => TravelMm * 0.001f;
    public string ControlState => Down ? "pressed" : "released";
    public event Action<IPropControl, string> StateChanged;

    float pressN, fingerMass, lastFric; bool pressing;
    Vector3 topLocal;

    void Awake()
    {
        var old = transform.Find("Generated (PushButton)");
        if (old != null) Destroy(old.gameObject);
        var root = new GameObject("Generated (PushButton)").transform;
        root.SetParent(transform, false);
        float mm = 0.001f;
        var chrome = PropJoints.Mat(template, new Color(0.7f, 0.72f, 0.75f), 0.85f, 0.55f);
        var black = PropJoints.Mat(template, new Color(0.04f, 0.04f, 0.04f), 0.1f, 0.4f);
        var cap = PropJoints.Mat(template, capColor, 0f, 0.55f);
        // bezel ring: a chrome ring standing proud of the panel (render), 8 boxes round the cap (contact)
        float rB = bezelOD * 0.5f * mm, rC = capDiameter * 0.5f * mm, bp = bezelProud * mm;
        PropJoints.Piece(root, "bezel", PropJoints.Cylinder(rB, -bp, 0, 32), chrome);
        PropJoints.Piece(root, "bezel recess", PropJoints.Cylinder(rC + 0.6f * mm, -bp - 0.0002f, -bp + 0.001f, 32), black);
        var pm = new PhysicMaterial("Button") { staticFriction = 0.6f, dynamicFriction = 0.5f, frictionCombine = PhysicMaterialCombine.Average };
        for (int i = 0; i < 8; i++)
        {
            float a = i * 45f;
            var g = new GameObject("bezel box");
            g.transform.SetParent(root, false);
            g.transform.localRotation = Quaternion.Euler(0, 0, a);
            var bc = g.AddComponent<BoxCollider>();
            float w = (rB - rC) - 0.5f * mm;
            bc.center = new Vector3(0, rC + 0.5f * mm + w * 0.5f, -bp * 0.5f);
            bc.size = new Vector3(2 * rB * Mathf.Tan(22.5f * Mathf.Deg2Rad), w, bp);
            bc.sharedMaterial = pm;
        }
        // the cap: its top is capProud in front of the bezel; it goes travel mm in
        var capGo = new GameObject("cap");
        capGo.transform.SetParent(root, false);
        topLocal = new Vector3(0, 0, -bp - capProud * mm);
        capGo.transform.localPosition = topLocal;
        float capLen = capProud * mm + bp - 0.5f * mm;
        PropJoints.Piece(capGo.transform, "cap", PropJoints.Cylinder(rC, 0, capLen, 32), cap);
        PropJoints.Hull(capGo.transform, "cap hull", PropJoints.Cylinder(rC, 0, capLen, 8), pm);
        Cap = PropJoints.Body(capGo, capMass, new Vector3(0, 0, capLen * 0.5f), Vector3.one * capMass * rC * rC * 0.5f);
        Cap.interpolation = RigidbodyInterpolation.Interpolate;
        foreach (var c in root.GetComponentsInChildren<BoxCollider>())
            Physics.IgnoreCollision(c, capGo.GetComponentInChildren<Collider>());
        PropJoints.Slider(Cap, GetComponentInParent<Rigidbody>() is Rigidbody rb && rb != Cap ? rb : null, travel * mm);
    }

    void Start() { PropJoints.IgnoreMount(this, PropJoints.MountOf(transform)); MechSound.Add(this); }

    public void Press(float forceN, float fingerMassKg) { pressing = true; pressN = Mathf.Max(0, forceN); fingerMass = Mathf.Max(0, fingerMassKg); }
    public void ReleasePress() { pressing = false; pressN = 0; fingerMass = 0; }
    int stillSteps;

    void FixedUpdate()
    {
        if (Cap == null || PropJoints.Rest(Cap, ref stillSteps, pressing)) return;
        // the finger's mass rides on the cap while it pushes (as on the keyboard's keys)
        Cap.mass = capMass + (pressing ? fingerMass : 0);
        float dt = Time.fixedDeltaTime, m = Cap.mass;
        Vector3 ax = transform.forward;
        float x = Vector3.Dot(Cap.position - transform.TransformPoint(topLocal), ax);   // m, + = pressed in
        float v = Vector3.Dot(Cap.velocity, ax);
        TravelMm = x * 1000f;
        // spring: preload + rate, the rate part implicit (a stiff spring on an 8 g cap)
        float k = (forceBottom - forceTop) / Mathf.Max(travel * 0.001f, 1e-4f);
        float press = pressing ? pressN : 0;
        float ext = press - forceTop + Vector3.Dot(Physics.gravity, ax) * m + lastFric;
        float spring = -forceTop + PropJoints.ImplicitSpring(x, v, k, 0, m, dt, ext);
        float known = spring + press + Vector3.Dot(Physics.gravity, ax) * m;
        float fric = PropJoints.Coulomb(v, known, m, dt, friction);
        lastFric = fric;
        Cap.AddForce(ax * (spring + press + fric), ForceMode.Force);

        if (!Down && TravelMm >= actuation) { Down = true; Presses++; StateChanged?.Invoke(this, ControlState); }
        else if (Down && TravelMm < reset) { Down = false; StateChanged?.Invoke(this, ControlState); }
    }
}
