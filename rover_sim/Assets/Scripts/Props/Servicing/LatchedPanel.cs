using System;
using UnityEngine;

/// <summary>
/// The lander's latched hinged panel (URC 2027 1.d.ii "Undo a latch on a hinged panel of the lander and open the panel"). The rules
/// name no latch. The real lander's photo (URC 2025, claude/servicing.md) shows black L-handles on round red bases on a front panel,
/// so this is a quarter-turn L-handle cam latch; its sizes and torque are estimates.
/// Local frame: origin = the door's middle on the lander's front surface, +z = into the lander, +y = up. Hinge on the right edge (the
/// open door stands clear of the drawer), latch at the left; opens toward -z.
/// Latched: the lever lies along the panel, pointing at the hinge. A quarter turn (clockwise from the front) frees the door. Turned
/// back with the door open, the cam sticks out and the door won't shut.
/// </summary>
public class LatchedPanel : MonoBehaviour, IPropControl
{
    public string controlName = "panel";
    public Vector2 size = new Vector2(0.30f, 0.30f);
    public float maxOpen = 115f;
    [Header("Feel (estimates)")]
    [Tooltip("Hinge friction, N m.")] public float hingeFriction = 0.08f;
    [Tooltip("Turning the latch, N m (a compression latch on a soft gasket).")] public float latchFriction = 0.25f;
    public float leverLength = 0.075f;

    public Rigidbody Door { get; private set; }
    public Rigidbody Lever { get; private set; }
    /// <summary>Door angle and latch angle (0 = latched, 90 = free), deg.</summary>
    public float OpenDeg => hinge.Angle;
    public float LatchDeg => latch.Angle < 0 ? -latch.Angle : 0;
    public bool Latched => LatchDeg < 60f;
    public Vector3 HingeAxis => -transform.up;      // opening is positive about it
    public Vector3 HingePoint => transform.TransformPoint(HingeAt);
    public Vector3 LeverPivot => Lever.transform.position;
    public Vector3 LeverMid => leverSpace.TransformPoint(LeverAt + new Vector3(leverLength * 0.62f, 0, -0.034f));
    Vector3 HingeAt => new Vector3(size.x / 2 + 0.004f, 0, -0.005f);
    Vector3 LeverAt => new Vector3(-size.x / 2 + 0.045f, 0, -0.012f);

    public string ControlName => controlName;
    public float ControlPosition => OpenDeg * Mathf.Deg2Rad;
    public string ControlState => state;
    public event Action<IPropControl, string> StateChanged;
    string state = "latched";
    PropHinge hinge, latch;
    Transform leverSpace;
    bool holding;

    void Awake()
    {
        var pm = PropPart.Friction("Panel (painted sheet)", 0.4f, 0.35f);
        var plastic = PropPart.Friction("Latch (plastic)", 0.45f, 0.4f);
        var white = PropJoints.Mat(null, new Color(0.86f, 0.87f, 0.89f), 0.1f, 0.45f);
        var steel = PropJoints.Mat(null, new Color(0.66f, 0.67f, 0.68f), 0.8f, 0.55f);
        var red = PropJoints.Mat(null, new Color(0.75f, 0.08f, 0.06f), 0, 0.4f);
        var black = PropJoints.Mat(null, new Color(0.04f, 0.04f, 0.045f), 0, 0.4f);
        float w = size.x, h = size.y;

        // the part's +z = straight down: opening (free edge toward -z) is a positive turn about it
        var d = new PropPart(transform, "door", HingeAt, Quaternion.LookRotation(Vector3.down, Vector3.back), pm);
        d.Box("door (2 mm, folded edges)", new Vector3(0, 0, -0.007f), new Vector3(w, h, 0.010f), white, 2700f * 0.3f);
        d.Box("hinge leaf", new Vector3(w / 2 - 0.010f, 0, -0.0125f), new Vector3(0.020f, h * 0.9f, 0.001f), steel, 7850f, false);
        d.Rod("latch base", LeverAt, LeverAt + new Vector3(0, 0, -0.014f), 0.0185f, red, 1100f);
        Door = d.Finish();
        PropJoints.Piece(transform, "hinge barrel", PropJoints.Cylinder(0.004f, -h * 0.45f, h * 0.45f, 12), steel, HingeAt, Quaternion.Euler(90, 0, 0));
        hinge = new PropHinge(Door, null, 0, 0.5f, hingeFriction);

        // the lever: a hub and an arm standing off the door, turning about the door's normal
        var l = new PropPart(transform, "latch lever", LeverAt, Quaternion.identity, plastic);
        leverSpace = l.Space;
        l.Rod("hub", LeverAt + new Vector3(0, 0, -0.015f), LeverAt + new Vector3(0, 0, -0.041f), 0.011f, black, 1400f);
        l.Box("arm", LeverAt + new Vector3(leverLength * 0.5f, 0, -0.034f), new Vector3(leverLength, 0.014f, 0.014f), black, 1400f);
        l.Box("cam (behind the door)", LeverAt + new Vector3(-0.024f, 0, 0.016f), new Vector3(0.048f, 0.016f, 0.003f), steel, 7850f, false);
        Lever = l.Finish();
        latch = new PropHinge(Lever, Door, -90f, 0f, latchFriction);

        var push = Door.gameObject.AddComponent<PushPart>();
        push.partName = controlName; push.hand = 6f;
        push.Apply = f => { Door.WakeUp(); Door.AddForceAtPosition(Door.transform.TransformDirection(Quaternion.Inverse(Quaternion.LookRotation(Vector3.down, Vector3.back)) * Vector3.forward) * f, LeverPivot); };
        var turn = Lever.gameObject.AddComponent<TurnPart>();
        turn.partName = controlName + " latch"; turn.hand = latchFriction * 2;
        turn.Apply = t => { Lever.WakeUp(); latch.AddTorque(-t); };    // wheel up = undo (clockwise from the front)
    }

    void Start()
    {
        PropJoints.IgnoreMount(this, PropJoints.MountOf(transform));
        foreach (var a in Door.GetComponentsInChildren<Collider>()) foreach (var b in Lever.GetComponentsInChildren<Collider>()) Physics.IgnoreCollision(a, b);
    }

    void FixedUpdate()
    {
        CamLatch.Apply(hinge, Latched, maxOpen, 4f, ref holding);
        string s = holding ? "latched" : OpenDeg > 60f ? "open" : OpenDeg > 3f ? "ajar" : "unlatched";
        if (s != state) { state = s; StateChanged?.Invoke(this, s); }
    }
}
