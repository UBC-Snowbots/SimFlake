using System;
using UnityEngine;

/// <summary>
/// The lander's latched hinged panel (URC 2027 1.d.ii "Undo a latch on a hinged panel of the lander and open the panel"). The rules
/// name no latch. A photo of the real lander (URC 2022, claude/servicing.md) shows its door: 385 x 287 mm, hinged on the left, and over
/// its right edge a silver lever latch, a flat bar ~11 cm long lying along the door with its keeper on the frame. The sizes are measured
/// there (~5-10 %); that the bar swings out (a draw latch) and what it takes are our reading of it.
/// Local frame: origin = the door's middle on the lander's surface, +z = into the lander, +y = up. Opens toward -z.
/// Latched: the bar lies along the door, pointing at the hinge. Its free end pulled out (past 60 deg) lets go of the keeper, and the
/// same pull then swings the door. Folded back with the door open, its hook meets the keeper and the door won't shut.
/// </summary>
public class LatchedPanel : MonoBehaviour, IPropControl
{
    public string controlName = "panel";
    public Vector2 size = new Vector2(0.385f, 0.287f);
    public float maxOpen = 115f;
    [Header("Feel (estimates)")]
    [Tooltip("Hinge friction, N m.")] public float hingeFriction = 0.08f;
    [Tooltip("Swinging the latch's lever, N m.")] public float latchFriction = 0.25f;
    public float leverLength = 0.112f;

    public Rigidbody Door { get; private set; }
    public Rigidbody Lever { get; private set; }
    /// <summary>Door angle and latch angle (0 = latched, flat on the door; 90 = standing out, free), deg.</summary>
    public float OpenDeg => hinge.Angle;
    public float LatchDeg => Mathf.Max(0, latch.Angle);
    public bool Latched => LatchDeg < 60f;
    /// <summary>Opening the door is positive about it; swinging the lever out is positive about its opposite.</summary>
    public Vector3 HingeAxis => transform.up;
    public Vector3 HingePoint => transform.TransformPoint(HingeAt);
    public Vector3 LeverPivot => Lever.transform.position;
    public Vector3 LeverMid => leverSpace.TransformPoint(LeverAt + new Vector3(-leverLength * 0.65f, 0, LeverZ));
    Vector3 HingeAt => new Vector3(-size.x / 2 - 0.004f, 0, -0.005f);
    Vector3 LeverAt => new Vector3(size.x / 2 - 0.022f, -0.003f, -0.024f);
    const float LeverZ = -0.012f, BarH = 0.018f;

    public string ControlName => controlName;
    public float ControlPosition => OpenDeg * Mathf.Deg2Rad;
    public string ControlState => state;
    public event Action<IPropControl, string> StateChanged;
    string state = "latched";
    PropHinge hinge, latch;
    Transform leverSpace, doorSpace;
    bool holding;

    void Awake()
    {
        var pm = PropPart.Friction("Panel (painted sheet)", 0.4f, 0.35f);
        var metal = PropPart.Friction("Latch (zinc plated)", 0.4f, 0.35f);
        var white = PropJoints.Mat(null, new Color(0.86f, 0.87f, 0.89f), 0.1f, 0.45f);
        var steel = PropJoints.Mat(null, new Color(0.76f, 0.77f, 0.78f), 0.35f, 0.5f);
        float w = size.x, h = size.y;

        // the part's +z = straight up: opening (the free right edge toward -z) is a positive turn about it
        var d = new PropPart(transform, "door", HingeAt, Quaternion.LookRotation(Vector3.up, Vector3.back), pm);
        d.Box("door (2 mm, folded edges)", new Vector3(0, 0, -0.007f), new Vector3(w, h, 0.010f), white, 2700f * 0.3f);
        d.Box("hinge leaf", new Vector3(-w / 2 + 0.010f, 0, -0.0125f), new Vector3(0.020f, h * 0.9f, 0.001f), steel, 7850f, false);
        foreach (float k in new[] { -1f, 1f })        // the lever's bracket on the door: two ears round its hub
            d.Box("latch ear", LeverAt + new Vector3(0, k * 0.0165f, 0.003f), new Vector3(0.020f, 0.004f, 0.020f), steel, 7850f);
        Door = d.Finish(); doorSpace = d.Space;
        PropJoints.Piece(transform, "hinge barrel", PropJoints.Cylinder(0.004f, -h * 0.45f, h * 0.45f, 12), steel, HingeAt, Quaternion.Euler(90, 0, 0));
        hinge = new PropHinge(Door, null, 0, 0.5f, hingeFriction);

        // the keeper on the frame, past the door's edge
        PropJoints.Piece(transform, "keeper", KeyboardMeshes.Box(new Vector3(0.022f, 0.036f, 0.003f)), steel, new Vector3(w / 2 + 0.018f, LeverAt.y, -0.0015f));
        PropJoints.Piece(transform, "keeper hook", KeyboardMeshes.Box(new Vector3(0.004f, 0.026f, 0.022f)), steel, new Vector3(w / 2 + 0.014f, LeverAt.y, -0.013f));

        // the lever: a hub between the ears and a flat bar, turning about the door's vertical; +z down, so out is positive
        var l = new PropPart(transform, "latch lever", LeverAt, Quaternion.LookRotation(Vector3.down, Vector3.back), metal);
        leverSpace = l.Space;
        l.Rod("hub", LeverAt + new Vector3(0, -0.014f, 0), LeverAt + new Vector3(0, 0.014f, 0), 0.006f, steel, 7850f, false);
        l.Box("root", LeverAt + new Vector3(-0.006f, 0, LeverZ / 2), new Vector3(0.016f, BarH, 0.016f), steel, 7850f * 0.5f);
        l.Box("bar", LeverAt + new Vector3(-leverLength / 2, 0, LeverZ), new Vector3(leverLength, BarH, 0.006f), steel, 7850f);
        l.Box("claw (to the keeper)", LeverAt + new Vector3(0.020f, 0, -0.004f), new Vector3(0.040f, 0.012f, 0.003f), steel, 7850f, false);
        Lever = l.Finish();
        latch = new PropHinge(Lever, Door, 0f, 120f, latchFriction);

        var push = Door.gameObject.AddComponent<PushPart>();
        push.partName = controlName; push.hand = 6f;
        push.Apply = f => { Door.WakeUp(); Door.AddForceAtPosition(doorSpace.forward * f, LeverPivot); };
        var turn = Lever.gameObject.AddComponent<TurnPart>();
        turn.partName = controlName + " latch"; turn.hand = latchFriction * 2;
        turn.Apply = t => { Lever.WakeUp(); latch.AddTorque(t); };    // wheel up = undo (swing it out)
    }

    void Start()
    {
        PropJoints.IgnoreMount(this, PropJoints.MountOf(transform));
        MechSound.Add(this);
        foreach (var a in Door.GetComponentsInChildren<Collider>()) foreach (var b in Lever.GetComponentsInChildren<Collider>()) Physics.IgnoreCollision(a, b);
    }

    void FixedUpdate()
    {
        CamLatch.Apply(hinge, Latched, maxOpen, 4f, ref holding);
        string s = holding ? "latched" : OpenDeg > 60f ? "open" : OpenDeg > 3f ? "ajar" : "unlatched";
        if (s != state) { state = s; StateChanged?.Invoke(this, s); }
    }
}
