using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// A panel-mounted 7-pin tubular pin tumbler cam lock (URC 2027 1.d.ii: take the <see cref="TubularKey"/> out of one lock, put it in
/// the other and turn it), with its 1 x 1 cm ArUco 4x4_50 tags by the corners of the keyhole (rules' figure: ids 1-4, 1 top-left,
/// 2 bottom-left, 3 bottom-right, 4 top-right). Built in code at run time.
/// Local frame: origin = the centre of the lock's face, +z = into the panel (the insertion direction), +y = up (the keyway notch).
///
/// How the key and lock work (claude/props.md has the numbers and which are estimates):
///   - Insertion: the key's tip has to reach the keyhole within the entry chamfer's capture (lateral offset, tilt, nib against the
///     notch). Then the lock holds the key on a joint (only along the axis, and about it when allowed) and the lock's face and
///     panel stop colliding with it. Otherwise the key's tip just hits the face.
///   - Pins: in the last <see cref="pinStroke"/> mm the seven pin springs push the key back out (<see cref="pinSpringRest"/> ..
///     <see cref="pinSpringFull"/> N). Bore friction <see cref="boreFriction"/> N. A released key rests pushed out by the stroke.
///   - Turning: only with the key pushed fully home (pins at the shear line, within <see cref="pinTolerance"/>), so a robot has
///     to hold it in while it turns. The plug turns <see cref="turnAngle"/> deg (<see cref="clockwise"/> seen from the front),
///     against <see cref="frictionTorque"/>; stops at both ends.
///   - Away from home the nib is behind the face: the key can't come out (cam locks: key removable at home only).
/// <see cref="Turned"/> (within 3 deg of the end) is the task's success. Events: <see cref="StateChanged"/>.
/// </summary>
public class TubularLock : MonoBehaviour, IPropControl
{
    public static readonly List<TubularLock> All = new List<TubularLock>();

    public string controlName = "lock";
    [Header("Lock (7-pin tubular cam lock, 7/8 in cylinder, 3/4 in hole)")]
    [Tooltip("Face (bezel) diameter, mm. Estimate: 7/8 in, as cam locks of this body size list.")]
    public float faceDiameter = 22.2f;
    [Tooltip("How far the bezel stands proud of the panel, mm. Estimate.")]
    public float bezelHeight = 2.5f;
    public float bodyDiameter = 19.05f, cylinderLength = 22.2f, camLength = 31.75f;
    [Tooltip("Keyway (annulus the barrel goes into): outer diameter, mm. Key 9.53 + clearance.")]
    public float keywayOuter = 9.9f;
    [Tooltip("Centre post diameter, mm. Key bore 7.93 - clearance.")]
    public float postDiameter = 7.6f;
    [Tooltip("Notch for the key's nib at 12 o'clock: width, mm. Estimate.")]
    public float notchWidth = 2.4f;

    [Header("Key in the lock (estimates)")]
    [Tooltip("How deep the key's tip goes when fully home, mm.")]
    public float fullDepth = 12f;
    [Tooltip("The pins push on the key over the last this many mm.")]
    public float pinStroke = 2.5f;
    [Tooltip("Total pin spring force where the pins meet the key / with the key fully home, N (7 light springs, ~0.05-0.1 N each).")]
    public float pinSpringRest = 0.35f, pinSpringFull = 0.7f;
    [Tooltip("Pins line up with the shear line within this of full depth, mm.")]
    public float pinTolerance = 0.25f;
    [Tooltip("Axial Coulomb friction of the barrel in the keyway, N.")]
    public float boreFriction = 0.25f;

    [Header("Capture (entry chamfer)")]
    [Tooltip("Lateral offset of the key's axis the chamfer still guides in, mm (0.5 mm chamfer + clearance).")]
    public float captureLateral = 0.6f;
    [Tooltip("Tilt the key may have and still go in, deg (jams beyond ~ clearance / engagement).")]
    public float captureTilt = 2.5f;
    [Tooltip("Nib angle off the notch that still goes in, deg ((notch - nib) / 2 at the nib's radius, plus the chamfer).")]
    public float captureNib = 6f;

    [Header("Plug")]
    public float turnAngle = 90f;
    public bool clockwise = true;
    [Tooltip("Turning friction of the plug and cam, N m. Estimate.")]
    public float frictionTorque = 0.05f;

    [Header("Tags by the keyhole (rules' figure)")]
    public int[] tagIds = { 1, 2, 3, 4 };
    public float tagSize = 0.01f;
    [Tooltip("Tag centres' offset from the keyhole along x and y, m (the figure: 1.66 tag sizes).")]
    public float tagOffset = 0.0166f;

    [Header("Set up")]
    [Tooltip("Key that starts in this lock (at home, resting on the pins).")]
    public TubularKey startKey;
    [Tooltip("Colliders the key passes through when it's in (the panel). Default: everything under the parent.")]
    public Transform mountRoot;
    public Material bezelMaterial, faceMaterial, darkMaterial, steelMaterial, paperMaterial;

    // ---- state ---------------------------------------------------------------------------------------------------------
    public TubularKey Key { get; private set; }
    /// <summary>Key tip depth below the face, mm (0 = at the face).</summary>
    public float DepthMm { get; private set; }
    /// <summary>Plug angle from home in the turning direction, deg.</summary>
    public float AngleDeg { get; private set; }
    public bool PinsSet => Key != null && DepthMm >= fullDepth - pinTolerance;
    public bool Turned => Key != null && AngleDeg >= turnAngle - 3f;
    public bool AtHome => AngleDeg < captureNib;
    public int Insertions { get; private set; }
    /// <summary>Last step's pin force, bore friction (N, + = in) and axial speed (m/s): for tests.</summary>
    public (float pins, float friction, float speed) DebugForces { get; private set; }

    public string ControlName => controlName;
    public float ControlPosition => AngleDeg * Mathf.Deg2Rad;
    public string ControlState => state;
    public event Action<IPropControl, string> StateChanged;

    string state = "empty";
    ConfigurableJoint joint;
    Collider[] lockColliders = new Collider[0], ignored = new Collider[0];
    Transform plug;
    bool limitedTurn, outerRange = true;
    const float OutLimit = -2.5f;   // mm: the joint lets the key out this far before it's released (released at -1.5)

    void OnEnable() { if (!All.Contains(this)) All.Add(this); }
    void OnDisable() => All.Remove(this);

    void Awake() => Build();

    void Start()
    {
        if (startKey != null)
        {
            Engage(startKey, fullDepth - pinStroke);
        }
        SetState();
        MechSound.Add(this);
    }

    // ---- building ------------------------------------------------------------------------------------------------------
    void Build()
    {
        var old = transform.Find("Generated (TubularLock)");
        if (old != null) Destroy(old.gameObject);
        var root = new GameObject("Generated (TubularLock)").transform;
        root.SetParent(transform, false);
        float mm = 0.001f;
        Material M(Material t, Color c, float metal, float smooth)
        {
            var m = t != null ? new Material(t) : new Material(Shader.Find("Standard"));
            m.color = c; m.SetFloat("_Metallic", metal); m.SetFloat("_Glossiness", smooth);
            return m;
        }
        // the figure: a dark bronze outer ring, a satin chrome face, black keyway with the pins, a chrome centre post
        var bronze = M(bezelMaterial, new Color(0.55f, 0.4f, 0.27f), 0.6f, 0.45f);
        var chrome = M(faceMaterial, new Color(0.8f, 0.83f, 0.88f), 0.55f, 0.4f);
        var dark = M(darkMaterial, new Color(0.03f, 0.03f, 0.03f), 0.2f, 0.3f);
        var steel = M(steelMaterial, new Color(0.7f, 0.7f, 0.7f), 0.6f, 0.45f);

        float rF = faceDiameter * 0.5f * mm, bh = bezelHeight * mm;
        Disc(root, "bezel (bronze ring)", rF, 0, bh, bronze, 40);
        Disc(root, "face (chrome)", rF * 0.82f, -0.00008f, 0, chrome, 40);
        Disc(root, "keyway (pins)", keywayOuter * 0.5f * mm, -0.00016f, 0, dark, 32);
        var notch = Piece(root, "notch", KeyboardMeshes.Box(new Vector3(notchWidth * mm, 1.6f * mm, 0.0002f)), dark);
        notch.localPosition = new Vector3(0, keywayOuter * 0.5f * mm + 0.6f * mm, -0.0001f);
        // pin tips round the keyway (7 pins: the 12 o'clock one is the notch's position, the rest spaced round)
        var pinMesh = Cylinder(0.75f * mm, 0, 0.0001f, 10);
        for (int i = 0; i < 7; i++)
        {
            float a = (90f + 360f / 7.5f * (i + 0.5f)) * Mathf.Deg2Rad;
            var p = Piece(root, "pin", pinMesh, steel);
            p.localPosition = new Vector3(Mathf.Cos(a), Mathf.Sin(a), 0) * (keywayOuter + postDiameter) * 0.25f * mm + Vector3.forward * 0.0006f;
        }
        // the plug: centre post with its slot, and the cam behind the panel; turns with the key
        plug = new GameObject("plug (turns)").transform;
        plug.SetParent(root, false);
        Disc(plug, "post", postDiameter * 0.5f * mm, -0.00024f, 0.0005f, chrome, 32);
        var slot = Piece(plug, "slot", KeyboardMeshes.Box(new Vector3(notchWidth * 0.8f * mm, 2.2f * mm, 0.0002f)), dark);
        slot.localPosition = new Vector3(0, postDiameter * 0.5f * mm - 1.0f * mm, -0.00034f);
        var cam = Piece(plug, "cam", KeyboardMeshes.Box(new Vector3(6 * mm, camLength * mm, 2 * mm)), steel);
        cam.localPosition = new Vector3(0, camLength * 0.5f * mm - 4 * mm, bh + cylinderLength * mm + 1.5f * mm);
        // the body behind the panel, with its nut
        Disc(root, "body", bodyDiameter * 0.5f * mm, bh, bh + cylinderLength * mm, steel, 24);
        var nut = Piece(root, "nut", KeyboardMeshes.Box(new Vector3(26 * mm, 26 * mm, 3 * mm)), steel);
        nut.localPosition = new Vector3(0, 0, bh + 6 * mm);

        // tags by the keyhole on the panel surface, image top up, facing out (-z)
        if (tagIds != null && tagIds.Length == 4)
        {
            var corners = new[] { new Vector2(-1, 1), new Vector2(-1, -1), new Vector2(1, -1), new Vector2(1, 1) };
            for (int i = 0; i < 4; i++)
            {
                var go = new GameObject($"ArUco {tagIds[i]}");
                go.SetActive(false);
                go.transform.SetParent(root, false);
                go.transform.localPosition = new Vector3(corners[i].x * tagOffset, corners[i].y * tagOffset, bh - 0.0002f);
                go.transform.localRotation = Quaternion.LookRotation(Vector3.up, Vector3.back);
                var t = go.AddComponent<ArucoTag>();
                t.id = tagIds[i]; t.size = tagSize; t.template = paperMaterial;
                go.SetActive(true);
            }
        }

        // contact: the bezel (a 16-point hull); the key's tip stops on it unless it's captured
        var hullGo = new GameObject("bezel hull");
        hullGo.transform.SetParent(root, false);
        var hull = hullGo.AddComponent<MeshCollider>();
        hull.sharedMesh = Cylinder(rF, 0, bh, 8); hull.convex = true;
        hull.sharedMaterial = new PhysicMaterial("Lock face") { staticFriction = 0.4f, dynamicFriction = 0.35f, frictionCombine = PhysicMaterialCombine.Average };
        lockColliders = new Collider[] { hull };
    }

    static Mesh Cylinder(float r, float z0, float z1, int seg) => PropGeometry.Loft(new[]
    {
        new PropGeometry.Section(new Vector3(0, 0, z0), Vector3.right, r, Vector3.up, r, 2),
        new PropGeometry.Section(new Vector3(0, 0, z1), Vector3.right, r, Vector3.up, r, 2),
    }, seg, "cylinder");

    static void Disc(Transform parent, string n, float r, float z0, float z1, Material m, int seg)
    {
        var mesh = Cylinder(r, z0, z1 > z0 ? z1 : z0 + 0.0001f, seg);
        mesh.RecalculateNormals();
        Piece(parent, n, mesh, m);
    }

    static Transform Piece(Transform parent, string n, Mesh mesh, Material m)
    {
        var go = new GameObject(n);
        go.transform.SetParent(parent, false);
        if (mesh.normals == null || mesh.normals.Length == 0) mesh.RecalculateNormals();
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        go.AddComponent<MeshRenderer>().sharedMaterial = m;
        return go.transform;
    }

    // ---- key in / out --------------------------------------------------------------------------------------------------
    Vector3 Face => transform.position;
    Vector3 AxisW => transform.forward;

    /// <summary>Key tip in the lock's frame (mm), the key's tilt off the axis and the nib's angle off the notch (deg).</summary>
    void Measure(TubularKey k, out Vector3 tipMm, out float tilt, out float nib)
    {
        tipMm = transform.InverseTransformPoint(k.Tip) * 1000f;
        tilt = Vector3.Angle(k.Axis, AxisW);
        Vector3 n = Vector3.ProjectOnPlane(k.NibDir, AxisW);
        nib = Vector3.SignedAngle(transform.up, n, AxisW);
    }

    void FixedUpdate()
    {
        if (Key == null) { TryCapture(); return; }
        if (joint == null || Key.Body == null) { Release(); return; }
        var body = Key.Body;
        Measure(Key, out var tip, out _, out float nibSigned);
        DepthMm = tip.z;
        float cw = -nibSigned;                       // + = clockwise seen from the front (looking along +z)
        float dir = clockwise ? 1f : -1f;
        AngleDeg = Mathf.Max(0, dir * cw);

        // out past the capture window (hysteresis: captured from -1 mm)
        if (DepthMm < -1.5f && AtHome && Vector3.Dot(body.velocity, AxisW) <= 0) { Release(); return; }

        // which way the plug may turn now
        bool canTurn = PinsSet || !AtHome;
        if (canTurn != limitedTurn) SetTurn(canTurn);
        // range along the axis: anywhere out to the face at home, held at the back of the face (nib behind it) when turned
        bool outer = AtHome;
        if (outer != outerRange) SetRange(outer);

        // forces along the axis: pin springs (at home only: turned, the pins sit on the plug's face), Coulomb bore friction
        float dt = Time.fixedDeltaTime, m = body.mass;
        float into = fullDepth - DepthMm;            // mm short of full
        float pins = 0;
        if (AtHome && into < pinStroke)
            pins = Mathf.Lerp(pinSpringFull, pinSpringRest, Mathf.Clamp01(into / pinStroke));
        float v = Vector3.Dot(body.velocity, AxisW);
        float known = -pins + Vector3.Dot(Physics.gravity, AxisW) * m + Key.HandForce;
        float fric = Mathf.Clamp(-m * v / dt - known, -boreFriction, boreFriction);
        body.AddForce(AxisW * (fric - pins), ForceMode.Force);
        DebugForces = (pins, fric, v);

        // plug friction about the axis (Coulomb, the torque that stops it this step at most)
        if (limitedTurn)
        {
            Vector3 ax = AxisW;
            float I = PropJoints.AxisInertia(body, ax);
            float w = -Vector3.Dot(body.angularVelocity, ax) * dir;   // rad/s in the turning direction
            float tq = Mathf.Clamp(-I * w / dt - Key.HandTorqueSigned * dir, -frictionTorque, frictionTorque);
            body.AddTorque(-ax * dir * tq, ForceMode.Force);
        }
        SetState();
    }

    void TryCapture()
    {
        foreach (var k in TubularKey.All)
        {
            if (k == null || k.InLock != null || k.Body == null) continue;
            Measure(k, out var tip, out float tilt, out float nib);
            // the tip at the face (approaching through the contact margin), on the axis within the chamfer, straight enough
            if (tip.z < -1f || tip.z > 0.8f) continue;
            if (new Vector2(tip.x, tip.y).magnitude > captureLateral) continue;
            if (tilt > captureTilt || Mathf.Abs(nib) > captureNib) continue;
            if (Vector3.Dot(k.Body.velocity, AxisW) < -0.05f) continue;   // backing away
            Engage(k, tip.z);   // where its tip is: snapping it to the face made a gripping hand pull it straight back out
            return;
        }
    }

    /// <summary>Put <paramref name="k"/> in the lock at <paramref name="depthMm"/>, nib on the notch, and hold it on the joint.</summary>
    public void Engage(TubularKey k, float depthMm)
    {
        if (Key != null || k == null || k.Body == null) return;
        Key = k; k.InLock = this;
        var body = k.Body;
        // the chamfer and the notch centre it: line it up exactly (moves it by at most the capture tolerances)
        Vector3 vAxial = AxisW * Vector3.Dot(body.velocity, AxisW);
        Vector3 pos = Face + AxisW * (depthMm * 0.001f);
        k.transform.SetPositionAndRotation(pos, transform.rotation);
        body.position = pos; body.rotation = transform.rotation;
        body.velocity = vAxial; body.angularVelocity = Vector3.zero;

        var root = mountRoot != null ? mountRoot : transform.parent != null ? transform.parent : transform;
        var list = new List<Collider>(lockColliders);
        foreach (var c in root.GetComponentsInChildren<Collider>())
            if (c.GetComponentInParent<TubularKey>() == null && !list.Contains(c)) list.Add(c);
        ignored = list.ToArray();
        foreach (var kc in k.Colliders) foreach (var c in ignored) if (kc != null && c != null) Physics.IgnoreCollision(kc, c, true);

        joint = k.gameObject.AddComponent<ConfigurableJoint>();
        joint.autoConfigureConnectedAnchor = false;
        var lockBody = GetComponentInParent<Rigidbody>();
        joint.connectedBody = lockBody;
        joint.axis = Vector3.forward; joint.secondaryAxis = Vector3.up;   // joint x = the key's axis
        joint.anchor = Vector3.zero;
        joint.xMotion = ConfigurableJointMotion.Limited;
        joint.yMotion = joint.zMotion = ConfigurableJointMotion.Locked;
        joint.angularYMotion = joint.angularZMotion = ConfigurableJointMotion.Locked;
        joint.angularXMotion = ConfigurableJointMotion.Locked;
        joint.projectionMode = JointProjectionMode.PositionAndRotation;
        joint.projectionDistance = 0.0005f; joint.projectionAngle = 1f;
        joint.enablePreprocessing = false;
        limitedTurn = false;
        SetRange(true);
        DepthMm = depthMm; AngleDeg = 0;
        Insertions++;
        Debug.Log($"[Lock] {controlName}: key {k.name} in ({depthMm:F1} mm)");
        SetState();
    }

    void SetRange(bool outer)
    {
        outerRange = outer;
        if (joint == null) return;
        if (!outer)
        {
            // turned: the nib is behind the face, the key can't come out: held where it is (it's within the pins' tolerance of home)
            Vector3 at = Face + AxisW * (Mathf.Clamp(DepthMm, fullDepth - 0.5f, fullDepth) * 0.001f);
            joint.connectedAnchor = joint.connectedBody != null ? joint.connectedBody.transform.InverseTransformPoint(at) : at;
            joint.xMotion = ConfigurableJointMotion.Locked;
            return;
        }
        joint.xMotion = ConfigurableJointMotion.Limited;
        // the linear limit is symmetric about the connected anchor: centre it on the allowed range of depths
        float lo = outer ? OutLimit : fullDepth - 0.5f, hi = fullDepth;
        float mid = (lo + hi) * 0.5f * 0.001f, half = (hi - lo) * 0.5f * 0.001f;
        Vector3 w = Face + AxisW * mid;
        joint.connectedAnchor = joint.connectedBody != null ? joint.connectedBody.transform.InverseTransformPoint(w) : w;
        // contact distance near the whole range: the key pushed home moves ~4 mm a step, a small one lets it run through the stop
        joint.linearLimit = new SoftJointLimit { limit = half, contactDistance = PropJoints.Always(hi - lo) * 0.001f };
    }

    void SetTurn(bool canTurn)
    {
        limitedTurn = canTurn;
        if (joint == null) return;
        if (!canTurn) { joint.angularXMotion = ConfigurableJointMotion.Locked; return; }
        // angle in the turning direction a: Unity rotation about +z = -a for clockwise. Twist = TwistSign x that
        float end = PropJoints.TwistSign * (clockwise ? -1f : 1f) * turnAngle;
        joint.angularXMotion = ConfigurableJointMotion.Limited;
        float cd = PropJoints.Always(turnAngle);
        joint.lowAngularXLimit = new SoftJointLimit { limit = Mathf.Min(0, end), contactDistance = cd };
        joint.highAngularXLimit = new SoftJointLimit { limit = Mathf.Max(0, end), contactDistance = cd };
    }

    void Release()
    {
        var k = Key;
        if (joint != null) Destroy(joint);
        joint = null;
        if (k != null)
        {
            foreach (var kc in k.Colliders) foreach (var c in ignored) if (kc != null && c != null) Physics.IgnoreCollision(kc, c, false);
            k.InLock = null;
            Debug.Log($"[Lock] {controlName}: key {k.name} out");
        }
        ignored = new Collider[0];
        Key = null; DepthMm = 0; limitedTurn = false;
        SetState();
    }

    void SetState()
    {
        string s = Key == null ? "empty" : Turned ? "turned" : AtHome ? (PinsSet ? "key home" : "key in") : "turning";
        if (s == state) return;
        state = s;
        StateChanged?.Invoke(this, s);
    }

    void LateUpdate()
    {
        if (plug == null) return;
        // the plug and cam turn with the key (shown from the key's interpolated pose)
        float a = 0;
        if (Key != null)
        {
            Vector3 n = Vector3.ProjectOnPlane(Key.NibDir, AxisW);
            a = Vector3.SignedAngle(transform.up, n, AxisW);
            a = clockwise ? Mathf.Clamp(a, -turnAngle, 0) : Mathf.Clamp(a, 0, turnAngle);
        }
        plug.localRotation = Quaternion.AngleAxis(a, Vector3.forward);
    }

    void OnDrawGizmos()
    {
        Gizmos.matrix = transform.localToWorldMatrix;
        Gizmos.color = new Color(0.8f, 0.6f, 0.3f);
        Gizmos.DrawWireCube(new Vector3(0, 0, bezelHeight * 0.0005f), new Vector3(faceDiameter, faceDiameter, bezelHeight) * 0.001f);
        Gizmos.DrawLine(Vector3.zero, Vector3.up * faceDiameter * 0.0006f);
    }
}
