using UnityEngine;

/// <summary>
/// Helpers for small props on joints (buttons, switches, knobs, the valve, a key in a lock): a part slides or turns on a
/// ConfigurableJoint to its panel, and its springs and friction are forces we add every physics step.
///   - <see cref="ImplicitSpring"/>: a spring-damper solved implicitly. Small parts have tiny inertia (a knob ~1e-6 kg m²), so a
///     detent spring added explicitly is unstable at the 5 ms step (omega x dt > 2). The implicit form is stable at any stiffness.
///   - <see cref="Coulomb"/>: dry friction that sticks (the force that stops the part this step, up to the limit) or slides.
///   - <see cref="Slider"/>, <see cref="Hinge"/>: the joints. Slider: joint x = the part's local +z (press direction), limits
///     [0, travel] from where the part is built. Hinge: turns about the part's local +z, limits [lo, hi] deg in Unity's positive
///     sense about +z (counter-clockwise seen looking along +z).
/// </summary>
public static class PropJoints
{
    /// <summary>Force (or torque) of a spring k and damper c at displacement x (from its rest) and rate v, solved implicitly for a
    /// part of mass (or inertia) m over dt, with the other forces <paramref name="fExt"/> acting on it this step (without them a
    /// spring holding a static load reads 1 + k dt²/m too soft: ~3x on an 8 g button cap). Opposes x.</summary>
    public static float ImplicitSpring(float x, float v, float k, float c, float m, float dt, float fExt = 0)
    {
        m = Mathf.Max(m, 1e-9f);
        return -(k * x + (k * dt + c) * (v + dt * fExt / m)) / (1f + (k * dt * dt + c * dt) / m);
    }

    /// <summary>Joint limits' contact distance: both stops always in the solver. PhysX only enforces a limit within this distance
    /// of it at the start of a step; a light part pushed hard (a button cap, a spun knob) crosses its whole range in one step,
    /// so a distance under the range let it run through the far stop (16.7 mm on a 4 mm button).</summary>
    public static float Always(float range) => range * 1.05f;

    /// <summary>Coulomb friction: whatever stops the part this step (rate v, other known forces 'known'), up to ±limit.</summary>
    public static float Coulomb(float v, float known, float m, float dt, float limit)
        => Mathf.Clamp(-m * v / dt - known, -limit, limit);

    /// <summary>Lets a sprung part sleep while it rests. Its spring and friction are forces added every step, and an added force
    /// wakes the body, so without this PhysX never puts it to sleep: every key, button, lever and knob was simulated at 200 Hz
    /// (16 solver iterations each) even with nothing near it (97 bodies awake on the URC site, 2026-12-03). After
    /// <see cref="RestSteps"/> still steps without being operated the body is put to sleep; the caller skips its step while it
    /// sleeps (asleep it has no forces, gravity included, so it stays where it is). Only when the body it's jointed to is fixed
    /// or asleep (see below). PhysX wakes it when something touches it or
    /// the body it's jointed to moves; operating it (a press / turn from the mouse) wakes it here. Returns true = skip this step.</summary>
    public static bool Rest(Rigidbody b, ref int stillSteps, bool operated)
    {
        if (!SleepWhenIdle) return false;
        if (operated) { stillSteps = 0; if (b.IsSleeping()) b.WakeUp(); return false; }
        if (b.IsSleeping()) return true;
        // still = below 0.5 mm/s and 0.05 rad/s (a part held against its stop by its spring sits at ~0)
        if (b.velocity.sqrMagnitude < 0.0005f * 0.0005f && b.angularVelocity.sqrMagnitude < 0.05f * 0.05f)
        {
            // ...but only if what it's jointed to is fixed or asleep. A part on an awake dynamic body (the Warehouse's loose
            // bench keyboard) is in that body's island: PhysX wakes it again at once, and it would get a step of gravity with
            // no spring (keys sagged, chattered and stuck down). Such parts keep stepping until their board sleeps.
            if (++stillSteps >= RestSteps && AnchorQuiet(b))
            {
                // ...and not while something awake is at it, a gripper or a fingertip about to press (see PropTouch)
                if (!b.TryGetComponent(out PropTouch touch)) { b.gameObject.AddComponent<PropTouch>(); stillSteps = 0; return false; }
                if (touch.Touched) { stillSteps = 0; return false; }
                b.Sleep(); return true;
            }
        }
        else stillSteps = 0;
        return false;
    }
    public const int RestSteps = 10;

    static bool AnchorQuiet(Rigidbody b)
    {
        var j = b.GetComponent<Joint>();
        var to = j != null ? j.connectedBody : null;
        return to == null || to.isKinematic || to.IsSleeping();
    }
    /// <summary>Off with <c>--no-prop-sleep</c> (A/B tests: parts then step every physics step, as before 2026-12-03).</summary>
    public static readonly bool SleepWhenIdle = System.Array.IndexOf(System.Environment.GetCommandLineArgs(), "--no-prop-sleep") < 0;

    /// <summary>Moment of inertia of a body about a world axis through its centre of mass.</summary>
    public static float AxisInertia(Rigidbody b, Vector3 axisWorld)
    {
        Vector3 a = Quaternion.Inverse(b.rotation * b.inertiaTensorRotation) * axisWorld.normalized;
        Vector3 I = b.inertiaTensor;
        return I.x * a.x * a.x + I.y * a.y * a.y + I.z * a.z * a.z;
    }

    /// <summary>A prismatic joint on <paramref name="part"/> along its local +z, from where it is now (0) to +travel (m).</summary>
    public static ConfigurableJoint Slider(Rigidbody part, Rigidbody to, float travel)
    {
        var j = part.gameObject.AddComponent<ConfigurableJoint>();
        j.autoConfigureConnectedAnchor = false;
        j.connectedBody = to;
        j.axis = Vector3.forward; j.secondaryAxis = Vector3.up;
        j.xMotion = ConfigurableJointMotion.Limited;
        j.yMotion = j.zMotion = ConfigurableJointMotion.Locked;
        j.angularXMotion = j.angularYMotion = j.angularZMotion = ConfigurableJointMotion.Locked;
        // the limit is symmetric about the anchor: anchor at mid-travel
        float half = travel * 0.5f;
        Vector3 mid = part.transform.position + part.transform.forward * half;
        j.anchor = Vector3.zero;
        j.connectedAnchor = to != null ? to.transform.InverseTransformPoint(mid) : mid;
        j.linearLimit = new SoftJointLimit { limit = half, contactDistance = Always(travel) };
        j.projectionMode = JointProjectionMode.PositionAndRotation;
        j.projectionDistance = 0.0002f; j.projectionAngle = 0.5f;
        j.enablePreprocessing = false;
        return j;
    }

    /// <summary>PhysX's twist sign relative to Unity's positive rotation about the joint's x axis: opposite (measured by
    /// --lander-test: with +1 every one-sided range was mirrored, knobs turned the wrong way and the lock's plug wouldn't turn).</summary>
    public const float TwistSign = -1f;

    /// <summary>A moving part doesn't collide with the panel it's mounted through (a button's plunger goes into its hole, a knob
    /// sits on the panel): ignore every collider under <paramref name="mount"/> that isn't the part's own.</summary>
    public static void IgnoreMount(Component part, Transform mount)
    {
        if (mount == null) return;
        var own = part.GetComponentsInChildren<Collider>();
        foreach (var c in mount.GetComponentsInChildren<Collider>())
        {
            if (System.Array.IndexOf(own, c) >= 0 || c.GetComponentInParent<Rigidbody>() != null && c.attachedRigidbody != null && !c.attachedRigidbody.isKinematic) continue;
            foreach (var o in own) Physics.IgnoreCollision(o, c, true);
        }
    }

    /// <summary>The mount of a control: the nearest ancestor holding a <see cref="LanderRos"/>, else the parent.</summary>
    public static Transform MountOf(Transform t)
    {
        var r = t.GetComponentInParent<LanderRos>();
        return r != null ? r.transform : t.parent;
    }

    /// <summary>A hinge on <paramref name="part"/> about its local +z through its origin, limits in Unity's positive sense (deg) from
    /// where it is now. A full turn or more: free.</summary>
    public static ConfigurableJoint Hinge(Rigidbody part, Rigidbody to, float loDeg, float hiDeg)
    {
        var j = part.gameObject.AddComponent<ConfigurableJoint>();
        j.autoConfigureConnectedAnchor = false;
        j.connectedBody = to;
        j.axis = Vector3.forward; j.secondaryAxis = Vector3.up;
        j.anchor = Vector3.zero;
        Vector3 at = part.transform.position;
        j.connectedAnchor = to != null ? to.transform.InverseTransformPoint(at) : at;
        j.xMotion = j.yMotion = j.zMotion = ConfigurableJointMotion.Locked;
        j.angularYMotion = j.angularZMotion = ConfigurableJointMotion.Locked;
        SetHingeLimits(j, loDeg, hiDeg);
        j.projectionMode = JointProjectionMode.PositionAndRotation;
        j.projectionDistance = 0.0002f; j.projectionAngle = 0.5f;
        j.enablePreprocessing = false;
        return j;
    }

    public static void SetHingeLimits(ConfigurableJoint j, float loDeg, float hiDeg)
    {
        if (hiDeg - loDeg >= 354f) { j.angularXMotion = ConfigurableJointMotion.Free; return; }
        if (loDeg < -177f || hiDeg > 177f) Debug.LogWarning($"[PropJoints] {j.name}: twist limits {loDeg}..{hiDeg} deg past Unity's ±177: build the part at the middle of its range");
        float a = TwistSign * loDeg, b = TwistSign * hiDeg;
        j.angularXMotion = ConfigurableJointMotion.Limited;
        float cd = Mathf.Min(Always(Mathf.Abs(b - a)), 170f);
        j.lowAngularXLimit = new SoftJointLimit { limit = Mathf.Min(a, b), contactDistance = cd };
        j.highAngularXLimit = new SoftJointLimit { limit = Mathf.Max(a, b), contactDistance = cd };
    }

    /// <summary>Signed angle (deg) of <paramref name="dir"/> from <paramref name="zero"/> about <paramref name="axis"/>, + = clockwise
    /// seen looking along +axis (from the front of a panel whose +z goes in).</summary>
    public static float ClockwiseDeg(Vector3 zero, Vector3 dir, Vector3 axis)
        => -Vector3.SignedAngle(zero, Vector3.ProjectOnPlane(dir, axis), axis);

    public static Material Mat(Material template, Color c, float metallic, float smooth)
    {
        var m = template != null ? new Material(template) : new Material(Shader.Find("Standard"));
        m.color = c; m.SetFloat("_Metallic", metallic); m.SetFloat("_Glossiness", smooth);
        return m;
    }

    public static Mesh Cylinder(float r, float z0, float z1, int seg)
    {
        var m = PropGeometry.Loft(new[]
        {
            new PropGeometry.Section(new Vector3(0, 0, z0), Vector3.right, r, Vector3.up, r, 2),
            new PropGeometry.Section(new Vector3(0, 0, z1), Vector3.right, r, Vector3.up, r, 2),
        }, seg, "cylinder");
        if (m.normals == null || m.normals.Length == 0) m.RecalculateNormals();
        return m;
    }

    public static Transform Piece(Transform parent, string n, Mesh mesh, Material m, Vector3 at = default, Quaternion? rot = null)
    {
        var go = new GameObject(n);
        go.transform.SetParent(parent, false);
        go.transform.localPosition = at;
        if (rot.HasValue) go.transform.localRotation = rot.Value;
        if (mesh.normals == null || mesh.normals.Length == 0) mesh.RecalculateNormals();
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        go.AddComponent<MeshRenderer>().sharedMaterial = m;
        return go.transform;
    }

    public static MeshCollider Hull(Transform parent, string n, Mesh mesh, PhysicMaterial pm, Vector3 at = default, Quaternion? rot = null)
    {
        var go = new GameObject(n);
        go.transform.SetParent(parent, false);
        go.transform.localPosition = at;
        if (rot.HasValue) go.transform.localRotation = rot.Value;
        var c = go.AddComponent<MeshCollider>();
        c.sharedMesh = mesh; c.convex = true; c.sharedMaterial = pm;
        return c;
    }

    public static BoxCollider BoxCol(Transform parent, string n, Vector3 centre, Vector3 size, PhysicMaterial pm)
    {
        var go = new GameObject(n);
        go.transform.SetParent(parent, false);
        var c = go.AddComponent<BoxCollider>();
        c.center = centre; c.size = size; c.sharedMaterial = pm;
        return c;
    }

    public static Rigidbody Body(GameObject go, float mass, Vector3 com, Vector3 inertia)
    {
        var b = go.GetComponent<Rigidbody>() ?? go.AddComponent<Rigidbody>();
        b.mass = mass;
        b.centerOfMass = com;
        b.inertiaTensor = inertia; b.inertiaTensorRotation = Quaternion.identity;
        b.collisionDetectionMode = CollisionDetectionMode.ContinuousSpeculative;
        b.solverIterations = 16; b.solverVelocityIterations = 4;
        b.maxAngularVelocity = 200f;
        b.maxDepenetrationVelocity = 0.1f;
        b.drag = 0; b.angularDrag = 0;
        return b;
    }
}
