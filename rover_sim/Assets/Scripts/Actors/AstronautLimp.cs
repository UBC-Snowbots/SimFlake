using UnityEngine;

/// <summary>
/// Going limp and getting up again (part of <see cref="AstronautController"/>; see <c>claude/actors.md</c>, "Ragdoll").
///
/// K: the astronaut goes limp. The skeleton becomes the same ragdoll a death makes (<see cref="Ragdoll"/>, through
/// <see cref="ActorHealth.MakeRagdoll"/>), carrying on at the speed it had: run and drop, jump off something, get shot
/// (pellets push it). Whatever is in hand is put away. You keep the body: first person stays in the eyes (the mouse looks
/// round a little), V gives a camera orbiting the body. Health, hits and death work as usual (a death while limp just leaves
/// the ragdoll lying).
///
/// K again: get up. Once the body has (nearly) stopped moving, the ragdoll comes apart and a get-up animation takes the bones
/// from where they lie: on the back it props up on its hands, sits up with the knees drawn in, rocks forward over the feet
/// into a squat and stands; face down it pushes up, comes onto hands and knees, kneels on one knee with the other foot forward
/// and stands. The model has no such clips: like the mantle, the poses are keyframes of the pelvis (height, tilt), the spine,
/// the head and IK targets for the feet (with knee directions) and hands (palms down), on top of the idle clip, splined
/// (Catmull-Rom), and the first 0.6 s blends from the ragdoll's own pose. The root is put under the hips first (facing the
/// feet when on the back, the head when face down), so the person stands up where they lay.
///
/// Multiplayer: physics is the host's. A client's K asks the host (<see cref="SimFlake.Net.NetProtocol.Limp"/>), the host makes
/// the ragdoll on its puppet of that astronaut and sends the bones back (<see cref="SimFlake.Net.NetProtocol.LimpPose"/>);
/// getting up is the client's own animation again. The host's own astronaut is an ordinary ragdoll everyone sees in the snapshots.
/// </summary>
public partial class AstronautController
{
    /// <summary>Go limp / get up.</summary>
    public static KeyCode LimpKey = KeyCode.K;

    public enum LimpState { None, Limp, GettingUp }
    /// <summary>Standing (None), a ragdoll (Limp) or on the way up (GettingUp).</summary>
    public LimpState LimpNow => limp;
    public bool IsLimp => limp != LimpState.None;
    /// <summary>K was pressed while the body still moved: it gets up once it has settled.</summary>
    public bool GetUpQueued => getUpQueued;
    /// <summary>0..1 through the get-up animation (tests).</summary>
    public float GetUpProgress => limp == LimpState.GettingUp && getUpKeys != null ? Mathf.Clamp01(getUpT / getUpKeys[getUpKeys.Length - 1].t) : 0f;
    /// <summary>The last get-up started on the back (true) or face down.</summary>
    public bool GetUpFaceUp { get; private set; }
    /// <summary>The pelvis' speed (m/s, smoothed): what "settled" is judged by.</summary>
    public float LimpSpeed => settleSpeed;
    /// <summary>The middle of the hips (world): where a limp body is.</summary>
    public Vector3 HipsPosition => legL != null && legL.upper != null ? HipCenter : transform.position + Vector3.up;

    const float SnapBlend = 0.6f;        // s: from the ragdoll's pose into the animation
    const float SettledSpeed = 0.5f;      // m/s: slow enough to get up
    const float GetUpWaitMax = 2.5f;      // s: a body that keeps sliding gets up anyway

    LimpState limp;
    bool getUpQueued, netLimpPose;
    float limpSince, queuedAt, getUpT, settleSpeed;
    Vector3 lastPelvis;
    Transform pelvisBone, abdomen, torso;
    Vector3 eyeOnHeadPos; Quaternion eyeOnHeadRot = Quaternion.identity;
    Vector3 chestBelly = Vector3.forward;   // the chest's forward (belly side) in its own frame
    float lookYawOff, lookPitchOff, camYaw, camPitch;
    GetUpKey[] getUpKeys;
    Transform[] snapBones; Vector3[] snapPos; Quaternion[] snapRot;
    Transform[] standBones; Vector3[] standPos; Quaternion[] standRot;   // the pose it went limp from (standing up at once)
    // network client: the host's ragdoll, as bone poses
    Transform[] netBones; Vector3[] netPos; Quaternion[] netRot;
    Vector3 netRootP, netSkelP; Quaternion netRootR, netSkelR;
    readonly RaycastHit[] limpHits = new RaycastHit[16];

    Transform LimpSkeleton => TryGetComponent(out CharacterLook l) && l.skeleton != null ? l.skeleton : animator != null ? animator.transform : transform;

    // ---------------------------------------------------------------- going limp

    /// <summary>Go limp now (K). False if it can't (dead, already limp, a network client not known to the host yet).</summary>
    public bool GoLimp()
    {
        if (Dead || limp != LimpState.None) return false;
        bool remote = SimFlake.Net.NetSession.IsClient;
        Vector3 v = Velocity;
        if (remote && (SimFlake.Net.NetSession.Instance == null || !SimFlake.Net.NetSession.Instance.SendLimp(this, true, v)))
        {
            if (IsControlled) SimMenu.Notify("CAN'T GO LIMP YET");
            return false;
        }
        mantle.active = false;
        Pose = null;
        var skel = LimpSkeleton;
        pelvisBone = Ragdoll.Pelvis(skel);
        foreach (var t in skel.GetComponentsInChildren<Transform>(true))
        {
            if (abdomen == null && t.name == "Abdomen") abdomen = t;
            if (torso == null && t.name == "Torso") torso = t;
        }
        if (abdomen != null && !abdomen.IsChildOf(skel)) abdomen = null;
        if (torso != null && !torso.IsChildOf(skel)) torso = null;
        if (chest != null) chestBelly = Quaternion.Inverse(chest.rotation) * transform.forward;
        standBones = skel.GetComponentsInChildren<Transform>(true);
        standPos = new Vector3[standBones.Length]; standRot = new Quaternion[standBones.Length];
        for (int i = 0; i < standBones.Length; i++) standBones[i].GetLocalPositionAndRotation(out standPos[i], out standRot[i]);
        if (head != null) { eyeOnHeadPos = head.InverseTransformPoint(Look.position); eyeOnHeadRot = Quaternion.Inverse(head.rotation) * Look.rotation; }
        lookYawOff = lookPitchOff = 0;
        camYaw = yaw; camPitch = Mathf.Clamp(pitch + 15f, 0f, 60f);

        // put away what is in hand, stop walking and animating
        if (Hotbar != null) { var it = Hotbar.Current; if (it != null) it.SetSelected(false); Hotbar.enabled = false; }
        cc.enabled = false;
        if (graph.IsValid()) graph.Destroy();
        if (animator != null) animator.enabled = false;
        if (TryGetComponent(out Footprints fp)) fp.enabled = false;
        // a suit camera on the chest or shoulder goes down with the body
        if (suitCamera != null && suitCameraMount != SuitCameraMount.Helmet && chest != null) suitCamera.transform.SetParent(chest, true);

        if (!remote) Health.MakeRagdoll(v);
        limp = LimpState.Limp;
        limpSince = Time.time; getUpQueued = false; netLimpPose = false;
        settleSpeed = v.magnitude; lastPelvis = pelvisBone != null ? pelvisBone.position : transform.position;
        Velocity = Vector3.zero; planarVel = Vector3.zero; fallSpeed = 0; Grounded = false;
        Debug.Log($"[{name}] limp at {v.magnitude:0.0} m/s{(remote ? " (the host's ragdoll)" : $" ({Health.RagdollBodies.Count} bodies)")}");
        return true;
    }

    /// <summary>Get up (K again): now if the body has settled, else as soon as it does. False if not limp.</summary>
    public bool GetUp()
    {
        if (limp != LimpState.Limp) return false;
        getUpQueued = true; queuedAt = Time.time;
        return true;
    }

    // Update while limp or getting up (and the key that starts it). True: the frame is ours (no walking).
    bool LimpUpdate()
    {
        bool input = HasInput && !scripted;
        if (limp == LimpState.None)
        {
            if (input && Input.GetKeyDown(LimpKey)) GoLimp();
            return limp != LimpState.None;
        }
        if (HasInput && Cursor.lockState != CursorLockMode.Locked) { Cursor.lockState = CursorLockMode.Locked; Cursor.visible = false; }
        float dt = Time.deltaTime;
        Vector2 md = input && !lookLocked ? new Vector2(Input.GetAxis("Mouse X"), Input.GetAxis("Mouse Y")) * mouseSensitivity : Vector2.zero;
        MouseDelta = md;
        if (view == ViewMode.FirstPerson && limp == LimpState.Limp)
        {
            lookYawOff = Mathf.Clamp(lookYawOff + md.x, -90f, 90f);
            lookPitchOff = Mathf.Clamp(lookPitchOff - md.y, -75f, 75f);
        }
        else { camYaw += md.x; camPitch = Mathf.Clamp(camPitch - md.y, -20f, 80f); }
        if (input)
        {
            if (Input.GetKeyDown(KeyCode.V)) SetView(view == ViewMode.FirstPerson ? ViewMode.ThirdPerson : ViewMode.FirstPerson);
            if (Input.GetKeyDown(KeyCode.P)) showSuitCamera = !showSuitCamera;
        }

        if (limp == LimpState.Limp)
        {
            if (pelvisBone != null && dt > 0)
            {
                float sp = (pelvisBone.position - lastPelvis).magnitude / dt;
                lastPelvis = pelvisBone.position;
                settleSpeed = Mathf.Lerp(settleSpeed, sp, 1 - Mathf.Exp(-dt * 6f));
            }
            if (input && Input.GetKeyDown(LimpKey) && Time.time - limpSince > 0.1f) GetUp();
            if (getUpQueued && Time.time - limpSince > 0.5f && (settleSpeed < SettledSpeed || Time.time - queuedAt > GetUpWaitMax))
                StartGetUp();
            return true;
        }

        // getting up
        getUpT += dt;
        if (getUpT >= getUpKeys[getUpKeys.Length - 1].t) { FinishGetUp(); return false; }   // walk on this frame
        return true;
    }

    // How each part of the body moves in the world, from the last two drawn poses: what a ragdoll starts with.
    struct Motion { public Transform b; public Vector3 p, v, w; public Quaternion r; }
    static readonly string[] MotionBones = { "Hips", "Chest", "Head", "UpperArm.L", "UpperArm.R", "LowerArm.L", "LowerArm.R", "UpperLeg.L", "UpperLeg.R", "LowerLeg.L", "LowerLeg.R" };
    Motion[] motion; Transform motionSkel; int motionFrame;

    void TrackMotion()
    {
        var skel = animator != null ? animator.transform : null;
        if (skel == null) return;
        if (motion == null || motionSkel != skel)
        {
            motionSkel = skel; motion = new Motion[MotionBones.Length]; motionFrame = -10;
            foreach (var t in skel.GetComponentsInChildren<Transform>(true))
            {
                int i = System.Array.IndexOf(MotionBones, t.name);
                if (i >= 0 && motion[i].b == null) motion[i].b = t;
            }
        }
        float dt = Time.deltaTime;
        if (dt <= 0) return;
        bool follows = Time.frameCount - motionFrame == 1; motionFrame = Time.frameCount;
        for (int i = 0; i < motion.Length; i++)
        {
            var b = motion[i].b;
            if (b == null) continue;
            b.GetPositionAndRotation(out var p, out var r);
            if (follows)
            {
                Quaternion d = r * Quaternion.Inverse(motion[i].r);
                if (d.w < 0) d = new Quaternion(-d.x, -d.y, -d.z, -d.w);
                Vector3 ax = new Vector3(d.x, d.y, d.z); float s = ax.magnitude;
                Vector3 w = s > 1e-6f ? ax / s * (2f * Mathf.Atan2(s, d.w) / dt) : Vector3.zero, v = (p - motion[i].p) / dt;
                float k = 1f - Mathf.Exp(-dt * 60f);       // a frame or so of smoothing
                motion[i].v = Vector3.Lerp(motion[i].v, v, k); motion[i].w = Vector3.Lerp(motion[i].w, w, k);
            }
            else motion[i].v = motion[i].w = Vector3.zero;
            motion[i].p = p; motion[i].r = r;
        }
    }

    /// <summary>A ragdoll was just made of this body: give its parts the motion the animation had (<see cref="Ragdoll.Make"/>).</summary>
    public void PassOnMotion(System.Collections.Generic.List<Rigidbody> bodies, Vector3 velocity)
    {
        if (motion == null || Time.frameCount - motionFrame > 2) return;
        foreach (var rb in bodies)
        {
            var m = motion[0];      // the pelvis' body sits on a bone above the hips
            foreach (var q in motion) if (q.b == rb.transform) { m = q; break; }
            if (m.b == null) continue;
            rb.maxAngularVelocity = 25f;
            Vector3 w = Vector3.ClampMagnitude(m.w, 14f);
            // relative to the body as a whole no faster than limbs swing; the whole as fast as it really went
            rb.velocity = velocity + Vector3.ClampMagnitude(m.v - velocity + Vector3.Cross(w, rb.worldCenterOfMass - m.p), 6f);
            rb.angularVelocity = w;
        }
    }

    // ---------------------------------------------------------------- getting up

    void StartGetUp()
    {
        getUpQueued = false;
        bool remote = SimFlake.Net.NetSession.IsClient;
        if (remote && SimFlake.Net.NetSession.Instance != null) SimFlake.Net.NetSession.Instance.SendLimp(this, false, Vector3.zero);
        else Health.RemoveRagdoll();

        // which way up it lies, and which way the head is
        Vector3 up = Vector3.up;
        Vector3 hc = HipsPosition;
        Vector3 top = chest != null ? chest.position : neck != null ? neck.position : hc + up * 0.5f;
        Vector3 belly = chest != null ? chest.rotation * chestBelly : transform.forward;
        bool faceUp = belly.y >= 0f;
        Vector3 headDir = Vector3.ProjectOnPlane(top - hc, up);
        if (headDir.sqrMagnitude < 0.02f)     // sitting up: the belly says which way
        {
            Vector3 bh = Vector3.ProjectOnPlane(belly, up);
            headDir = bh.sqrMagnitude > 1e-4f ? (faceUp ? -bh : bh) : -transform.forward;
        }
        headDir.Normalize();
        Vector3 F = faceUp ? -headDir : headDir;     // on the back: sit up towards the feet; face down: come up towards the head
        getUpKeys = faceUp ? SupineKeys : ProneKeys;
        GetUpFaceUp = faceUp;

        // the root (feet when standing) goes under the hips, where the first key has them
        Vector3 root = hc - F * getUpKeys[0].hip.z;
        float ground = GroundBelow(root, hc.y + 0.6f, 2.5f);
        root.y = float.IsNaN(ground) ? hc.y - getUpKeys[0].hip.y : ground;

        // move the root without moving the body: put the pelvis back where it lies (everything else hangs from it)
        Transform pb = pelvisBone != null ? pelvisBone : bodyBone;
        Vector3 pp = pb != null ? pb.position : Vector3.zero; Quaternion pr = pb != null ? pb.rotation : Quaternion.identity;
        Vector3 cp = suitCamera != null ? suitCamera.transform.position : Vector3.zero;
        Quaternion cr = suitCamera != null ? suitCamera.transform.rotation : Quaternion.identity;
        yaw = Mathf.Atan2(F.x, F.z) * Mathf.Rad2Deg; pitch = 0f;
        transform.SetPositionAndRotation(root, Quaternion.Euler(0, yaw, 0));
        if (pb != null) pb.SetPositionAndRotation(pp, pr);
        if (suitCamera != null && suitCamera.transform.parent == Look) suitCamera.transform.SetPositionAndRotation(cp, cr);

        // the pose it lies in, to blend from
        var skel = LimpSkeleton;
        snapBones = skel.GetComponentsInChildren<Transform>(true);
        snapPos = new Vector3[snapBones.Length]; snapRot = new Quaternion[snapBones.Length];
        for (int i = 0; i < snapBones.Length; i++) snapBones[i].GetLocalPositionAndRotation(out snapPos[i], out snapRot[i]);

        // the idle clip under the keyframes
        RestartAnimation();
        Phase = 0; MoveBlend = 0;
        limp = LimpState.GettingUp; getUpT = 0f;
        Debug.Log($"[{name}] getting up {(faceUp ? "from the back" : "from face down")} at {root:F2}, facing {yaw:0} deg");
    }

    void FinishGetUp()
    {
        limp = LimpState.None;
        snapBones = null; netBones = null;
        cc.enabled = true;
        if (TryGetComponent(out Footprints fp)) fp.enabled = true;
        if (Hotbar != null) { Hotbar.enabled = true; var it = Hotbar.Current; if (it != null) it.SetSelected(true); }
        PlaceSuitCamera();
        Grounded = true; wasGrounded = true; airTime = 0; fallSpeed = -2f;
        planarVel = Vector3.zero; Velocity = Vector3.zero;
        eyeSmooth = Look.localPosition; eyeInit = true;
        Debug.Log($"[{name}] up again at {transform.position:F2}");
    }

    // Highest ground under p between yTop and yTop - depth (not our own body), or NaN.
    float GroundBelow(Vector3 p, float yTop, float depth)
    {
        int n = Physics.RaycastNonAlloc(new Vector3(p.x, yTop, p.z), Vector3.down, limpHits, depth, ~0, QueryTriggerInteraction.Ignore);
        float best = float.NaN;
        for (int i = 0; i < n; i++)
        {
            var h = limpHits[i];
            if (h.collider == cc || h.collider.transform.IsChildOf(transform)) continue;
            if (h.collider.attachedRigidbody != null && !h.collider.attachedRigidbody.isKinematic && h.collider.attachedRigidbody.mass < 50f) continue;
            if (float.IsNaN(best) || h.point.y > best) best = h.point.y;
        }
        return best;
    }

    // ---------------------------------------------------------------- keyframes

    /// <summary>One pose of the get-up, in the root's frame (x right, y up, z where it will face; metres, degrees).</summary>
    struct GetUpKey
    {
        public float t;               // s
        public float w;               // 1 = this pose, 0 = the idle clip (standing)
        public Vector3 hip;           // middle of the hip joints
        public float pitch;           // pelvis tilt about the right axis: + = forward (face down at 90), - = back (on the back at -90)
        public float spine;           // extra bend of belly + chest, + = curl forward
        public float headPitch;       // neck + head, + = chin down
        public Vector3 footL, footR;  // ankles
        public Vector3 kneeL, kneeR;  // which way the knees point
        public Vector3 handL, handR;  // wrists (palms down)
        public Vector3 fingers;       // which way the fingers point (both hands)
        public float handWL, handWR;  // 0 = the clip's arms .. 1 = on the targets
    }

    static GetUpKey K(float t, float w, Vector3 hip, float pitch, float spine, float headPitch,
                      Vector3 footL, Vector3 footR, Vector3 kneeL, Vector3 kneeR, Vector3 handL, Vector3 handR, Vector3 fingers, float handWL, float handWR)
        => new GetUpKey { t = t, w = w, hip = hip, pitch = pitch, spine = spine, headPitch = headPitch, footL = footL, footR = footR,
                          kneeL = kneeL, kneeR = kneeR, handL = handL, handR = handR, fingers = fingers, handWL = handWL, handWR = handWR };
    static Vector3 V(float x, float y, float z) => new Vector3(x, y, z);

    // On the back, feet towards +z: prop up on the hands behind, sit up drawing the knees in, rock forward over the feet into
    // a squat (hands reaching forward for balance), stand.
    static readonly GetUpKey[] SupineKeys =
    {
        K(0.00f, 1, V(0, 0.13f, -0.42f), -86, 0, 0,   V(-0.12f, 0.07f, 0.44f), V(0.12f, 0.07f, 0.44f),  V(-0.2f, 1, 0.3f), V(0.2f, 1, 0.3f),
          V(-0.32f, 0.05f, -0.62f), V(0.32f, 0.05f, -0.62f), V(0, 0, -1), 0.5f, 0.5f),
        K(0.50f, 1, V(0, 0.13f, -0.42f), -52, 10, 20, V(-0.14f, 0.06f, 0.12f), V(0.14f, 0.05f, 0.30f),  V(-0.12f, 1, 0.4f), V(0.12f, 1, 0.4f),
          V(-0.28f, 0.05f, -0.78f), V(0.28f, 0.05f, -0.78f), V(0, 0, -1), 1, 1),
        K(1.00f, 1, V(0, 0.14f, -0.38f), -8, 24, 8,   V(-0.15f, 0.03f, 0.05f), V(0.15f, 0.04f, 0.00f),  V(-0.14f, 1, 0.6f), V(0.14f, 1, 0.6f),
          V(-0.30f, 0.05f, -0.52f), V(0.30f, 0.05f, -0.52f), V(0.3f, 0, -1), 1, 1),
        K(1.55f, 1, V(0, 0.42f, -0.14f), 42, 16, -26, V(-0.14f, 0.03f, 0.05f), V(0.14f, 0.03f, -0.05f), V(-0.16f, 0.5f, 1), V(0.16f, 0.5f, 1),
          V(-0.20f, 0.78f, 0.42f), V(0.20f, 0.74f, 0.40f), V(0, 0.2f, 1), 0.7f, 0.7f),
        K(2.10f, 1, V(0, 0.73f, -0.06f), 20, 8, -14,  V(-0.135f, 0.03f, 0.05f), V(0.135f, 0.03f, -0.05f), V(-0.1f, 0, 1), V(0.1f, 0, 1),
          V(-0.19f, 0.72f, 0.22f), V(0.19f, 0.70f, 0.18f), V(0, -0.3f, 1), 0.35f, 0.35f),
        K(2.65f, 0, V(0, 0.91f, 0.00f), 0, 0, 0,      V(-0.135f, 0.03f, 0.05f), V(0.135f, 0.03f, -0.05f), V(0, 0, 1), V(0, 0, 1),
          V(-0.25f, 0.90f, 0.10f), V(0.25f, 0.90f, 0.10f), V(0, -1, 0), 0, 0),
    };

    // Face down, head towards +z: push up on the hands, knees under the hips (hands and knees), kneel on the right knee with the
    // left foot forward (left hand on the left knee), stand.
    static readonly GetUpKey[] ProneKeys =
    {
        K(0.00f, 1, V(0, 0.14f, -0.30f), 86, 0, -8,   V(-0.11f, 0.08f, -1.12f), V(0.11f, 0.08f, -1.12f), V(0, -1, -0.2f), V(0, -1, -0.2f),
          V(-0.32f, 0.05f, 0.18f), V(0.32f, 0.05f, 0.18f), V(0, 0, 1), 0.6f, 0.6f),
        K(0.50f, 1, V(0, 0.20f, -0.30f), 66, -14, -22, V(-0.11f, 0.08f, -1.08f), V(0.11f, 0.08f, -1.08f), V(0, -1, -0.1f), V(0, -1, -0.1f),
          V(-0.27f, 0.05f, 0.22f), V(0.27f, 0.05f, 0.22f), V(0, 0, 1), 1, 1),
        K(1.05f, 1, V(0, 0.52f, -0.28f), 74, 4, -30,  V(-0.12f, 0.09f, -0.68f), V(0.12f, 0.09f, -0.68f), V(0, -0.6f, 1), V(0, -0.6f, 1),
          V(-0.24f, 0.05f, 0.24f), V(0.24f, 0.05f, 0.24f), V(0, 0, 1), 1, 1),
        K(1.60f, 1, V(0, 0.55f, -0.28f), 20, 4, -8,   V(-0.14f, 0.03f, 0.08f), V(0.13f, 0.10f, -0.68f), V(-0.1f, 0.4f, 1), V(0.05f, -0.6f, 1),
          V(-0.13f, 0.56f, 0.20f), V(0.30f, 0.55f, -0.05f), V(0, -0.2f, 1), 0.8f, 0),
        K(2.15f, 1, V(0, 0.74f, -0.10f), 22, 8, -12,  V(-0.135f, 0.03f, 0.05f), V(0.135f, 0.09f, -0.22f), V(-0.1f, 0.2f, 1), V(0.1f, 0.2f, 1),
          V(-0.14f, 0.66f, 0.18f), V(0.25f, 0.80f, 0.05f), V(0, -0.5f, 1), 0.45f, 0),
        K(2.70f, 0, V(0, 0.91f, 0.00f), 0, 0, 0,      V(-0.135f, 0.03f, 0.05f), V(0.135f, 0.03f, -0.05f), V(0, 0, 1), V(0, 0, 1),
          V(-0.25f, 0.90f, 0.10f), V(0.25f, 0.90f, 0.10f), V(0, -1, 0), 0, 0),
    };

    static float CR(float a, float b, float c, float d, float s) =>
        0.5f * (2f * b + (-a + c) * s + (2f * a - 5f * b + 4f * c - d) * s * s + (-a + 3f * b - 3f * c + d) * s * s * s);
    static Vector3 CR(Vector3 a, Vector3 b, Vector3 c, Vector3 d, float s) =>
        new Vector3(CR(a.x, b.x, c.x, d.x, s), CR(a.y, b.y, c.y, d.y, s), CR(a.z, b.z, c.z, d.z, s));

    // The keys at time t: Catmull-Rom through them (ends held).
    static GetUpKey SampleKeys(GetUpKey[] k, float t)
    {
        int n = k.Length, i = 0;
        while (i < n - 2 && t > k[i + 1].t) i++;
        float s = Mathf.Clamp01((t - k[i].t) / Mathf.Max(1e-4f, k[i + 1].t - k[i].t));
        GetUpKey a = k[Mathf.Max(0, i - 1)], b = k[i], c = k[i + 1], d = k[Mathf.Min(n - 1, i + 2)];
        return new GetUpKey
        {
            t = t,
            w = Mathf.Clamp01(CR(a.w, b.w, c.w, d.w, s)),
            hip = CR(a.hip, b.hip, c.hip, d.hip, s),
            pitch = CR(a.pitch, b.pitch, c.pitch, d.pitch, s),
            spine = CR(a.spine, b.spine, c.spine, d.spine, s),
            headPitch = CR(a.headPitch, b.headPitch, c.headPitch, d.headPitch, s),
            footL = CR(a.footL, b.footL, c.footL, d.footL, s), footR = CR(a.footR, b.footR, c.footR, d.footR, s),
            kneeL = CR(a.kneeL, b.kneeL, c.kneeL, d.kneeL, s), kneeR = CR(a.kneeR, b.kneeR, c.kneeR, d.kneeR, s),
            handL = CR(a.handL, b.handL, c.handL, d.handL, s), handR = CR(a.handR, b.handR, c.handR, d.handR, s),
            fingers = CR(a.fingers, b.fingers, c.fingers, d.fingers, s),
            handWL = Mathf.Clamp01(CR(a.handWL, b.handWL, c.handWL, d.handWL, s)), handWR = Mathf.Clamp01(CR(a.handWR, b.handWR, c.handWR, d.handWR, s)),
        };
    }

    // ---------------------------------------------------------------- posing (LateUpdate)

    // LateUpdate while limp or getting up. True: the frame is ours (no walking IK, items, head look).
    bool LimpLateUpdate()
    {
        if (limp == LimpState.None) return false;
        if (limp == LimpState.Limp) ApplyNetLimpPose();
        else GetUpPose();
        PlaceLimpLook();
        if (IsControlled) PlaceLimpCamera();
        RenderSuitCameraPreview();
        return true;
    }

    void GetUpPose()
    {
        if (getUpKeys == null) return;
        GaitPose(true);         // standing at the root: what the keyframes end in
        var k = SampleKeys(getUpKeys, getUpT);
        Vector3 R = transform.right, F = transform.forward;
        Vector3 P(Vector3 local) => transform.TransformPoint(local);
        float w = k.w;

        // pelvis: tilt about the hip joints, then put them where the key says
        if (bodyBone != null && legL.upper != null && legR.upper != null)
        {
            Vector3 hc0 = HipCenter;
            if (Mathf.Abs(k.pitch * w) > 1e-3f) bodyBone.RotateAround(hc0, R, k.pitch * w);
            bodyBone.position += Vector3.Lerp(hc0, P(k.hip), w) - hc0;
        }
        // spine and head
        float bend = k.spine * w;
        void Bend(Transform b) { if (b != null) b.rotation = Quaternion.AngleAxis(bend / 3f, R) * b.rotation; }
        Bend(abdomen); Bend(torso); Bend(chest);
        if (neck != null) neck.rotation = Quaternion.AngleAxis(k.headPitch * w * 0.5f, R) * neck.rotation;
        if (head != null) head.rotation = Quaternion.AngleAxis(k.headPitch * w * 0.5f, R) * head.rotation;
        // legs: ankles on their targets, knees the key's way
        void LegTo(Leg leg, Vector3 foot, Vector3 knee)
        {
            if (leg.upper == null || leg.end == null || w < 1e-3f) return;
            Vector3 f = Vector3.Lerp(leg.foot != null ? leg.foot.position : leg.end.position, P(foot), w);
            Vector3 pole = leg.lower.position + transform.TransformDirection(knee).normalized * 0.5f;
            TwoBoneIK(leg.upper, leg.lower, leg.end, f, pole);
        }
        LegTo(legL, k.footL, k.kneeL); LegTo(legR, k.footR, k.kneeR);
        GetUpFoot(0, k.kneeL, w); GetUpFoot(1, k.kneeR, w);
        // hands: palms down on the targets, elbows out and back
        LimpHand(armR, 1f, P(k.handR), k.fingers, k.handWR * w);
        LimpHand(armL, -1f, P(k.handL), k.fingers, k.handWL * w);

        // from the ragdoll's pose at first
        float s = 1f - Smooth(getUpT / SnapBlend);
        if (s > 1e-3f && snapBones != null)
            for (int i = 0; i < snapBones.Length; i++)
            {
                var t = snapBones[i];
                if (t == null) continue;
                t.GetLocalPositionAndRotation(out var lp, out var lr);
                t.SetLocalPositionAndRotation(Vector3.Lerp(lp, snapPos[i], s), Quaternion.Slerp(lr, snapRot[i], s));
            }
        // the feet hang from the root in this rig: on the shins' ends
        if (legL.foot != null && legL.end != null) legL.foot.position = legL.end.position;
        if (legR.foot != null && legR.end != null) legR.foot.position = legR.end.position;
    }

    // A foot while getting up: the sole flat on the ground as far as the ankle bends (65 deg to the shin), else (kneeling, lying
    // face down) stretched out behind on its instep.
    readonly Quaternion[] getUpFoot = new Quaternion[2];
    void GetUpFoot(int i, Vector3 knee, float w)
    {
        var leg = i == 0 ? legL : legR;
        if (leg.foot == null || leg.end == null || rig == null || w < 1e-3f) return;
        Vector3 shin = (leg.lower.position - leg.end.position).normalized;          // up the shin
        Vector3 ahead = Quaternion.AngleAxis(i == 0 ? -9f : 9f, Vector3.up) * transform.forward;
        Vector3 pole = Vector3.ProjectOnPlane(transform.TransformDirection(knee) + transform.forward * 0.3f, shin).normalized;
        float flat = Vector3.SignedAngle(shin, ahead, Vector3.Cross(shin, pole));    // shin to a level sole
        if (flat < -90f) flat += 360f;
        float rest = Mathf.Lerp(Mathf.Clamp(flat, 65f, 140f), 160f, Smooth((62f - flat) / 30f));
        Vector3 toe = Quaternion.AngleAxis(rest, Vector3.Cross(shin, pole)) * shin;
        toe = Vector3.Slerp(toe, ahead, 1f - Mathf.Clamp01(Mathf.Abs(rest - flat) / 12f));
        float low = Mathf.Clamp((leg.end.position.y - transform.position.y - 0.02f) / 0.2f, 0f, 1f);
        if (toe.y < -low) toe = (Flat(toe).normalized * Mathf.Sqrt(1f - low * low) + Vector3.down * low);       // not into the ground
        Vector3 up = Vector3.ProjectOnPlane(shin + Vector3.up * 0.2f, toe);
        Quaternion q = Quaternion.LookRotation(toe, up.sqrMagnitude > 1e-4f ? up : pole) * rig.footRef[i];
        q = Quaternion.Slerp(leg.foot.rotation, q, w);
        if (getUpT > Time.deltaTime * 1.5f) q = Quaternion.Slerp(getUpFoot[i], q, 1f - Mathf.Exp(-Time.deltaTime * 14f));
        getUpFoot[i] = q;
        leg.foot.SetPositionAndRotation(leg.end.position, q);
    }

    void LimpHand(Arm arm, float side, Vector3 target, Vector3 fingersLocal, float w)
    {
        if (arm.upper == null || arm.wrist == null || w < 1e-3f) return;
        Vector3 R = transform.right;
        Vector3 f = transform.TransformDirection(fingersLocal);
        f = Vector3.ProjectOnPlane(f, Vector3.up).sqrMagnitude > 0.05f ? f.normalized : transform.forward;
        Vector3 palm = -Vector3.up;
        f = Vector3.ProjectOnPlane(f, palm).sqrMagnitude > 1e-3f ? Vector3.ProjectOnPlane(f, palm).normalized : transform.forward;
        Vector3 thumb = side > 0 ? Vector3.Cross(palm, f) : Vector3.Cross(f, palm);
        Vector3 pole = arm.lower.position + R * side * 0.4f - transform.forward * 0.3f;
        TwoBoneIK(arm.upper, arm.lower, arm.wrist, Vector3.Lerp(arm.wrist.position, target, w), pole);
        AimHand(arm, f, thumb, w);
        Curl(arm, side, 0.15f * w);
    }

    // Network client: the host's ragdoll (bone poses; smoothed between its 30 Hz packets).
    public void NetLimpPose(Vector3 rootP, Quaternion rootR, Vector3 skelP, Quaternion skelR, Transform[] bones, Vector3[] pos, Quaternion[] rot, int n)
    {
        if (limp != LimpState.Limp || bones == null || n > bones.Length) return;
        if (netPos == null || netPos.Length != n) { netPos = new Vector3[n]; netRot = new Quaternion[n]; }
        System.Array.Copy(pos, netPos, n); System.Array.Copy(rot, netRot, n);
        netBones = bones;
        netRootP = rootP; netRootR = rootR; netSkelP = skelP; netSkelR = skelR;
        if (!netLimpPose) { netLimpPose = true; ApplyNetLimpPose(1f); }
    }

    void ApplyNetLimpPose(float k = -1f)
    {
        if (!netLimpPose || netBones == null) return;
        if (k < 0) k = 1f - Mathf.Exp(-Time.deltaTime * 20f);
        transform.SetPositionAndRotation(Vector3.Lerp(transform.position, netRootP, k), Quaternion.Slerp(transform.rotation, netRootR, k));
        var skel = LimpSkeleton;
        if (skel != transform) skel.SetLocalPositionAndRotation(Vector3.Lerp(skel.localPosition, netSkelP, k), Quaternion.Slerp(skel.localRotation, netSkelR, k));
        for (int i = 0; i < netPos.Length && i < netBones.Length; i++)
        {
            var b = netBones[i];
            if (b == null) continue;
            b.GetLocalPositionAndRotation(out var lp, out var lr);
            b.SetLocalPositionAndRotation(Vector3.Lerp(lp, netPos[i], k), Quaternion.Slerp(lr, netRot[i], k));
        }
    }

    // The eyes ride on the head bone (free look with the mouse while limp); getting up hands them back to the normal eye point.
    void PlaceLimpLook()
    {
        if (head == null) return;
        Vector3 p = head.TransformPoint(eyeOnHeadPos);
        Quaternion r = head.rotation * eyeOnHeadRot * Quaternion.Euler(lookPitchOff, lookYawOff, 0);
        if (limp == LimpState.GettingUp && getUpKeys != null)
        {
            float u = Smooth((getUpT - 0.2f) / Mathf.Max(0.1f, getUpKeys[getUpKeys.Length - 1].t - 0.5f));
            Quaternion look = Quaternion.Euler(pitch, yaw, 0);
            Vector3 eye = head.position + Vector3.up * 0.1f + look * Vector3.forward * 0.09f;
            p = Vector3.Lerp(p, eye, u); r = Quaternion.Slerp(r, look, u);
            lookYawOff = Mathf.Lerp(lookYawOff, 0, u); lookPitchOff = Mathf.Lerp(lookPitchOff, 0, u);
        }
        Look.SetPositionAndRotation(p, r);
    }

    void PlaceLimpCamera()
    {
        var cam = View;
        if (cam == null) return;
        ApplyZoom(cam, 1f);
        if (view == ViewMode.FirstPerson) { CameraTo(cam, 2, Look.position, Look.rotation); return; }
        Vector3 pivot = HipsPosition + Vector3.up * 0.45f;
        if (limp == LimpState.GettingUp)
        {
            float u = GetUpProgress, kk = 1 - Mathf.Exp(-Time.deltaTime * 2.5f);
            camYaw = Mathf.LerpAngle(camYaw, yaw, kk * u);
            camPitch = Mathf.Lerp(camPitch, pitch, kk * u);
            pivot = Vector3.Lerp(pivot, transform.position + Vector3.up * (eyeHeight + 0.1f), Smooth(u));
        }
        Quaternion q = Quaternion.Euler(camPitch, camYaw + thirdPersonOrbit, 0);
        Vector3 want = pivot + q * new Vector3(0, 0.15f, -thirdPersonDistance);
        Vector3 dir = want - pivot;
        float dist = dir.magnitude, near = dist;
        int n = Physics.SphereCastNonAlloc(pivot, 0.15f, dir / dist, limpHits, dist, ~0, QueryTriggerInteraction.Ignore);
        for (int i = 0; i < n; i++)
        {
            var h = limpHits[i];
            if (h.collider == cc || h.collider.transform.IsChildOf(transform) || h.distance <= 0) continue;
            near = Mathf.Min(near, Mathf.Max(0.3f, h.distance - 0.05f));
        }
        CameraTo(cam, 3, pivot + dir / dist * near, q);
    }

    /// <summary>Stand up at once, no animation (teleports, a new world).</summary>
    void EndLimpNow()
    {
        if (limp == LimpState.None) return;
        if (SimFlake.Net.NetSession.IsClient && limp == LimpState.Limp && SimFlake.Net.NetSession.Instance != null)
            SimFlake.Net.NetSession.Instance.SendLimp(this, false, Vector3.zero);
        Health.RemoveRagdoll();
        // the pose it went limp from, under the root again (the animation has the bones from the next frame)
        if (standBones != null)
            for (int i = 0; i < standBones.Length; i++)
                if (standBones[i] != null) standBones[i].SetLocalPositionAndRotation(standPos[i], standRot[i]);
        RestartAnimation();
        FinishGetUp();
    }

    void RestartAnimation()
    {
        if (animator != null) animator.enabled = true;
        if (graph.IsValid()) graph.Destroy();
        BuildGraph();
    }
}
