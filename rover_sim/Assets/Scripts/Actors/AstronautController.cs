using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Animations;
using UnityEngine.Playables;
using UnityEngine.Rendering;

/// <summary>
/// The astronaut (URC 2027 rules 1.e.iv-xi, see claude/urc-rules.md): a person in an EVA suit someone can play in first
/// person. Looks: CharacterLook (Quaternius modular characters + home-made accessories), set up by Editor/AstronautSetup.cs.
///
///   WASD walk, Shift run, Space jump, Ctrl crouch (hold), mouse look, V first / third person, M suit camera mount,
///   P suit camera picture-in-picture, 1-9 / scroll hotbar, LMB / RMB use the item. Tab (SimMenu) gives control back.
///
/// Animation: the model's own clips (Idle, Walk, Run, Run_Back/Left/Right) blended by the walking velocity through a
/// PlayableGraph, all locomotion clips on one shared phase so the feet don't slide. The model has no jump or crouch
/// clips: those are done after the animation by IK (hips lowered, two-bone leg IK onto the feet; feet also follow the
/// ground on slopes). A raised item (sign) pulls both arms up with arm IK.
/// Suit camera (rule 1.e.iv): a <see cref="RGBCameraCapture"/> on its own topic, on the helmet (turns with the look),
/// chest or shoulder.
/// </summary>
[DefaultExecutionOrder(50)]
[RequireComponent(typeof(CharacterController))]
public class AstronautController : Actor
{
    public enum ViewMode { FirstPerson, ThirdPerson }
    public enum SuitCameraMount { Helmet, Chest, Shoulder }

    [Header("Movement")]
    public float walkSpeed = 1.4f;
    public float runSpeed = 3.2f;
    public float crouchSpeed = 0.7f;
    public float acceleration = 8f;
    public float jumpHeight = 0.4f;
    public float mass = 100f;           // person + suit, kg (footprint pressure, pushing things)
    public float mouseSensitivity = 2f;

    [Header("Body")]
    public float standHeight = 1.8f;
    public float crouchHeight = 1.2f;
    public float eyeHeight = 1.64f;
    public float crouchEyeHeight = 1.15f;
    public float crouchHipDrop = 0.36f;

    [Header("View")]
    public ViewMode view = ViewMode.FirstPerson;
    public float thirdPersonDistance = 2.6f;
    [Tooltip("Third person: camera angle around the astronaut (0 = behind, 180 = in front)")]
    public float thirdPersonOrbit = 0f;
    public float firstPersonNearClip = 0.03f;

    [Header("Animation (set by AstronautSetup)")]
    public Animator animator;
    public AnimationClip idle, walk, run, runBack, runLeft, runRight;
    [Tooltip("Ground speed (m/s) at which each clip's feet don't slide: measured from the clips by AstronautSetup")]
    public float walkClipSpeed = 1.3f, runClipSpeed = 3.5f, backClipSpeed = 3f, sideClipSpeed = 3f;

    [Header("Looks (set by AstronautSetup)")]
    public Material suitLight;
    public Material suitMain, suitDark, suitAccent;

    [Header("Suit camera (rule 1.e.iv)")]
    public Camera suitCamera;
    public SuitCameraMount suitCameraMount = SuitCameraMount.Helmet;
    public bool showSuitCamera;

    // ---------------------------------------------------------------- state
    public Vector3 Velocity { get; private set; }
    public bool Grounded { get; private set; }
    public float Crouch { get; private set; }            // 0 standing .. 1 crouched
    public float Phase { get; private set; }             // locomotion cycle 0..1
    public float MoveBlend { get; private set; }         // 0 still .. 1 moving
    public float Yaw => yaw;
    public float Pitch => pitch;
    public Transform Look { get; private set; }          // eye point, turns with yaw + pitch
    public ActorHotbar Hotbar { get; private set; }
    public Vector2 MouseDelta { get; private set; }
    public float LandImpact { get; private set; }        // > 0 just after landing (decays)
    public event Action<float> Landed;                   // impact speed, m/s

    // Scripted input (tests, demos): used instead of the keyboard while 'scripted' is true.
    [NonSerialized] public bool scripted, logArms;
    [NonSerialized] public Vector2 scriptMove;
    [NonSerialized] public bool scriptRun, scriptCrouch, scriptJump;
    [NonSerialized] public float scriptYawRate, scriptPitch;

    CharacterController cc;
    float yaw, pitch, airTime, hipDropSmooth;
    bool crouchHeld, wasGrounded;
    Vector3 planarVel;
    float fallSpeed;

    PlayableGraph graph;
    AnimationMixerPlayable mixer;
    readonly List<AnimationClipPlayable> clips = new List<AnimationClipPlayable>();
    AnimationClip[] clipList;

    // rig
    Transform bodyBone, neck, head, chest;
    Leg legL, legR;
    Arm armL, armR;
    Renderer[] bodyRenderers;
    FirstPersonHands hands;

    class Leg { public Transform upper, lower, end, foot, toe; public float offset; public Vector3 animFoot; }
    class Arm { public Transform upper, lower, wrist, finger; }

    float savedNear; Transform cameraHome;
    RenderTexture pipRT;
    public RenderTexture SuitCameraTexture => pipRT;

    static int count;

    // ---------------------------------------------------------------- setup

    void Awake()
    {
        cc = GetComponent<CharacterController>();
        yaw = transform.eulerAngles.y;
        Look = new GameObject("Look").transform;
        Look.SetParent(transform, false);
        Look.localPosition = new Vector3(0, eyeHeight, 0.1f);
        Hotbar = GetComponent<ActorHotbar>();
        FindRig();

        // Several astronauts: each gets its own camera topics (/astronaut, /astronaut2, ...).
        int n = ++count;
        if (suitCamera != null && suitCamera.TryGetComponent(out RGBCameraCapture cap) && n > 1)
        {
            cap.imageTopic = cap.imageTopic.Replace("/astronaut/", $"/astronaut{n}/");
            cap.cameraInfoTopic = cap.cameraInfoTopic.Replace("/astronaut/", $"/astronaut{n}/");
            cap.frameid = cap.frameid.Replace("astronaut_", $"astronaut{n}_");
            if (n > 1) displayName = displayName + " " + n;
        }
        if (suitCamera != null) suitCamera.nearClipPlane = 0.02f;
        PlaceSuitCamera();
    }

    void OnDestroy()
    {
        count = Mathf.Max(0, count - 1);
        if (graph.IsValid()) graph.Destroy();
        if (pipRT != null) { pipRT.Release(); Destroy(pipRT); }
        Camera.onPreCull -= PerCamera;
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void ResetStatics() { count = 0; }

    void Start()
    {
        BuildGraph();
        CollectBodyRenderers();
        Camera.onPreCull += PerCamera;
    }

    void FindRig()
    {
        var all = new Dictionary<string, Transform>();
        foreach (var t in GetComponentsInChildren<Transform>(true)) if (!all.ContainsKey(t.name)) all[t.name] = t;
        Transform B(string n) => all.TryGetValue(n, out var t) ? t : null;
        if (animator == null) animator = GetComponentInChildren<Animator>();
        bodyBone = B("Body"); neck = B("Neck"); head = B("Head"); chest = B("Chest");
        legL = new Leg { upper = B("UpperLeg.L"), lower = B("LowerLeg.L"), end = B("LowerLeg.L_end"), foot = B("Foot.L"), toe = B("Foot.L_end") };
        legR = new Leg { upper = B("UpperLeg.R"), lower = B("LowerLeg.R"), end = B("LowerLeg.R_end"), foot = B("Foot.R"), toe = B("Foot.R_end") };
        armL = new Arm { upper = B("UpperArm.L"), lower = B("LowerArm.L"), wrist = B("Wrist.L"), finger = B("Middle2.L") };
        armR = new Arm { upper = B("UpperArm.R"), lower = B("LowerArm.R"), wrist = B("Wrist.R"), finger = B("Middle2.R") };
        CollectBodyRenderers();
        if (TryGetComponent(out CharacterLook look)) look.Changed += CollectBodyRenderers;
        if (bodyBone == null || legL.upper == null || legL.end == null) Debug.LogWarning($"[{name}] astronaut rig bones not found: IK off");
    }

    // Everything that is the person (body parts, helmet, backpack, taped camera), not the hotbar items.
    void CollectBodyRenderers()
    {
        var list = new List<Renderer>(); var modes = new List<ShadowCastingMode>();
        foreach (var r in GetComponentsInChildren<Renderer>(true))
        {
            if (r.GetComponentInParent<ActorItem>() != null) continue;
            list.Add(r); modes.Add(r.shadowCastingMode == ShadowCastingMode.ShadowsOnly ? ShadowCastingMode.On : r.shadowCastingMode);
        }
        bodyRenderers = list.ToArray(); bodyShadowModes = list.Count > 0 ? modes.ToArray() : new ShadowCastingMode[0];
    }
    ShadowCastingMode[] bodyShadowModes = new ShadowCastingMode[0];

    void BuildGraph()
    {
        if (animator == null || idle == null) return;
        clipList = new[] { idle, walk, run, runBack, runLeft, runRight };
        graph = PlayableGraph.Create(name + " animation");
        graph.SetTimeUpdateMode(DirectorUpdateMode.GameTime);
        var output = AnimationPlayableOutput.Create(graph, "body", animator);
        mixer = AnimationMixerPlayable.Create(graph, clipList.Length);
        for (int i = 0; i < clipList.Length; i++)
        {
            var c = AnimationClipPlayable.Create(graph, clipList[i] != null ? clipList[i] : idle);
            c.SetApplyFootIK(false);
            if (i > 0) c.SetSpeed(0);       // locomotion clips are driven by Phase
            graph.Connect(c, 0, mixer, i);
            clips.Add(c);
        }
        mixer.SetInputWeight(0, 1);
        output.SetSourcePlayable(mixer);
        animator.applyRootMotion = false;
        graph.Play();
    }

    // ---------------------------------------------------------------- control

    protected override void OnControlled(Camera cam)
    {
        savedNear = cam.nearClipPlane;
        cameraHome = cam.transform.parent;
        if (cam.transform.parent != null) cam.transform.SetParent(null, true);
        cam.nearClipPlane = view == ViewMode.FirstPerson ? firstPersonNearClip : 0.1f;
        yaw = transform.eulerAngles.y;
        if (hands == null)
        {
            hands = new GameObject("First Person Hands").AddComponent<FirstPersonHands>();
            hands.Init(this);
        }
        hands.Attach(cam.transform);
        hands.gameObject.SetActive(view == ViewMode.FirstPerson);
        var soil = FindObjectOfType<SoilRenderer>();
        if (soil != null) { soilTargetBefore = soil.target; soil.target = transform; }
    }
    Transform soilTargetBefore;

    protected override void OnReleased()
    {
        if (View != null)
        {
            View.nearClipPlane = savedNear > 0 ? savedNear : 0.3f;
            if (cameraHome != null) View.transform.SetParent(cameraHome, true);
        }
        if (hands != null) hands.gameObject.SetActive(false);
        var soil = FindObjectOfType<SoilRenderer>();
        if (soil != null && soil.target == transform) soil.target = soilTargetBefore;
        planarVel = Vector3.zero;
    }

    public void SetView(ViewMode m)
    {
        view = m;
        if (View != null) View.nearClipPlane = m == ViewMode.FirstPerson ? firstPersonNearClip : 0.1f;
        if (hands != null) hands.gameObject.SetActive(IsControlled && m == ViewMode.FirstPerson);
    }

    public void SetSuitCameraMount(SuitCameraMount m) { suitCameraMount = m; PlaceSuitCamera(); }

    void PlaceSuitCamera()
    {
        if (suitCamera == null) return;
        var t = suitCamera.transform;
        switch (suitCameraMount)
        {
            case SuitCameraMount.Helmet:   // top front of the helmet, looks where the astronaut looks
                t.SetParent(Look, false); t.localPosition = new Vector3(0, 0.2f, 0.2f); t.localRotation = Quaternion.Euler(4, 0, 0); break;
            case SuitCameraMount.Chest:    // chest pack, follows the body
                t.SetParent(transform, false); t.localPosition = new Vector3(0, 1.3f, 0.3f); t.localRotation = Quaternion.Euler(6, 0, 0); break;
            default:                       // right shoulder
                t.SetParent(transform, false); t.localPosition = new Vector3(0.26f, 1.52f, 0.12f); t.localRotation = Quaternion.Euler(4, 0, 0); break;
        }
    }

    // ---------------------------------------------------------------- update

    void Update()
    {
        bool input = HasInput && !scripted;
        if (HasInput && Cursor.lockState != CursorLockMode.Locked) { Cursor.lockState = CursorLockMode.Locked; Cursor.visible = false; }

        // look
        Vector2 md = Vector2.zero;
        if (input) md = new Vector2(Input.GetAxis("Mouse X"), Input.GetAxis("Mouse Y")) * mouseSensitivity;
        if (scripted) { md = new Vector2(scriptYawRate * Time.deltaTime, 0); pitch = scriptPitch; }
        MouseDelta = md;
        yaw += md.x;
        pitch = Mathf.Clamp(pitch - md.y, -80f, 80f);
        transform.rotation = Quaternion.Euler(0, yaw, 0);

        // keys
        Vector2 move = Vector2.zero; bool runKey = false, jump = false;
        if (input)
        {
            move = new Vector2((Input.GetKey(KeyCode.D) ? 1 : 0) - (Input.GetKey(KeyCode.A) ? 1 : 0),
                               (Input.GetKey(KeyCode.W) ? 1 : 0) - (Input.GetKey(KeyCode.S) ? 1 : 0));
            runKey = Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift);
            jump = Input.GetKeyDown(KeyCode.Space);
            crouchHeld = Input.GetKey(KeyCode.LeftControl) || Input.GetKey(KeyCode.RightControl);
            if (Input.GetKeyDown(KeyCode.V)) SetView(view == ViewMode.FirstPerson ? ViewMode.ThirdPerson : ViewMode.FirstPerson);
            if (Input.GetKeyDown(KeyCode.M)) SetSuitCameraMount((SuitCameraMount)(((int)suitCameraMount + 1) % 3));
            if (Input.GetKeyDown(KeyCode.P)) showSuitCamera = !showSuitCamera;
        }
        else if (scripted)
        {
            move = scriptMove; runKey = scriptRun; jump = scriptJump; crouchHeld = scriptCrouch; scriptJump = false;
        }
        else crouchHeld = false;
        if (move.sqrMagnitude > 1) move.Normalize();

        // crouch: stand up only if there is room
        float targetCrouch = crouchHeld ? 1 : 0;
        if (!crouchHeld && Crouch > 0.01f)
        {
            Vector3 p0 = transform.position + Vector3.up * (cc.radius + 0.05f);
            if (Physics.SphereCast(p0, cc.radius * 0.9f, Vector3.up, out var hit, standHeight - 2 * cc.radius, ~0, QueryTriggerInteraction.Ignore)
                && hit.collider != cc) targetCrouch = Crouch;
        }
        Crouch = Mathf.MoveTowards(Crouch, targetCrouch, Time.deltaTime * 4f);
        float h = Mathf.Lerp(standHeight, crouchHeight, Crouch);
        cc.height = h; cc.center = new Vector3(0, h / 2 + cc.skinWidth, 0);
        Look.localPosition = new Vector3(0, Mathf.Lerp(eyeHeight, crouchEyeHeight, Crouch), Mathf.Lerp(0.1f, 0.2f, Crouch));
        Look.localRotation = Quaternion.Euler(pitch, 0, 0);

        // horizontal velocity
        float speed = Crouch > 0.5f ? crouchSpeed : runKey ? runSpeed : walkSpeed;
        Vector3 wish = transform.TransformDirection(new Vector3(move.x, 0, move.y)) * speed;
        float accel = Grounded ? acceleration : acceleration * 0.15f;
        planarVel = Vector3.MoveTowards(planarVel, wish, accel * Time.deltaTime);

        // vertical
        Grounded = cc.isGrounded;
        if (Grounded)
        {
            if (!wasGrounded && airTime > 0.15f) { LandImpact = Mathf.Max(LandImpact, -fallSpeed); Landed?.Invoke(-fallSpeed); }
            airTime = 0;
            fallSpeed = -2f;   // keeps the controller pressed onto slopes
            if (jump && Crouch < 0.5f) fallSpeed = Mathf.Sqrt(2 * 9.81f * jumpHeight);
        }
        else
        {
            airTime += Time.deltaTime;
            fallSpeed -= 9.81f * Time.deltaTime;
        }
        wasGrounded = Grounded;
        LandImpact = Mathf.MoveTowards(LandImpact, 0, Time.deltaTime * 8f);

        Vector3 before = transform.position;
        cc.Move((planarVel + Vector3.up * fallSpeed) * Time.deltaTime);
        Velocity = Time.deltaTime > 0 ? (transform.position - before) / Time.deltaTime : Vector3.zero;
        if (Grounded && fallSpeed > 0) Grounded = false;

        Animate();
    }

    void OnControllerColliderHit(ControllerColliderHit hit)
    {
        var rb = hit.rigidbody;
        if (rb == null || hit.moveDirection.y < -0.3f) return;
        if (rb.isKinematic)
        {
            var loose = rb.GetComponent<LooseStone>();
            if (loose == null) return;
            rb.isKinematic = false;
        }
        // shove it about as hard as a walking person would, limited for light things
        Vector3 push = new Vector3(hit.moveDirection.x, 0, hit.moveDirection.z) * planarVel.magnitude;
        rb.AddForceAtPosition(push * Mathf.Min(mass, rb.mass * 4f) * 0.5f, hit.point, ForceMode.Impulse);
    }

    // ---------------------------------------------------------------- animation

    void Animate()
    {
        if (!mixer.IsValid()) return;
        Vector3 local = transform.InverseTransformDirection(Grounded ? Velocity : planarVel);
        local.y = 0;
        float s = local.magnitude;
        MoveBlend = Mathf.MoveTowards(MoveBlend, Mathf.Clamp01(s / 0.25f), Time.deltaTime * 5f);
        Vector3 d = s > 1e-3f ? local / s : Vector3.forward;

        float fwd = Mathf.Max(0, d.z), back = Mathf.Max(0, -d.z), left = Mathf.Max(0, -d.x), right = Mathf.Max(0, d.x);
        float sum = fwd + back + left + right; if (sum < 1e-4f) { fwd = 1; sum = 1; }
        fwd /= sum; back /= sum; left /= sum; right /= sum;
        float runT = Mathf.InverseLerp(walkSpeed, runSpeed, s);
        // in the air: hold the pose (legs are tucked by IK)
        float m = Grounded ? MoveBlend : MoveBlend * 0.3f;
        float[] w = { 1 - m, m * fwd * (1 - runT), m * fwd * runT, m * back, m * left, m * right };
        for (int i = 0; i < w.Length; i++) mixer.SetInputWeight(i, w[i]);

        // one phase for all locomotion clips: cycles per second from the speed each clip was made for
        float rate = 0;
        float[] clipSpeed = { 1, walkClipSpeed, runClipSpeed, backClipSpeed, sideClipSpeed, sideClipSpeed };
        float wl = 0;
        for (int i = 1; i < w.Length; i++)
        {
            if (clipList[i] == null) continue;
            float sp = Mathf.Max(s, 0.6f * clipSpeed[i] * (i == 1 ? 0.6f : 0.4f));   // slow walking still steps
            rate += w[i] * sp / Mathf.Max(clipSpeed[i], 0.1f) / clipList[i].length; wl += w[i];
        }
        if (wl > 1e-4f && Grounded) Phase = Mathf.Repeat(Phase + rate / wl * Time.deltaTime, 1f);
        for (int i = 1; i < clips.Count; i++) if (clipList[i] != null) clips[i].SetTime(Phase * clipList[i].length);
    }

    // After the Animator: crouch, feet on the ground, jumping legs, arms for items, head follows the look.
    void LateUpdate()
    {
        if (bodyBone != null && legL.upper != null)
        {
            Vector3 up = transform.up;
            float rootY = transform.position.y;
            float drop = Crouch * crouchHipDrop;
            float tuck = Grounded ? 0 : Mathf.Clamp01(airTime * 4f) * 0.22f;
            float minOffset = 0;
            foreach (var leg in new[] { legL, legR })
            {
                leg.animFoot = leg.foot.position;
                float target = 0;
                if (Grounded) target = GroundOffset(leg.foot.position, rootY);
                leg.offset = Mathf.Lerp(leg.offset, target, 1 - Mathf.Exp(-Time.deltaTime * 18f));
                minOffset = Mathf.Min(minOffset, leg.offset);
            }
            drop += -minOffset + LandImpact * 0.04f;
            hipDropSmooth = Mathf.Lerp(hipDropSmooth, drop, 1 - Mathf.Exp(-Time.deltaTime * 15f));
            bodyBone.position -= up * hipDropSmooth;
            foreach (var leg in new[] { legL, legR })
            {
                Vector3 f = leg.animFoot + up * (leg.offset + tuck) + transform.forward * tuck * 0.3f;
                leg.foot.position = f;
                Vector3 pole = leg.lower.position + transform.forward * 0.5f + up * 0.1f;
                TwoBoneIK(leg.upper, leg.lower, leg.end, f, pole);
            }
        }

        var item = Hotbar != null ? Hotbar.Current : null;
        if (item != null && item.RaisedInFront && armR.upper != null)
        {
            Vector3 c = transform.position + Vector3.up * (1.28f - Crouch * crouchHipDrop) + transform.forward * 0.42f;
            foreach (var (arm, side) in new[] { (armR, 1f), (armL, -1f) })
            {
                Vector3 tgt = c + transform.right * side * 0.2f - transform.forward * 0.04f;
                Vector3 pole = arm.lower.position - up_() * 0.3f + transform.right * side * 0.3f - transform.forward * 0.2f;
                TwoBoneIK(arm.upper, arm.lower, arm.wrist, tgt, pole);
            }
        }

        // head and neck share the pitch (others see where the astronaut looks)
        if (neck != null && head != null)
        {
            var q = Quaternion.AngleAxis(pitch * 0.35f, transform.right);
            neck.rotation = q * neck.rotation;
            head.rotation = q * head.rotation;
        }

        if (item != null) item.PoseWorld(this, armR.wrist, armL.wrist);
        if (logArms && item != null && item.RaisedInFront && armR.wrist != null)
            UnityEngine.Debug.Log($"[Astronaut] arms: wrist R {armR.wrist.position:F2} L {armL.wrist.position:F2}, root {transform.position:F2}, fwd {transform.forward:F2}");
        if (IsControlled) PlaceViewCamera();
        RenderSuitCameraPreview();
    }

    Vector3 up_() => transform.up;

    readonly RaycastHit[] hits = new RaycastHit[8];
    float GroundOffset(Vector3 foot, float rootY)
    {
        Vector3 o = new Vector3(foot.x, rootY + 0.5f, foot.z);
        int n = Physics.RaycastNonAlloc(o, Vector3.down, hits, 1.0f, ~0, QueryTriggerInteraction.Ignore);
        float best = float.NaN;
        for (int i = 0; i < n; i++)
        {
            if (hits[i].collider == cc || hits[i].collider.attachedRigidbody != null && !hits[i].collider.attachedRigidbody.isKinematic) continue;
            float y = hits[i].point.y - rootY;
            if (float.IsNaN(best) || y > best) best = y;
        }
        return float.IsNaN(best) ? 0 : Mathf.Clamp(best, -0.35f, 0.3f);
    }

    /// <summary>Two-bone IK: bend a-b-c so c reaches <paramref name="target"/>, middle joint towards <paramref name="pole"/>.</summary>
    public static void TwoBoneIK(Transform a, Transform b, Transform c, Vector3 target, Vector3 pole)
    {
        if (a == null || b == null || c == null) return;
        Vector3 pa = a.position;
        float la = Vector3.Distance(pa, b.position), lb = Vector3.Distance(b.position, c.position);
        Vector3 to = target - pa;
        float lt = Mathf.Clamp(to.magnitude, Mathf.Abs(la - lb) + 1e-3f, la + lb - 1e-4f);
        Vector3 dir = to.sqrMagnitude > 1e-8f ? to.normalized : Vector3.down;
        Vector3 bend = Vector3.ProjectOnPlane(pole - pa, dir);
        if (bend.sqrMagnitude < 1e-8f) bend = Vector3.ProjectOnPlane(b.position - pa, dir);
        bend.Normalize();
        float cosA = Mathf.Clamp((la * la + lt * lt - lb * lb) / (2 * la * lt), -1, 1);
        float sinA = Mathf.Sqrt(1 - cosA * cosA);
        Vector3 knee = pa + (dir * cosA + bend * sinA) * la;
        a.rotation = Quaternion.FromToRotation(b.position - pa, knee - pa) * a.rotation;
        b.rotation = Quaternion.FromToRotation(c.position - b.position, target - b.position) * b.rotation;
    }

    // ---------------------------------------------------------------- cameras

    void PlaceViewCamera()
    {
        var cam = View;
        if (cam == null) return;
        if (view == ViewMode.FirstPerson)
        {
            // gentle head bob from the walk phase (the model's own head bob would be too much on screen)
            float bob = Grounded ? MoveBlend * Mathf.Min(Velocity.magnitude / runSpeed, 1) : 0;
            Vector3 off = new Vector3(Mathf.Sin(Phase * Mathf.PI * 2) * 0.012f, Mathf.Abs(Mathf.Cos(Phase * Mathf.PI * 2)) * 0.025f - 0.0125f, 0) * bob;
            off.y -= LandImpact * 0.03f;
            cam.transform.SetPositionAndRotation(Look.TransformPoint(off), Look.rotation);
        }
        else
        {
            Vector3 pivot = transform.position + Vector3.up * (Look.localPosition.y + 0.1f);
            Quaternion r = Quaternion.Euler(pitch, yaw + thirdPersonOrbit, 0);
            Vector3 want = pivot + r * new Vector3(thirdPersonOrbit == 0 ? 0.45f : 0, 0.15f, -thirdPersonDistance);
            Vector3 dir = want - pivot;
            float dist = dir.magnitude;
            if (Physics.SphereCast(pivot, 0.15f, dir / dist, out var hit, dist, ~0, QueryTriggerInteraction.Ignore) && hit.collider != cc)
                want = pivot + dir / dist * Mathf.Max(0.3f, hit.distance - 0.05f);
            cam.transform.SetPositionAndRotation(want, r);
        }
    }

    void RenderSuitCameraPreview()
    {
        if (!showSuitCamera || suitCamera == null || !IsControlled) return;
        if (pipRT == null) pipRT = new RenderTexture(480, 360, 24) { name = "Suit camera preview" };
        var prev = suitCamera.targetTexture;
        suitCamera.targetTexture = pipRT;
        suitCamera.Render();
        suitCamera.targetTexture = prev;
    }

    // Each camera sees: the view camera in first person -> body only as a shadow (it would fill the screen), the
    // hands; every other camera (the rover's, the suit camera, third person) -> the whole body, no hands.
    void PerCamera(Camera cam)
    {
        bool fpView = IsControlled && view == ViewMode.FirstPerson && cam == View;
        for (int i = 0; i < bodyRenderers.Length; i++)
        {
            var r = bodyRenderers[i];
            if (r == null) continue;
            var normal = bodyShadowModes[i];
            // first person: body only as a shadow (things that cast none, like the glass helmet, not at all)
            if (fpView) { r.shadowCastingMode = ShadowCastingMode.ShadowsOnly; r.forceRenderingOff = normal == ShadowCastingMode.Off; }
            else { r.shadowCastingMode = normal; r.forceRenderingOff = false; }
        }
        if (Hotbar != null) foreach (var it in Hotbar.items) it.SetWorldVisible(!fpView);
        if (hands != null) hands.SetVisible(fpView);
    }

    public override Vector3 Focus => transform.position + Vector3.up * 1.2f;

    /// <summary>Put the astronaut somewhere else (tests, spawning).</summary>
    public void Teleport(Vector3 p, float newYaw)
    {
        cc.enabled = false;
        transform.SetPositionAndRotation(p, Quaternion.Euler(0, newYaw, 0));
        yaw = newYaw; planarVel = Vector3.zero; fallSpeed = 0;
        cc.enabled = true;
    }

    /// <summary>Grip point and direction of a hand of the body model (for world items).</summary>
    public void HandFrame(bool right, out Vector3 pos, out Quaternion rot)
    {
        var arm = right ? armR : armL;
        if (arm.wrist == null) { pos = transform.position + Vector3.up; rot = transform.rotation; return; }
        Vector3 fingers = arm.finger != null ? arm.finger.position - arm.wrist.position : -transform.up;
        pos = arm.wrist.position + fingers * 0.6f;
        rot = Quaternion.LookRotation(fingers.normalized, transform.forward);
    }
}
