using System;
using System.Collections.Generic;
using System.Linq;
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
///   Parkour mode (AstronautParkour.cs): jump, look down, tap Ctrl three times in the air.
///   K go limp (a ragdoll), K again get up (AstronautLimp.cs).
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
public partial class AstronautController : Actor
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
    public float crouchHeight = 1.1f;
    public float eyeHeight = 1.64f;
    public float crouchEyeHeight = 1.05f;
    public float crouchHipDrop = 0.46f;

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
    /// <summary>The pose being held (pose wheel), or null. Overrides the held item's hands; the item stays in the hand.</summary>
    public ActorPose Pose
    {
        get => pose;
        set { pose = value; if (value != null && Hotbar != null && Hotbar.Current is SignItem s) s.raised = false; }
    }
    ActorPose pose;
    /// <summary>The mouse is busy elsewhere (pose wheel): don't turn.</summary>
    [NonSerialized] public bool lookLocked;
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
    /// <summary>The chest bone of the body model (tests).</summary>
    public Transform ChestBone => chest;
    Leg legL, legR;
    Arm armL, armR;
    Renderer[] bodyRenderers;

    class Leg { public Transform upper, lower, end, foot, toe; public float offset, pkGround; public Vector3 animFoot; }
    class Arm
    {
        public Transform upper, lower, wrist, finger, thumb;
        public Transform[][] fingers;   // index, middle, ring, pinky: segments 2..4
        public Transform[] thumbs;      // thumb segments 2..3
        public float weight;
        public ActorItem.HandTarget last;
        public Vector3 wristScale;      // the wrist bone's own scale (before HandScale)
    }

    /// <summary>The character models' hands are big for their arms (wrist to knuckles ~0.15 m, a real hand's ~0.10 m, with
    /// arms of 0.42 m): every body's hands are drawn at this size (the wrist bone scaled, fingers and skin with it). Items
    /// measure the hand's bones (WristForGrip, WristForThumbTip, HandFrame), so they fit whatever this is.</summary>
    public static float HandScale = 0.75f;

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
        Health = GetComponent<ActorHealth>() ?? gameObject.AddComponent<ActorHealth>();
        Health.Name = displayName;
        Health.Dying += OnDying;
        FindRig();
        if (TryGetComponent(out CharacterLook look)) look.Changed += LookChanged;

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
        if (TryGetComponent(out CharacterLook look)) look.Changed -= LookChanged;
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void ResetStatics() { count = 0; }

    void Start()
    {
        BuildGraph();
        CollectBodyRenderers();
        Camera.onPreCull += PerCamera;
    }

    // Bones, Animator and clips of the current skeleton (CharacterLook swaps it per body type: Masculine / Feminine).
    void FindRig()
    {
        TryGetComponent(out CharacterLook look);
        Transform skel = look != null && look.skeleton != null ? look.skeleton : null;
        if (skel != null && skel.TryGetComponent(out Animator a)) animator = a;
        if (animator == null) animator = GetComponentInChildren<Animator>();
        var rig = look != null ? look.Rig : null;
        if (rig != null && rig.idle != null)
        {
            idle = rig.idle; walk = rig.walk; run = rig.run; runBack = rig.runBack; runLeft = rig.runLeft; runRight = rig.runRight;
            walkClipSpeed = rig.walkClipSpeed; runClipSpeed = rig.runClipSpeed; backClipSpeed = rig.backClipSpeed; sideClipSpeed = rig.sideClipSpeed;
        }
        var all = new Dictionary<string, Transform>();
        foreach (var t in (skel != null ? skel : transform).GetComponentsInChildren<Transform>(true)) if (!all.ContainsKey(t.name)) all[t.name] = t;
        Transform B(string n) => all.TryGetValue(n, out var t) ? t : null;
        bodyBone = B("Body"); neck = B("Neck"); head = B("Head"); chest = B("Chest");
        legL = new Leg { upper = B("UpperLeg.L"), lower = B("LowerLeg.L"), end = B("LowerLeg.L_end"), foot = B("Foot.L"), toe = B("Foot.L_end") };
        legR = new Leg { upper = B("UpperLeg.R"), lower = B("LowerLeg.R"), end = B("LowerLeg.R_end"), foot = B("Foot.R"), toe = B("Foot.R_end") };
        Arm MakeArm(string s) => new Arm
        {
            upper = B("UpperArm." + s), lower = B("LowerArm." + s), wrist = B("Wrist." + s), finger = B("Middle2." + s), thumb = B("Thumb2." + s),
            fingers = new[] { "Index", "Middle", "Ring", "Pinky" }.Select(f => new[] { B($"{f}2.{s}"), B($"{f}3.{s}"), B($"{f}4.{s}"), B($"{f}4.{s}_end") }).ToArray(),
            thumbs = new[] { B("Thumb2." + s), B("Thumb3." + s), B($"Thumb3.{s}_end") },
        };
        var oldL = armL; var oldR = armR;
        armL = MakeArm("L"); armR = MakeArm("R");
        // the same skeleton again (a new look on it): its wrists are scaled already, keep their own scale
        foreach (var (arm, old) in new[] { (armL, oldL), (armR, oldR) })
            if (arm.wrist != null) arm.wristScale = old != null && old.wrist == arm.wrist ? old.wristScale : arm.wrist.localScale;
        CollectBodyRenderers();
        if (bodyBone == null || legL.upper == null || legL.end == null) Debug.LogWarning($"[{name}] astronaut rig bones not found: IK off");
    }

    void LookChanged()
    {
        if (TryGetComponent(out CharacterLook look) && look.skeleton != null && (animator == null || animator.transform != look.skeleton))
        {
            // new skeleton (body type): its bones, its clips, a graph on its Animator
            bool running = graph.IsValid();
            if (running) graph.Destroy();
            FindRig();
            if (running) BuildGraph();
        }
        CollectBodyRenderers();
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
        headRenderers.Clear(); suitCamRenderers.Clear();
        if (TryGetComponent(out CharacterLook look))
            foreach (var g in look.HeadObjects) if (g != null) foreach (var r in g.GetComponentsInChildren<Renderer>(true)) headRenderers.Add(r);
        if (head != null) foreach (var r in GetComponentsInChildren<SkinnedMeshRenderer>(true)) if (r.name.Contains("Head")) headRenderers.Add(r);
        if (suitCamera != null) foreach (var r in suitCamera.GetComponentsInChildren<Renderer>(true)) suitCamRenderers.Add(r);
    }
    ShadowCastingMode[] bodyShadowModes = new ShadowCastingMode[0];

    void BuildGraph()
    {
        if (animator == null || idle == null) return;
        clipList = new[] { idle, walk, run, runBack, runLeft, runRight };
        clips.Clear();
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

    // ---------------------------------------------------------------- health and death

    /// <summary>Hidden health (ActorHealth): hits from weapons, regeneration, death.</summary>
    public ActorHealth Health { get; private set; }
    /// <summary>Dead: the body is a ragdoll, nobody controls it, it doesn't come back.</summary>
    public bool Dead => Health != null && Health.Dead;
    public override bool CanControl => !Dead;
    /// <summary>The head bone (death view, tests).</summary>
    public Transform HeadBone => head;

    /// <summary>Just before the ragdoll: let go of the controls, stop animating and walking, drop what can lie in the world
    /// (the shotgun: someone else can pick it up), put the rest away.</summary>
    void OnDying()
    {
        if (IsControlled)
        {
            Release();
            // the view stays in the eyes as the body falls (the ragdoll is made right after this)
            if (SimMenu.Instance != null && head != null) SimMenu.Instance.StartDeathView(Look, head, null);
            else SimMenu.NetToast("YOU DIED");
        }
        scripted = false;
        limp = LimpState.None; getUpQueued = false;      // a limp body just stays down (its ragdoll is the dead one)
        if (cc != null) cc.enabled = false;
        if (graph.IsValid()) graph.Stop();
        if (animator != null) animator.enabled = false;
        if (TryGetComponent(out Footprints fp)) fp.enabled = false;
        if (Hotbar != null)
        {
            var it = Hotbar.Current;
            if (it != null) it.SetSelected(false);
            Vector3 at = (chest != null ? chest.position : transform.position + Vector3.up) + transform.forward * 0.3f;
            foreach (var item in Hotbar.items.ToArray())
                if (item != null && ItemPickup.DropKind(item.itemName, at, transform.rotation * Quaternion.Euler(0, 90, 90), Velocity) != null)
                    Destroy(item.gameObject);
            Hotbar.enabled = false;
        }
        Velocity = Vector3.zero;
    }

    /// <summary>Tests: look at a point now (yaw and pitch), as the mouse would.</summary>
    public void FaceTowards(Vector3 p)
    {
        Vector3 d = p - (Look != null ? Look.position : transform.position + Vector3.up * eyeHeight);
        if (d.sqrMagnitude < 1e-6f) return;
        yaw = Mathf.Atan2(d.x, d.z) * Mathf.Rad2Deg;
        pitch = -Mathf.Atan2(d.y, new Vector2(d.x, d.z).magnitude) * Mathf.Rad2Deg;
        transform.rotation = Quaternion.Euler(0, yaw, 0);
        if (Look != null) Look.localRotation = Quaternion.Euler(pitch, 0, 0);
    }

    // ---------------------------------------------------------------- control

    protected override void OnControlled(Camera cam)
    {
        savedNear = cam.nearClipPlane;
        baseFov = -1;
        cameraHome = cam.transform.parent;
        if (cam.transform.parent != null) cam.transform.SetParent(null, true);
        cam.nearClipPlane = view == ViewMode.FirstPerson ? firstPersonNearClip : 0.1f;
        yaw = transform.eulerAngles.y;
        var soil = FindObjectOfType<SoilRenderer>();
        if (soil != null) { soilTargetBefore = soil.target; soil.target = transform; }
    }
    Transform soilTargetBefore;

    protected override void OnReleased()
    {
        if (View != null)
        {
            View.nearClipPlane = savedNear > 0 ? savedNear : 0.3f;
            if (baseFov > 0) View.fieldOfView = baseFov;
            if (cameraHome != null) View.transform.SetParent(cameraHome, true);
        }
        var soil = FindObjectOfType<SoilRenderer>();
        if (soil != null && soil.target == transform) soil.target = soilTargetBefore;
        planarVel = Vector3.zero;
    }

    public void SetView(ViewMode m)
    {
        view = m;
        if (View != null) View.nearClipPlane = m == ViewMode.FirstPerson ? firstPersonNearClip : 0.1f;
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
        if (Dead) return;
        if (LimpUpdate()) return;
        bool input = HasInput && !scripted;
        if (HasInput && Cursor.lockState != CursorLockMode.Locked) { Cursor.lockState = CursorLockMode.Locked; Cursor.visible = false; }

        // look
        Vector2 md = Vector2.zero;
        if (input && !lookLocked) md = new Vector2(Input.GetAxis("Mouse X"), Input.GetAxis("Mouse Y")) * mouseSensitivity / ViewZoom;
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
        ParkourGesture();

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
        Look.localRotation = Quaternion.Euler(pitch, 0, 0);   // position: follows the head, LateUpdate
        if (mantle.active) { UpdateMantle(); Animate(); return; }

        // horizontal velocity
        float speed = Crouch > 0.5f ? crouchSpeed : runKey ? RunSpeed : WalkSpeed;
        Vector3 wish = transform.TransformDirection(new Vector3(move.x, 0, move.y)) * speed;
        float accel = Grounded ? Acceleration : Acceleration * AirControl;
        planarVel = Vector3.MoveTowards(planarVel, wish, accel * Time.deltaTime);

        // vertical
        Grounded = cc.isGrounded;
        if (Grounded)
        {
            if (!wasGrounded && airTime > 0.15f) { LandImpact = Mathf.Max(LandImpact, -fallSpeed); Landed?.Invoke(-fallSpeed); }
            airTime = 0;
            fallSpeed = -2f;   // keeps the controller pressed onto slopes
            if (jump && Crouch < 0.5f) fallSpeed = Mathf.Sqrt(2 * 9.81f * JumpHeight);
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
        if (!Grounded && Parkour && move.y > 0.3f) TryStartMantle();

        Animate();
    }

    void OnControllerColliderHit(ControllerColliderHit hit)
    {
        var rb = hit.rigidbody;
        if (rb == null || hit.moveDirection.y < -0.3f || SimFlake.Net.NetSession.IsClient) return;   // the host's world: not ours to push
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
        float runT = Mathf.InverseLerp(WalkSpeed, RunSpeed, s);
        RunBlend = runT;
        // in the air: hold the pose (legs are tucked by IK)
        float m = Grounded ? MoveBlend : MoveBlend * 0.3f;
        float[] w = { 1 - m, m * fwd * (1 - runT), m * fwd * runT, m * back, m * left, m * right };
        for (int i = 0; i < w.Length; i++) mixer.SetInputWeight(i, w[i]);

        // one phase for all locomotion clips: cycles per second from the speed each clip was made for
        float rate = 0;
        float st = Parkour ? parkourStride : 1f;   // parkour: longer strides, else the legs would spin at 7 m/s
        float[] clipSpeed = { 1, walkClipSpeed, runClipSpeed * st, backClipSpeed * st, sideClipSpeed * st, sideClipSpeed * st };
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
        if (Dead) return;
        if (armL != null && armL.wrist != null) armL.wrist.localScale = armL.wristScale * HandScale;
        if (armR != null && armR.wrist != null) armR.wrist.localScale = armR.wristScale * HandScale;
        if (LimpLateUpdate()) return;
        if (bodyBone != null && legL.upper != null)
        {
            Vector3 up = transform.up;
            float rootY = transform.position.y;
            float drop = Crouch * crouchHipDrop;
            float tuck = mantle.active ? 0 : Grounded ? 0 : Mathf.Clamp01(airTime * 4f) * 0.22f;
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
            ParkourPelvis();   // sprint bounce / lean / twist, mantle lean (AstronautParkour.cs)
            foreach (var leg in new[] { legL, legR })
            {
                Vector3 f = leg.animFoot + up * (leg.offset + tuck) + transform.forward * tuck * 0.3f;
                Vector3 pole = leg.lower.position + transform.forward * 0.5f + up * 0.1f;
                ParkourFoot(leg, leg == legR ? 1f : -1f, ref f, ref pole);
                leg.foot.position = f;
                TwoBoneIK(leg.upper, leg.lower, leg.end, f, pole);
            }
        }

        ParkourLean();

        // head and neck share the pitch (others see where the astronaut looks)
        if (neck != null && head != null)
        {
            var q = Quaternion.AngleAxis(pitch * 0.35f, transform.right);
            neck.rotation = q * neck.rotation;
            head.rotation = q * head.rotation;
        }
        FollowHead();
        ExaggerateArms();

        // the item's hands: the body's own arms (everyone, the rover included, sees what the player sees)
        var item = Hotbar != null ? Hotbar.Current : null;
        var rt = new ActorItem.HandTarget(); var lt = new ActorItem.HandTarget();
        UpdateCarry(Pose == null ? item : null);
        if (Pose != null) Pose.Targets(this, ref rt, ref lt);
        else if (item != null) item.ArmTargets(this, ref rt, ref lt);
        ParkourHands(item, ref rt, ref lt);
        float sinceSwitch = Hotbar != null ? Time.time - Hotbar.SwitchedAt : 10f;
        float dip = sinceSwitch < 0.4f ? Mathf.Sin(sinceSwitch / 0.4f * Mathf.PI) : 0f;   // hand drops while switching
        ApplyArm(armR, 1f, rt, dip);
        ApplyArm(armL, -1f, lt, dip);

        if (item != null) item.PoseWorld(this);
        if (logArms && armR.finger != null)
        {
            Vector3 f = (armR.finger.position - armR.wrist.position).normalized, th = (armR.thumb.position - armR.wrist.position).normalized;
            Vector3 tip = armR.fingers[1][3].position - armR.fingers[1][0].position;
            UnityEngine.Debug.Log($"[Astronaut] right hand: fingers {f:F2} thumb {th:F2} cross(f,th) {Vector3.Cross(f, th).normalized:F2} middle 2->tip {tip:F3} (|{tip.magnitude:F3}|), " +
                                  $"tip along fingers {Vector3.Dot(tip, f):F3}, look fwd {Look.forward:F2}");
        }
        if (logArms && armR.wrist != null)
        {
            UnityEngine.Debug.Log($"[Astronaut] arms: wrist R {armR.wrist.position:F2} L {armL.wrist.position:F2}, root {transform.position:F2}, fwd {transform.forward:F2}");
            Vector3 B(Transform x) => transform.InverseTransformPoint(x.position);
            UnityEngine.Debug.Log($"[Astronaut] right arm (body frame): shoulder {B(armR.upper):F3} elbow {B(armR.lower):F3} wrist {B(armR.wrist):F3} " +
                                  $"(upper {Vector3.Distance(armR.upper.position, armR.lower.position):F3} m, fore {Vector3.Distance(armR.lower.position, armR.wrist.position):F3} m), eye {B(Look):F3}");
        }
        if (IsControlled) PlaceViewCamera();
        RenderSuitCameraPreview();
    }

    // The eye point (Look) rides on the head bone, smoothed a little, so first person sits in the body: crouching,
    // landing and the walk move the view the way they move the head.
    Vector3 eyeSmooth; bool eyeInit;
    void FollowHead()
    {
        Vector3 want;
        if (head != null)
        {
            Vector3 lookFwd = transform.rotation * Quaternion.Euler(pitch, 0, 0) * Vector3.forward;
            want = transform.InverseTransformPoint(head.position + transform.up * 0.1f + lookFwd * 0.09f);
        }
        else want = new Vector3(0, Mathf.Lerp(eyeHeight, crouchEyeHeight, Crouch), 0.1f);
        want.y -= EyeBob;   // first person steadies most of the sprint bounce (the head does, in people)
        eyeSmooth = eyeInit ? Vector3.Lerp(eyeSmooth, want, 1 - Mathf.Exp(-Time.deltaTime * 14f)) : want;
        eyeInit = true;
        Look.localPosition = eyeSmooth;
    }

    void ApplyArm(Arm arm, float side, ActorItem.HandTarget t, float dip)
    {
        if (arm.upper == null || arm.wrist == null) return;
        if (t.active) arm.last = t;
        arm.weight = Mathf.MoveTowards(arm.weight, t.active ? 1f - dip : 0f, Time.deltaTime * ArmBlendRate);
        float w = arm.weight;
        if (w < 1e-3f) return;
        var h = t.active ? t : arm.last;
        if (h.ik)
        {
            float wi = w * (1f - Mathf.Clamp01(h.animBlend));
            Vector3 target = Vector3.Lerp(arm.wrist.position, h.position, wi);
            Vector3 pole = h.hasPole ? h.pole : arm.lower.position - transform.up * 0.3f + transform.right * side * 0.25f - transform.forward * 0.1f;
            if (wi > 1e-3f) TwoBoneIK(arm.upper, arm.lower, arm.wrist, target, pole);
            AimHand(arm, h.fingers, h.thumb, wi);
        }
        Curl(arm, side, h.grip * w);
    }

    // Turn the wrist so the fingers point along 'fingers' and the thumb towards 'thumb'.
    static void AimHand(Arm arm, Vector3 fingers, Vector3 thumb, float w)
    {
        if (arm.finger == null || fingers.sqrMagnitude < 1e-6f) return;
        Vector3 fc = arm.finger.position - arm.wrist.position;
        arm.wrist.rotation = Quaternion.Slerp(Quaternion.identity, Quaternion.FromToRotation(fc, fingers), w) * arm.wrist.rotation;
        if (arm.thumb == null || thumb.sqrMagnitude < 1e-6f) return;
        fc = (arm.finger.position - arm.wrist.position).normalized;
        Vector3 a = Vector3.ProjectOnPlane(arm.thumb.position - arm.wrist.position, fc), b = Vector3.ProjectOnPlane(thumb, fc);
        if (a.sqrMagnitude < 1e-8f || b.sqrMagnitude < 1e-8f) return;
        arm.wrist.rotation = Quaternion.Slerp(Quaternion.identity, Quaternion.FromToRotation(a, b), w) * arm.wrist.rotation;
    }

    // Close the fingers (and a little the thumb) towards the palm. Palm side from the hand's own finger and thumb
    // directions, so it works whatever the bones' axes are.
    static readonly float[] curlDeg = { 55f, 85f, 65f };
    static void Curl(Arm arm, float side, float grip)
    {
        if (grip < 1e-3f || arm.finger == null || arm.thumb == null) return;
        Vector3 f = (arm.finger.position - arm.wrist.position).normalized, th = (arm.thumb.position - arm.wrist.position).normalized;
        Vector3 palm = side > 0 ? Vector3.Cross(f, th) : Vector3.Cross(th, f);
        if (palm.sqrMagnitude < 1e-6f) return;
        palm.Normalize();
        // flexion axis across the knuckles; signed so that a positive angle turns the fingers towards the palm. Every
        // joint turns about it (joints add up: a full grip ends with the fingertips back at the palm).
        Vector3 axis = Vector3.Cross(f, palm).normalized;
        if (Vector3.Dot(Quaternion.AngleAxis(10f, axis) * f, palm) < 0) axis = -axis;
        foreach (var chain in arm.fingers)
            for (int k = 0; k < 3; k++)
            {
                if (chain[k] == null) break;
                chain[k].rotation = Quaternion.AngleAxis(curlDeg[k] * grip, axis) * chain[k].rotation;
            }
        // thumb: folds across the front of the fingers
        Vector3 taxis = Vector3.Cross(th, palm).normalized;
        if (Vector3.Dot(Quaternion.AngleAxis(10f, taxis) * th, palm) < 0) taxis = -taxis;
        for (int k = 0; k < 2; k++)
            if (arm.thumbs[k] != null) arm.thumbs[k].rotation = Quaternion.AngleAxis(20f * grip, taxis) * arm.thumbs[k].rotation;
    }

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

    /// <summary>Magnification the held item asks for (iron sights), first person only.</summary>
    float ViewZoom => view == ViewMode.FirstPerson && Pose == null && Hotbar != null && Hotbar.Current != null ? Mathf.Max(1f, Hotbar.Current.Zoom) : 1f;

    // The field of view the player chose (Esc > CAMERA can change it any time) and the one set here last frame.
    float baseFov = -1, appliedFov = -1;
    void ApplyZoom(Camera cam, float zoom)
    {
        if (baseFov < 0 || Mathf.Abs(cam.fieldOfView - appliedFov) > 0.01f) baseFov = cam.fieldOfView;
        appliedFov = zoom > 1.001f ? 2f * Mathf.Atan(Mathf.Tan(baseFov * 0.5f * Mathf.Deg2Rad) / zoom) * Mathf.Rad2Deg : baseFov;
        cam.fieldOfView = appliedFov;
    }

    void PlaceViewCamera()
    {
        var cam = View;
        if (cam == null) return;
        if (view == ViewMode.FirstPerson)
        {
            // in the body's head (Look follows the head bone): the walk, crouch and landings move the view
            // (an item may tip it down to watch its hands: the shotguns' reloads)
            float dip = Pose == null && Hotbar != null && Hotbar.Current != null ? Hotbar.Current.ViewDip : 0f;
            cam.transform.SetPositionAndRotation(Look.position, dip != 0 ? Look.rotation * Quaternion.Euler(dip, 0, 0) : Look.rotation);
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
        ApplyZoom(cam, ViewZoom);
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

    // Every camera sees the same body. Only the view camera in first person leaves out what is around the eye (the
    // head, the helmet and its hose, the camera taped to the helmet), keeping their shadows.
    void PerCamera(Camera cam)
    {
        bool fpView = IsControlled && view == ViewMode.FirstPerson && cam == View && !CameraFlight.Outside;
        for (int i = 0; i < bodyRenderers.Length; i++)
        {
            var r = bodyRenderers[i];
            if (r == null) continue;
            var normal = bodyShadowModes[i];
            bool hide = fpView && (headRenderers.Contains(r) || suitCameraMount == SuitCameraMount.Helmet && suitCamRenderers.Contains(r));
            if (hide) { r.shadowCastingMode = normal == ShadowCastingMode.Off ? ShadowCastingMode.Off : ShadowCastingMode.ShadowsOnly; r.forceRenderingOff = normal == ShadowCastingMode.Off; }
            else { r.shadowCastingMode = normal; r.forceRenderingOff = false; }
        }
    }
    readonly HashSet<Renderer> headRenderers = new HashSet<Renderer>(), suitCamRenderers = new HashSet<Renderer>();

    public override Vector3 Focus => limp == LimpState.Limp ? HipsPosition + Vector3.up * 0.2f : transform.position + Vector3.up * 1.2f;

    /// <summary>Put the astronaut somewhere else (tests, spawning).</summary>
    public void Teleport(Vector3 p, float newYaw)
    {
        EndLimpNow();
        cc.enabled = false;
        mantle.active = false;
        transform.SetPositionAndRotation(p, Quaternion.Euler(0, newYaw, 0));
        yaw = newYaw; planarVel = Vector3.zero; fallSpeed = 0;
        cc.enabled = true;
    }

    /// <summary>The wrist and every finger / thumb joint of one hand (tests: does the hand go through an item?).</summary>
    public IEnumerable<Transform> HandBones(bool right)
    {
        var arm = right ? armR : armL;
        if (arm.wrist != null) yield return arm.wrist;
        if (arm.fingers != null) foreach (var c in arm.fingers) foreach (var b in c) if (b != null) yield return b;
        if (arm.thumbs != null) foreach (var b in arm.thumbs) if (b != null) yield return b;
    }

    /// <summary>Where the wrist has to go (the IK target, <see cref="ActorItem.HandTarget.position"/>) so that the hand's
    /// grip point (<see cref="HandFrame"/>) lands on <paramref name="grip"/> with the fingers and thumb pointing as given.
    /// Lets items say where the thing in the hand is instead of where the wrist is.</summary>
    public Vector3 WristForGrip(bool right, Vector3 grip, Vector3 fingers, Vector3 thumb)
    {
        var arm = right ? armR : armL;
        float len = arm.finger != null && arm.wrist != null ? Vector3.Distance(arm.finger.position, arm.wrist.position) : 0.09f;
        Vector3 f = fingers.normalized, th = Vector3.ProjectOnPlane(thumb, f).normalized;
        Vector3 palm = (right ? Vector3.Cross(f, th) : Vector3.Cross(th, f)).normalized;
        return grip - f * len * 0.6f - palm * 0.02f;
    }

    /// <summary>Where the wrist has to go so that the tip of the (straight) thumb lands on <paramref name="tip"/>, the hand
    /// turned as given: a thumb that works a part (a hammer, a lever). From the hand's own bones, so any body type fits.</summary>
    public Vector3 WristForThumbTip(bool right, Vector3 tip, Vector3 fingers, Vector3 thumb)
    {
        var arm = right ? armR : armL;
        if (arm.wrist == null || arm.finger == null || arm.thumbs == null || arm.thumbs[arm.thumbs.Length - 1] == null)
            return WristForGrip(right, tip, fingers, thumb);
        Vector3 w = arm.wrist.position, f0 = arm.finger.position - w, t0 = Vector3.ProjectOnPlane(arm.thumb.position - w, f0);
        Vector3 local = Quaternion.Inverse(Quaternion.LookRotation(f0, t0)) * (arm.thumbs[arm.thumbs.Length - 1].position - w);
        Vector3 f = fingers.normalized, t = Vector3.ProjectOnPlane(thumb, f);
        return tip - Quaternion.LookRotation(f, t) * local;
    }

    /// <summary>How far the wrist can get from the shoulder (upper arm + forearm, m), and where the shoulder is: items that
    /// place themselves (a pistol held out) keep within it, so the hands stay on them.</summary>
    public float ArmReach(bool right, out Vector3 shoulder)
    {
        var arm = right ? armR : armL;
        if (arm.upper == null || arm.lower == null || arm.wrist == null) { shoulder = transform.position + Vector3.up * 1.4f; return 0.6f; }
        shoulder = arm.upper.position;
        return Vector3.Distance(arm.upper.position, arm.lower.position) + Vector3.Distance(arm.lower.position, arm.wrist.position);
    }

    /// <summary>Grip point and direction of a hand of the body model (for world items).</summary>
    public void HandFrame(bool right, out Vector3 pos, out Quaternion rot)
    {
        var arm = right ? armR : armL;
        if (arm.wrist == null) { pos = transform.position + Vector3.up; rot = transform.rotation; return; }
        Vector3 fingers = arm.finger != null ? arm.finger.position - arm.wrist.position : -transform.up;
        Vector3 thumb = arm.thumb != null ? arm.thumb.position - arm.wrist.position : transform.forward;
        Vector3 palm = right ? Vector3.Cross(fingers, thumb) : Vector3.Cross(thumb, fingers);
        pos = arm.wrist.position + fingers * 0.6f + palm.normalized * 0.02f;
        rot = Quaternion.LookRotation(fingers.normalized, Vector3.ProjectOnPlane(thumb, fingers).normalized);
    }
}
