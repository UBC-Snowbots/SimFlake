using UnityEngine;

/// <summary>
/// The view flies to its new place instead of cutting there when it changes hands: rover to astronaut (Tab), first to third person,
/// next rover, rover swap, back to the follow camera. <see cref="SimMenu"/> calls <see cref="Begin"/> just before the switch.
///
/// How: the new camera script drives the view from the first frame (so looking and walking respond at once); what is left of
/// the old pose is an offset on top of it that fades to zero along a minimum-jerk curve in 0.35-0.55 s, starting with the speed the picture
/// had. Heading, pitch and roll fade separately, so the horizon stays level. The offset is only there while the view camera
/// renders (onPreCull .. onPostRender): aiming, picking, soil and stone detail, the sound's listener and every test read the real pose.
/// If the way there is blocked (terrain, a wall, a boulder) the path arches over it; if that doesn't help, or the new
/// place is far off, the last picture dissolves into the new one. Sensor cameras are never touched.
/// Not in -batchmode (tests look at the end state), unless <see cref="Enabled"/> is set.
/// </summary>
[DefaultExecutionOrder(20000)]   // LateUpdate after every camera script (the astronaut's is at 50)
public class CameraFlight : MonoBehaviour
{
    public static CameraFlight Instance { get; private set; }
    public static bool Enabled = !Application.isBatchMode;
    [Tooltip("Seconds for a short hop, seconds more per metre, longest.")]
    public float shortest = 0.36f, perMetre = 0.02f, longest = 0.55f;
    [Tooltip("Further than this (m): dissolve instead of flying.")]
    public float farthest = 30f;
    public float dissolveTime = 0.32f;
    [Tooltip("Looking or moving while it flies: the rest goes this much faster.")]
    public float hurry = 1.8f;

    public static bool Flying => Instance != null && Instance.cam != null && Instance.t < Instance.T;
    /// <summary>The picture is taken from well outside where the camera script has put it: a first-person view still on its way to the
    /// head shows that head.</summary>
    public static bool Outside => Flying && Instance.dPos.magnitude * Ease.Decay(1f, 0f, Instance.t, Instance.T) > 0.3f;
    /// <summary>0..1 how much of the old picture still covers the view (a dissolve), for tests.</summary>
    public float Dissolve => old != null ? 1 - Ease.InOut(fade) : 0;

    Camera view; AstronautController lastActor; AstronautController.ViewMode lastView;
    Camera cam;                         // the view camera of the flight (null: nothing going on)
    bool pending;                       // Begin was called, the new pose isn't known yet
    float t, T, arch;
    Vector3 dPos, dVel; Vector3 dEul; float dFov;
    Vector3 liveLast; bool velKnown;

    // what the view showed last (measured where it is drawn)
    Camera shownCam; Vector3 shownPos, shownVel; Quaternion shownRot = Quaternion.identity; float shownFov; int shownFrame = -10;

    RenderTexture old; float fade = 1;

    // put back after each render
    bool moved; Vector3 livePos; Quaternion liveRot; float liveFov;

    void Awake() { Instance = this; }
    void OnEnable() { Camera.onPreCull += PreCull; Camera.onPostRender += PostRender; }
    void OnDisable() { Camera.onPreCull -= PreCull; Camera.onPostRender -= PostRender; DropOld(); if (Instance == this) Instance = null; }

    /// <summary>Where the last picture of this frame was taken from (tests).</summary>
    public bool Drawn(out Vector3 p, out Quaternion r) { p = shownPos; r = shownRot; return shownFrame == Time.frameCount; }

    /// <summary>The view is about to be taken over by another camera script (this frame): fly there from what is on screen now.</summary>
    public static void Begin()
    {
        var f = Instance;
        if (f == null || !Enabled || f.shownCam == null || Time.frameCount - f.shownFrame > 3) return;
        f.pending = true;
    }

    /// <summary>Forget it (a scene load, the death view): the next picture is a plain cut.</summary>
    public static void Cancel()
    {
        var f = Instance;
        if (f == null) return;
        f.pending = false; f.cam = null; f.t = f.T = 0; f.shownCam = null; f.DropOld();
    }

    /// <summary>The view is where the camera script has it, now (pictures for tests).</summary>
    public static void Finish()
    {
        var f = Instance;
        if (f == null) return;
        f.pending = false; f.cam = null; f.t = f.T; f.DropOld();
    }

    void DropOld() { if (old != null) { RenderTexture.ReleaseTemporary(old); old = null; } fade = 1; }

    static Vector3 Angles(Quaternion q)
    {
        var e = q.eulerAngles;
        return new Vector3(Mathf.DeltaAngle(0, e.x), e.y, Mathf.DeltaAngle(0, e.z));
    }

    void LateUpdate()
    {
        float dt = Ease.Dt;
        view = SimMenu.ViewCam;
        // V while playing an astronaut: first / third person is the astronaut's own switch, seen here
        var a = Actor.Current as AstronautController;
        if (a != null && a == lastActor && a.view != lastView && !pending) Begin();
        lastActor = a; if (a != null) lastView = a.view;
        if (old != null) { fade += dt / dissolveTime; if (fade >= 1) DropOld(); }
        if (pending) { pending = false; StartFlight(shownCam); return; }
        if (cam == null) return;
        bool input = !SimMenu.IsOpen && (Mathf.Abs(Input.GetAxisRaw("Mouse X")) + Mathf.Abs(Input.GetAxisRaw("Mouse Y")) > 0.05f && (Input.GetMouseButton(1) || Cursor.lockState == CursorLockMode.Locked) ||
                     Input.GetKey(KeyCode.W) || Input.GetKey(KeyCode.A) || Input.GetKey(KeyCode.S) || Input.GetKey(KeyCode.D));
        t += dt * (input ? hurry : 1);
        if (t >= T) { cam = null; return; }
        if (!velKnown)
        {
            // the new pose's own speed: the picture starts off with the speed it had
            velKnown = true;
            Vector3 live = (cam.transform.position - liveLast) / Mathf.Max(dt, 1e-4f);
            if (live.magnitude < 15f) dVel = Vector3.ClampMagnitude(shownVel - live, 6f);
        }
    }

    void StartFlight(Camera c)
    {
        if (c == null || !c.isActiveAndEnabled) { cam = null; return; }
        var tr = c.transform;
        Vector3 to = tr.position, from = shownPos;
        dPos = from - to;
        Vector3 a = Angles(shownRot), b = Angles(tr.rotation);
        dEul = new Vector3(Mathf.DeltaAngle(b.x, a.x), Mathf.DeltaAngle(b.y, a.y), Mathf.DeltaAngle(b.z, a.z));
        dFov = shownFov - c.fieldOfView;
        dVel = Vector3.zero; velKnown = false; liveLast = to;
        float dist = dPos.magnitude;
        if (dist < 0.02f && dEul.magnitude < 1f) { cam = null; return; }
        arch = 0;
        bool fly = dist <= farthest && FindPath(from, to, dist);
        DropOld();
        if (!fly)
        {
            // the old picture once more, to dissolve from
            old = RenderTexture.GetTemporary(Screen.width, Screen.height, 24, RenderTextureFormat.RGB111110Float);   // no alpha channel: it would show through
            var keepP = tr.position; var keepR = tr.rotation; float keepF = c.fieldOfView; var keepT = c.targetTexture;
            cam = null;
            tr.SetPositionAndRotation(shownPos, shownRot); c.fieldOfView = shownFov; c.targetTexture = old;
            c.Render();
            c.targetTexture = keepT; c.fieldOfView = keepF; tr.SetPositionAndRotation(keepP, keepR);
            fade = 0;
            return;
        }
        cam = c; t = 0;
        T = Mathf.Min(longest, shortest + perMetre * dist + 0.0008f * Mathf.Abs(dEul.y));
    }

    // straight if nothing is in the way, else over it
    static readonly float[] Arches = { 0f, 0.15f, 0.35f, 0.7f };
    readonly RaycastHit[] hits = new RaycastHit[16];
    bool FindPath(Vector3 from, Vector3 to, float dist)
    {
        if (dist < 0.3f) return true;
        foreach (float h in Arches)
        {
            arch = h * dist;
            const int N = 6;
            Vector3 p = from; bool clear = true;
            for (int i = 1; i <= N && clear; i++)
            {
                float u = (float)i / N;
                Vector3 q = Vector3.Lerp(from, to, u) + Vector3.up * (arch * 4 * u * (1 - u));
                clear = Clear(p, q);
                p = q;
            }
            if (clear) return true;
        }
        return false;
    }

    // things that move (rovers, astronauts, props) don't count: the view passes them in a tenth of a second
    bool Clear(Vector3 a, Vector3 b)
    {
        Vector3 d = b - a; float l = d.magnitude;
        if (l < 1e-3f) return true;
        int n = Physics.SphereCastNonAlloc(a, 0.12f, d / l, hits, l, ~0, QueryTriggerInteraction.Ignore);
        for (int i = 0; i < n; i++)
        {
            var c = hits[i].collider;
            if (hits[i].distance <= 0 || c.attachedRigidbody != null || c.attachedArticulationBody != null || c is CharacterController) continue;
            return false;
        }
        return true;
    }

    void PreCull(Camera c)
    {
        if (moved || cam == null || c != cam || t >= T) return;
        var tr = c.transform;
        livePos = tr.position; liveRot = tr.rotation; liveFov = c.fieldOfView;
        float k = Ease.Decay(1f, 0f, t, T);          // 1 .. 0
        // the view turns a little ahead of the move: you see where you are going
        float turn = Ease.Decay(1f, 0f, Mathf.Min(T, t * 1.15f), T);
        Vector3 e = Angles(liveRot) + dEul * turn;
        tr.SetPositionAndRotation(livePos + Ease.Decay(dPos, dVel, t, T) + Vector3.up * (arch * 4 * k * (1 - k)), Quaternion.Euler(e));
        c.fieldOfView = liveFov + dFov * k;
        moved = true;
    }

    void PostRender(Camera c)
    {
        // remember what was drawn, once a frame
        if (c == view && shownFrame != Time.frameCount)
        {
            var tr = c.transform;
            bool cont = shownCam == c && shownFrame == Time.frameCount - 1;
            Vector3 v = cont ? (tr.position - shownPos) / Ease.Dt : Vector3.zero;
            shownVel = cont ? Vector3.Lerp(shownVel, v, 0.5f) : v;
            shownCam = c; shownPos = tr.position; shownRot = tr.rotation; shownFov = c.fieldOfView; shownFrame = Time.frameCount;
        }
        if (moved && c == cam)
        {
            c.transform.SetPositionAndRotation(livePos, liveRot);
            c.fieldOfView = liveFov;
            moved = false;
        }
    }

    void OnGUI()
    {
        GUI.depth = 90;      // over a camera feed, under every HUD
        if (Event.current.type == EventType.Repaint) DrawOld();
    }

    /// <summary>The old picture over the view while it dissolves (SimMenu also calls it for pictures).</summary>
    public void DrawOld()
    {
        if (old == null) return;
        var g = GUI.color; GUI.color = new Color(1, 1, 1, Dissolve);
        GUI.DrawTexture(new Rect(0, 0, Screen.width, Screen.height), old, ScaleMode.StretchToFill, true);
        GUI.color = g;
    }
}
