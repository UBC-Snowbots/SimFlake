using UnityEngine;

/// <summary>
/// Press props with a virtual fingertip: left-click a key (or anything <see cref="IPressable"/>) under the mouse in the free /
/// follow camera, or, as the astronaut with empty hands, what's in the middle of the view within arm's reach. Holding the button
/// holds the key down. Shift+LMB pulls instead (the lock key out of its lock). The mouse wheel turns an <see cref="ITurnable"/>
/// (knobs, the valve, the key in a lock) with its <see cref="ITurnable.HandTorque"/>, for 0.25 s per notch. The finger is physical:
/// its force ramps up like a keystroke (<see cref="FingerForce"/>) and its mass rides on the key, so the key moves, clicks and
/// bottoms out through the same physics a gripper would use.
/// Creates itself in every scene; costs one raycast per frame. Not in -batchmode.
/// </summary>
[DefaultExecutionOrder(-20)]
public class PropPoke : MonoBehaviour
{
    /// <summary>Peak finger force (N). Typing peaks ~1 N at bottom-out (typing force studies: 0.5-2.5 N).</summary>
    public const float PeakForce = 1.0f;
    /// <summary>Effective fingertip mass (kg) that moves with the key.</summary>
    public const float FingerMass = 0.012f;
    /// <summary>Force ramp time (s) of a keystroke.</summary>
    public const float Ramp = 0.03f;
    /// <summary>A click shorter than this still presses this long (s): a tap.</summary>
    public const float MinPress = 0.09f;
    public const float Reach = 1.2f;

    IPressable target;
    float pressedAt;
    bool held, pull;
    string hover;
    ITurnable turnTarget;
    float turnUntil, turnSign;
    const float TurnPerNotch = 0.25f;
    /// <summary>The mouse wheel is turning a prop this frame (hovering an <see cref="ITurnable"/>): cameras and the hotbar leave it alone.</summary>
    public static bool WheelCaptured { get; private set; }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (Application.isBatchMode || FindObjectOfType<PropPoke>() != null) return;
        var go = new GameObject("Prop Poke (LMB presses keys)");
        DontDestroyOnLoad(go);
        go.AddComponent<PropPoke>();
    }

    /// <summary>Finger force (N) <paramref name="t"/> s into a press: smooth ramp to <paramref name="peak"/>.</summary>
    public static float FingerForce(float t, float peak = PeakForce) => peak * Mathf.SmoothStep(0, 1, Mathf.Clamp01(t / Ramp));

    /// <summary>The collider under the pointer (or in front of the astronaut with empty hands), or null.</summary>
    Collider Aim()
    {
        var cam = Camera.main;
        if (cam == null || SimMenu.IsOpen) return null;
        Ray ray; float max;
        var actor = Actor.Current;
        if (actor != null)
        {
            var bar = actor.GetComponent<ActorHotbar>();
            if (bar != null && bar.Current != null) return null;   // something in hand: LMB and the wheel are the item's
            ray = cam.ViewportPointToRay(new Vector3(0.5f, 0.5f));
            max = Reach;
        }
        else
        {
            if (Cursor.lockState == CursorLockMode.Locked) return null;
            ray = cam.ScreenPointToRay(Input.mousePosition);
            max = 60f;
        }
        return Physics.Raycast(ray, out var hit, max, ~0, QueryTriggerInteraction.Ignore) ? hit.collider : null;
    }

    void Update()
    {
        if (SimFlake.Net.NetSession.IsClient) { hover = null; held = false; WheelCaptured = false; return; }   // props are the host's (multiplayer phase 3)
        var c = Aim();
        var p = c != null ? c.GetComponentInParent<IPressable>() : null;
        var tu = c != null ? c.GetComponentInParent<ITurnable>() : null;
        hover = p != null ? (p is ITurnable ? "LMB: press, Shift+LMB: pull, wheel: turn " : "LMB: press ") + p.PressName
              : tu != null ? "wheel: turn " + tu.TurnName : null;
        if (Input.GetMouseButtonDown(0) && p != null && !held)
        {
            target = p; pressedAt = Time.time; held = true;
            pull = Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift);
        }
        if (held && !Input.GetMouseButton(0)) held = false;
        WheelCaptured = tu != null;
        float wheel = Input.mouseScrollDelta.y;
        if (tu != null && Mathf.Abs(wheel) > 0.01f)
        {
            if (turnTarget != null && turnTarget != tu && (turnTarget as Object) != null) turnTarget.ReleaseTurn();
            turnTarget = tu; turnSign = Mathf.Sign(wheel);
            turnUntil = Mathf.Max(turnUntil, Time.time) + TurnPerNotch * Mathf.Min(Mathf.Abs(wheel), 4);
        }
    }

    void FixedUpdate()
    {
        if (turnTarget != null)
        {
            if ((turnTarget as Object) == null) turnTarget = null;
            else if (Time.time < turnUntil) turnTarget.Turn(turnSign * turnTarget.HandTorque);
            else { turnTarget.ReleaseTurn(); turnTarget = null; }
        }
        if (target == null) return;
        if ((target as Object) == null) { target = null; return; }
        float t = Time.time - pressedAt;
        // something that also turns (the lock key) gets a firmer hand: 3 N holds the key home against its pins while it turns
        if (held || t < MinPress) target.Press((pull ? -1 : 1) * FingerForce(t, target is ITurnable ? 3f : PeakForce), FingerMass);
        else { target.ReleasePress(); target = null; }
    }

    void OnGUI()
    {
        if (hover == null || SimMenu.IsOpen) return;
        var actor = Actor.Current;
        Vector2 at = actor != null ? new Vector2(Screen.width * 0.5f + 14, Screen.height * 0.5f + 10) : new Vector2(Input.mousePosition.x + 16, Screen.height - Input.mousePosition.y + 8);
        var r = new Rect(at.x, at.y, 420, 22);
        GUI.color = new Color(0, 0, 0, 0.6f);
        GUI.Label(new Rect(r.x + 1, r.y + 1, r.width, r.height), hover);
        GUI.color = Color.white;
        GUI.Label(r, hover);
    }
}
