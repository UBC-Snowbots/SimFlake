using UnityEngine;

/// <summary>
/// Third-person camera that follows a rover, like a third-person game. <see cref="SimMenu"/> puts it on the view camera
/// and switches between it and <see cref="FreeFlyCamera"/> (V, or the CAMERA tab of the Esc menu).
/// Hold the right mouse button to orbit, scroll to zoom, R = back behind the rover. After a moment without mouse input the
/// camera swings back behind the rover while it drives. It pulls in when something (terrain, rocks) is between it and the rover.
///
/// How it moves: like an operator with a stabiliser. Everything is a critically damped spring (<see cref="Ease.Spring(ref float,ref float,float,float,float)"/>):
/// the point it looks at runs with the rover without lag at steady speed and a little ahead of it; height is softer, so bumps pass under it; the swing
/// back behind the rover starts and stops gently and leads into a turn; zoom, and the pull-in at an obstacle, which begins before
/// the obstacle is in the way (a wider probe) and lets go only after it has stayed clear. The rover's bodies move in
/// physics steps (5 ms), the picture in frames: the springs chase where the rover is at the time of the picture, and the few
/// mm to where it is drawn are added at the end, so the rover stands still on the screen.
/// </summary>
public class FollowCamera : MonoBehaviour
{
    public Transform target;
    public float distance = 5f;
    public float minDistance = 0.8f, maxDistance = 40f;
    [Range(-15, 85)] public float pitch = 18f;
    public float lookSensitivity = 3f;
    [Tooltip("Swing back behind the rover while it drives, after recenterDelay seconds without mouse input")]
    public bool autoRecenter = true;
    public float recenterDelay = 2f;
    [Tooltip("Natural frequency (1/s) of the point the camera follows, along the ground.")]
    public float followSharpness = 10f;
    [Tooltip("The same for its height: soft, bumps don't shake the view.")]
    public float heightSharpness = 5f;
    [Tooltip("Looks this far ahead of the rover (s of its speed; at most 15 % of the distance).")]
    public float lookAhead = 0.25f;
    public KeyCode recenterKey = KeyCode.R;

    Transform roverRoot;
    float yaw, yawVel, pivotHeight = 0.4f, lastInput = -999f;
    float zoom, zoomVel, shown, shownVel, clearSince;          // wanted distance (eased), distance after obstacles
    float swing, swingVel;                                     // 0..1: how much it wants to be behind the rover
    float heading, headingRate;
    Vector3 pivot, pivotVel, velocity, stepPos;
    float stepTime = -1, clock;
    bool snap = true, recentring, blocked;
    readonly RaycastHit[] hits = new RaycastHit[32];

    /// <summary>Follow <paramref name="body"/> (the rover's moving root, e.g. chassis_link). Picks a distance from the rover's size.</summary>
    public void SetTarget(Transform body)
    {
        target = body;
        snap = true;
        if (body == null) return;

        // Highest ancestor that is still "the rover" (does not also contain a terrain): its colliders never block the view.
        roverRoot = body;
        while (roverRoot.parent != null && roverRoot.parent.GetComponentInChildren<Terrain>() == null) roverRoot = roverRoot.parent;

        var bounds = new Bounds(body.position, Vector3.zero);
        foreach (var r in body.GetComponentsInChildren<MeshRenderer>()) bounds.Encapsulate(r.bounds);
        float size = Mathf.Max(0.2f, bounds.extents.magnitude);
        distance = Mathf.Clamp(size * 3.5f, 1.5f, 15f);
        pivotHeight = size * 0.35f;
    }

    /// <summary>Swing back behind the rover (R).</summary>
    public void Recenter() { recentring = true; lastInput = -999f; }

    /// <summary>1..0: a world just started, the camera comes down to its place behind the rover from further out and above.</summary>
    [System.NonSerialized] public float arrive;
    float arriveVel;
    public void Arrive() { arrive = 1; arriveVel = 0; }

    /// <summary>Turn round the rover by these degrees, as the mouse does (tests).</summary>
    public void Orbit(float dyaw, float dpitch)
    {
        yaw += dyaw; yawVel = 0; recentring = false;
        pitch = Mathf.Clamp(pitch + dpitch, -15f, 85f);
        lastInput = clock;
    }

    void OnEnable() { snap = true; }

    void LateUpdate()
    {
        if (target == null) return;
        float dt = Ease.Dt;
        clock += dt;

        if (!SimMenu.IsOpen)
        {
            if (Input.GetMouseButton(1)) Orbit(Input.GetAxis("Mouse X") * lookSensitivity, -Input.GetAxis("Mouse Y") * lookSensitivity);
            float scroll = PropPoke.WheelCaptured ? 0 : Input.mouseScrollDelta.y;
            if (scroll != 0) distance = Mathf.Clamp(distance * (1f - scroll * 0.1f), minDistance, maxDistance);
            if (Input.GetKeyDown(recenterKey)) Recenter();
        }

        // the rover's speed, from its physics steps
        Vector3 tp = target.position;
        Vector3 fwd = Vector3.ProjectOnPlane(target.forward, Vector3.up);
        float h = fwd.sqrMagnitude > 1e-6f ? Mathf.Atan2(fwd.x, fwd.z) * Mathf.Rad2Deg : heading;
        float now = Time.fixedTime, stepDt = now - stepTime;
        if (snap || stepTime < 0 || stepDt < 0 || (tp - stepPos).sqrMagnitude > 4f)
        {
            velocity = Vector3.zero; headingRate = 0; stepPos = tp; stepTime = now; heading = h;
        }
        else if (stepDt > 1e-6f)
        {
            Vector3 v = (tp - stepPos) / stepDt;
            float k = 1 - Mathf.Exp(-8f * stepDt);
            velocity.x += (v.x - velocity.x) * k; velocity.z += (v.z - velocity.z) * k;
            velocity.y += (v.y - velocity.y) * (1 - Mathf.Exp(-3f * stepDt));
            headingRate += (Mathf.DeltaAngle(heading, h) / stepDt - headingRate) * k;
            stepPos = tp; stepTime = now; heading = h;
        }
        Vector3 between = velocity * Mathf.Clamp(Time.time - now, 0, Time.fixedDeltaTime);    // since the last physics step
        Vector3 p = tp + between + Vector3.up * pivotHeight;
        Vector3 flat = new Vector3(velocity.x, 0, velocity.z);
        float speed = flat.magnitude;

        // a spring trails a moving target by 2 / omega seconds: aim that much ahead, plus the look-ahead
        Vector3 aim = p + flat * (2f / followSharpness) + Vector3.ClampMagnitude(flat * lookAhead, 0.15f * distance);
        aim.y += velocity.y * (2f / heightSharpness);
        if (snap)
        {
            yaw = heading; yawVel = 0; swing = swingVel = 0; recentring = false;
            pivot = p; pivotVel = Vector3.zero;
            zoom = shown = distance; zoomVel = shownVel = 0;
        }
        else
        {
            float y = pivot.y, vy = pivotVel.y;
            Ease.Spring(ref pivot, ref pivotVel, aim, followSharpness, dt);
            Ease.Spring(ref y, ref vy, aim.y, heightSharpness, dt);
            pivot.y = y; pivotVel.y = vy;
            // a drop or a shove: never further off than a quarter of the distance
            Vector3 off = pivot - p; float most = 0.25f * distance;
            if (off.magnitude > most) pivot = p + off * (most / off.magnitude);

            Ease.Spring(ref zoom, ref zoomVel, distance, 14f, dt);

            bool wants = autoRecenter && clock - lastInput > recenterDelay && speed > 0.1f;
            Ease.Spring(ref swing, ref swingVel, recentring || wants ? 1 : 0, 6f, dt);
            float ahead = heading + (speed > 0.1f ? Mathf.Clamp(headingRate * 0.4f, -25f, 25f) : 0);
            float to = yaw + Mathf.DeltaAngle(yaw, recentring ? heading : ahead) * Mathf.Clamp01(swing);
            Ease.Spring(ref yaw, ref yawVel, to, recentring ? 7f : 3f, dt);
            if (recentring && Mathf.Abs(Mathf.DeltaAngle(yaw, heading)) < 0.5f && Mathf.Abs(yawVel) < 2f) recentring = false;
        }

        if (arrive > 0) { Ease.Spring(ref arrive, ref arriveVel, 0, 3f, dt); if (arrive < 1e-3f) arrive = 0; }
        Quaternion rot = Quaternion.Euler(Mathf.Min(pitch + 16f * arrive, 85f), yaw - 24f * arrive, 0);
        Vector3 back = rot * Vector3.back;

        // Anything between rover and camera (not the rover itself)? A wide probe eases the camera in early, a narrow one is the limit.
        float wide = Mathf.Min(0.35f, pivotHeight * 0.7f + 0.05f);
        float soft = Free(back, wide), hard = Free(back, 0.12f);
        if (snap) { shown = Mathf.Min(soft, hard); shownVel = 0; blocked = shown < zoom; }
        else
        {
            shown = Mathf.Min(shown, zoom);
            if (soft < shown - 0.01f) { blocked = true; clearSince = 0; Ease.Spring(ref shown, ref shownVel, soft, 12f, dt); }
            else if (!blocked) { shown = soft; shownVel = 0; }
            else
            {
                // clear again: hold a moment (it may come back), then ease out
                clearSince += dt;
                Ease.Spring(ref shown, ref shownVel, clearSince > 0.25f ? soft : shown, 4f, dt);
                if (zoom - shown < 0.02f) blocked = false;
            }
            if (shown > hard) Ease.Spring(ref shown, ref shownVel, hard, 45f, dt);
        }

        transform.SetPositionAndRotation(pivot + back * (shown * (1 + 0.9f * arrive)) - between, rot);
        snap = false;
    }

    /// <summary>How far back from the pivot a ball of this radius gets (at most the zoom distance).</summary>
    float Free(Vector3 back, float radius)
    {
        float d = zoom;
        int n = Physics.SphereCastNonAlloc(pivot, radius, back, hits, zoom, ~0, QueryTriggerInteraction.Ignore);
        for (int i = 0; i < n; i++)
        {
            var h = hits[i];
            if (h.distance <= 0f || h.distance >= d) continue;
            if (roverRoot != null && h.collider.transform.IsChildOf(roverRoot)) continue;
            // small loose things (a hammer, a case, a stone rolling by) don't move the camera
            var rb = h.collider.attachedRigidbody;
            if (rb != null && !rb.isKinematic && h.collider.bounds.size.sqrMagnitude < 0.25f) continue;
            // nor do posts and tripod legs: they pass through the picture for a moment, a camera jumping forward over them is worse
            var size = h.collider.bounds.size;
            if (Mathf.Max(size.x, size.z) < 0.3f) continue;
            d = h.distance;
        }
        return Mathf.Max(d, Mathf.Min(minDistance, distance) * 0.5f);
    }
}
