using UnityEngine;

/// <summary>
/// A spent shotgun case falling where physics doesn't run: on a network client (physics is the host's there, see
/// <c>claude/multiplayer.md</c>) a case popped out by our own gun would hang in the air. This moves it by hand: gravity, rays
/// against the world (not people's controller capsules or the lidar-only puppet capsule), a few bounces that lose 70 % of the
/// speed and half the sliding, then it lies on its side. Single player and the host use a real Rigidbody instead.
/// </summary>
public class ShellFall : MonoBehaviour
{
    public Vector3 velocity, spin;
    /// <summary>Its radius (m) and what it sounds like when it lands (<see cref="GunSounds.Land"/>).</summary>
    public float radius = 0.0095f;
    public int sound;
    public bool Resting { get; private set; }
    int bounces;
    static readonly RaycastHit[] hits = new RaycastHit[16];

    void Update()
    {
        if (Resting) return;
        float dt = Mathf.Min(Time.deltaTime, 0.05f);
        velocity += Physics.gravity * dt;
        Vector3 step = velocity * dt;
        float len = step.magnitude;
        if (len > 1e-6f && Cast(transform.position, step / len, len + radius, out var h))
        {
            transform.position = h.point + h.normal * radius;
            GunSounds.Land(sound, transform.position, velocity.magnitude);
            Vector3 v = Vector3.Reflect(velocity, h.normal) * 0.3f;
            Vector3 vn = Vector3.Project(v, h.normal);
            velocity = vn + (v - vn) * 0.5f;
            spin *= 0.5f;
            if (++bounces > 4 || velocity.magnitude < 0.35f) { Rest(h.normal); return; }
        }
        else transform.position += step;
        if (spin.sqrMagnitude > 1e-6f) transform.rotation = Quaternion.AngleAxis(spin.magnitude * Mathf.Rad2Deg * dt, spin.normalized) * transform.rotation;
        if (transform.position.y < -1000f) Destroy(gameObject);
    }

    bool Cast(Vector3 from, Vector3 dir, float dist, out RaycastHit best)
    {
        best = default;
        int n = Physics.RaycastNonAlloc(from, dir, hits, dist, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
        int puppet = LayerMask.NameToLayer("NetPuppet");
        float bd = float.PositiveInfinity; bool any = false;
        for (int i = 0; i < n; i++)
        {
            var c = hits[i].collider;
            if (c == null || c.transform.IsChildOf(transform) || c is CharacterController || c.gameObject.layer == puppet) continue;
            if (hits[i].distance < bd) { bd = hits[i].distance; best = hits[i]; any = true; }
        }
        return any;
    }

    /// <summary>On its side on the surface (its long axis, local z, along the ground).</summary>
    void Rest(Vector3 normal)
    {
        Resting = true;
        Vector3 axis = Vector3.ProjectOnPlane(transform.forward, normal);
        if (axis.sqrMagnitude < 1e-4f) axis = Vector3.ProjectOnPlane(transform.up, normal);
        transform.rotation = Quaternion.LookRotation(axis.normalized, normal);
    }
}
