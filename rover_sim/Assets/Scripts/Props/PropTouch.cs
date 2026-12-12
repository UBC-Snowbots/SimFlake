using UnityEngine;

/// <summary>
/// Remembers when something awake was last at a sprung prop part (touching, or within PhysX's contact distance of ~1 cm), so
/// <see cref="PropJoints.Rest"/> doesn't put it to sleep under a finger. Added by Rest.
/// Near counts, not only touching: PhysX reports the pair, and wakes the part, when the finger is still a centimetre off. Put back
/// to sleep then, nothing woke it again when the finger arrived (the pair is not new): a button stood like a wall at 100 N, and a
/// gripped valve turned without its state following (found by --servicing-test, 2026-12-12).
/// The part's own neighbours (the next keycap, 1.5 mm away) don't count, or a keyboard would never sleep.
/// </summary>
public sealed class PropTouch : MonoBehaviour
{
    float at = -1;
    public bool Touched => Time.fixedTime - at < 0.03f;
    void OnCollisionEnter(Collision c) => Note(c);
    void OnCollisionStay(Collision c) => Note(c);

    void Note(Collision c)
    {
        var b = c.rigidbody;
        bool near = c.articulationBody != null || b != null && !b.IsSleeping() && b.transform.parent != transform.parent && !b.TryGetComponent(out PropTouch _);
        if (near) at = Time.fixedTime;
    }
}
