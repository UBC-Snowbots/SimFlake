using UnityEngine;

/// <summary>
/// A stone lying loose on the ground (made by <see cref="StoneField"/>). It rests as a kinematic body exactly on the
/// ground you see, costing nothing, and becomes a normal Rigidbody the moment a wheel, the chassis or another moving
/// stone touches it. On soil it then rests on the surface you see, not on the terrain collider (see StoneField).
/// </summary>
public class LooseStone : MonoBehaviour
{
    Rigidbody rb;
    /// <summary>Told when the stone wakes (on soil it then moves from the terrain collider to its own ground).</summary>
    public StoneField field;

    void Awake() { rb = GetComponent<Rigidbody>(); }

    void OnCollisionEnter(Collision c)
    {
        if (rb == null || !rb.isKinematic || c.collider is TerrainCollider) return;
        rb.isKinematic = false;
        rb.WakeUp();
        if (field != null) field.Woke(this);
        ImpactSound.Stone(rb);
    }
}
