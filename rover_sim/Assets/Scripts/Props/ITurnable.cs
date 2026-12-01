using UnityEngine;

/// <summary>
/// Something a hand turns about its own axis: knobs, the lever valve, a key in a lock. <see cref="PropPoke"/> turns it with the
/// mouse wheel; robots turn it through contact (physics). Positive = the part's own "on / open / clockwise from the front"
/// direction.
/// </summary>
public interface ITurnable
{
    /// <summary>Apply <paramref name="torqueNm"/> about the part's axis this physics step (call every step).</summary>
    void Turn(float torqueNm);
    /// <summary>The hand lets go.</summary>
    void ReleaseTurn();
    /// <summary>Torque (N m) a gloved hand would use on it: what <see cref="PropPoke"/> applies.</summary>
    float HandTorque { get; }
    string TurnName { get; }
}
