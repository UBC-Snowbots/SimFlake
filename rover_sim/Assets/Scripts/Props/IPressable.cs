using UnityEngine;

/// <summary>
/// Something a finger can push: keys now, later the lander's buttons and switches. <see cref="PropPoke"/> (mouse / astronaut
/// hand) and test runners press through this; robots press by touching the collider (physics).
/// </summary>
public interface IPressable
{
    /// <summary>Push with <paramref name="forceN"/> (N, along the part's own press direction) as a fingertip of
    /// <paramref name="fingerMassKg"/> would: the finger's mass moves with the part while it pushes. Call every physics step.</summary>
    void Press(float forceN, float fingerMassKg);
    /// <summary>The finger lets go.</summary>
    void ReleasePress();
    /// <summary>Short name for labels and logs.</summary>
    string PressName { get; }
}
