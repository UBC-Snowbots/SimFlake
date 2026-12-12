using System;
using UnityEngine;

/// <summary>Lets the mouse or the astronaut's hand push (LMB) and pull (Shift+LMB) a sliding or hinged part. Robots use contact.</summary>
public sealed class PushPart : MonoBehaviour, IPressable, IHandForce
{
    public string partName; public float hand = 10f;
    /// <summary>Called every physics step with the hand's force (N, + = push).</summary>
    public Action<float> Apply;
    public string PressName => partName;
    public float HandForce => hand;
    public void Press(float forceN, float fingerMassKg) => Apply?.Invoke(forceN);
    public void ReleasePress() { }
}
