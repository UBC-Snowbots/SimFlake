using System;
using UnityEngine;

/// <summary>Lets the mouse wheel turn a hinged handle.</summary>
public sealed class TurnPart : MonoBehaviour, ITurnable
{
    public string partName; public float hand = 0.5f;
    public Action<float> Apply;
    public string TurnName => partName;
    public float HandTorque => hand;
    public void Turn(float torqueNm) => Apply?.Invoke(torqueNm);
    public void ReleaseTurn() { }
}
