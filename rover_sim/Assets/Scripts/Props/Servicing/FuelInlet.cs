using System;
using UnityEngine;

/// <summary>
/// The lander's fuel inlet: a fixed 1-1/2 in cam-lock plug (<see cref="CamLock"/>) to push the hose's coupler onto. Local frame:
/// origin = the plug's face, +z = out of the lander. <see cref="Depth"/> is how far the nearest coupler is on, m.
/// </summary>
public class FuelInlet : MonoBehaviour, IPropControl
{
    public string controlName = "fuel_inlet";
    [Tooltip("Connected when the plug's face is within this of the gasket, m.")] public float tolerance = 0.003f;
    public float Depth { get; private set; }
    public float OffsetMm { get; private set; }
    public float TiltDeg { get; private set; }
    public bool Connected => state == "connected";
    public string ControlName => controlName;
    public float ControlPosition => Depth;
    public string ControlState => state;
    public event Action<IPropControl, string> StateChanged;
    string state = "free";

    void Awake() => CamLock.BuildPlug(transform);

    void FixedUpdate()
    {
        Depth = 0; OffsetMm = 999; TiltDeg = 180;
        foreach (var h in FuelHose.All)
        {
            if (h.Coupler == null) continue;
            var q = h.Coupler.transform.InverseTransformPoint(transform.position);
            float off = new Vector2(q.x, q.y).magnitude * 1000, tilt = Vector3.Angle(h.Coupler.transform.forward, -transform.forward);
            if (off > 12 || tilt > 12 || q.z > 0 || q.z < -CamLock.CupLen) continue;
            Depth = -q.z; OffsetMm = off; TiltDeg = tilt;
        }
        string s = Depth <= 0 ? "free" : Depth > CamLock.Seat - tolerance ? "connected" : "partly on";
        if (s != state) { state = s; StateChanged?.Invoke(this, s); }
    }
}
