using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The sample tube (URC 2027 1.d.ii: "test tube sized", nothing more). A 16 x 100 mm glass culture tube (a standard size, 1.2 mm wall)
/// with a 19 mm screw cap and 4 cm of soil in it: ~25 g from the parts. Local frame: origin = the bottom, +y = up to the cap.
/// </summary>
public class SampleTube : MonoBehaviour
{
    public static readonly List<SampleTube> All = new List<SampleTube>();
    public const float Length = 0.100f, Radius = 0.008f, CapRadius = 0.0095f, CapLength = 0.018f, Total = 0.103f;
    public Rigidbody Body { get; private set; }
    public Vector3 GripPoint => transform.TransformPoint(0, Total - CapLength / 2 - 0.002f, 0);

    void OnEnable() { if (!All.Contains(this)) All.Add(this); }
    void OnDisable() => All.Remove(this);

    void Start() { SoilProp.Add(Body); ImpactSound.Add(Body, SimFlake.Audio.Things.Tube); }

    void Awake()
    {
        var glass = PropJoints.Mat(null, new Color(0.78f, 0.86f, 0.9f), 0.1f, 0.92f);
        var soil = PropJoints.Mat(null, new Color(0.55f, 0.42f, 0.33f), 0, 0.05f);
        var cap = PropJoints.Mat(null, new Color(0.8f, 0.12f, 0.1f), 0, 0.4f);
        var p = new PropPart(transform, PropPart.Friction("Tube (glass)", 0.4f, 0.35f));
        // glass: the wall's share of the solid cylinder
        float wall = 1 - Mathf.Pow((Radius - 0.0012f) / Radius, 2);
        p.Rod("glass", new Vector3(0, 0.004f, 0), new Vector3(0, Length, 0), Radius, glass, 2230f * wall);
        p.Rod("bottom", new Vector3(0, 0.004f, 0), Vector3.zero, Radius, glass, 2230f * 0.5f, true, Vector3.forward, Radius * 0.55f);
        p.Rod("soil", new Vector3(0, 0.003f, 0), new Vector3(0, 0.043f, 0), Radius + 0.0001f, soil, 1600f * (1 - wall), false);
        p.Material = PropPart.Friction("Tube cap (ribbed PP)", 0.5f, 0.45f);
        p.Rod("cap", new Vector3(0, Total - CapLength, 0), new Vector3(0, Total, 0), CapRadius, cap, 500f);
        Body = p.Finish();
        Body.maxAngularVelocity = 50;
    }
}
