using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// 1-1/2 in cam-and-groove fittings (URC 2027 1.d.ii: "a 1.5 inch diameter cam lock hose fitting with the internal sealing gasket cut
/// down to half the original thickness. This is a push-on connector"). Sizes, mm (sources: claude/servicing.md):
///   plug (male adapter) 53.4 across, 41 long, its groove ~4 deep; coupler (female) bore 2-1/8 in = 54.0; type C coupler 109 long, 86
///   across the arm lugs, 0.23 kg in polypropylene; gasket 41.3 x 55.5 x 6.35 (1/4 in), so 3.2 thick cut in half.
/// Estimates: how deep the plug goes to the halved gasket (<see cref="Seat"/>), the chamfers, the outer body.
/// Nothing snaps: the coupler is a ring of 16 staves round the bore, the plug a solid cylinder, and it goes on, stays on and comes
/// off through contact and friction alone. With the arms loose the cams don't reach into the bore, so it pushes on.
/// </summary>
public static class CamLock
{
    public const float PlugR = 0.0267f, PlugLen = 0.041f, BoreR = 0.0270f, OuterR = 0.034f, CupLen = 0.057f, CouplerLen = 0.109f;
    /// <summary>Plug face to the mouth when it sits on the halved gasket.</summary>
    public const float Seat = 0.036f;
    public const float Chamfer = 0.003f, LugHalf = 0.043f, ShankR = 0.0205f, CouplerMass = 0.23f, GasketHalf = 0.0032f;
    public const int Sides = 16;
    public const float ContactOffset = 0.001f;

    /// <summary>Glass-filled polypropylene on itself (handbook range 0.2-0.4).</summary>
    public static PhysicMaterial Poly => PropPart.Friction("Polypropylene", 0.35f, 0.3f);

    static Vector3 P(float r, float deg, float z) => new Vector3(r * Mathf.Cos(deg * Mathf.Deg2Rad), r * Mathf.Sin(deg * Mathf.Deg2Rad), z);

    /// <summary>The female coupler, its mouth at the part's origin opening toward +z, the hose shank toward -z, the lugs along ±x.</summary>
    public static Rigidbody BuildCoupler(Transform prop)
    {
        var black = PropJoints.Mat(null, new Color(0.035f, 0.035f, 0.04f), 0, 0.35f);
        var steel = PropJoints.Mat(null, new Color(0.70f, 0.71f, 0.72f), 0.85f, 0.55f);
        var rubber = PropJoints.Mat(null, new Color(0.09f, 0.09f, 0.09f), 0, 0.15f);
        var p = new PropPart(prop, Poly);
        float step = 360f / Sides, half = step / 2, c = Mathf.Cos(half * Mathf.Deg2Rad);
        // staves: flat inner faces touching the bore circle, so a round plug of the bore's size just fits
        for (int i = 0; i < Sides; i++)
        {
            float a0 = i * step - half, a1 = i * step + half, ri = BoreR / c, ro = OuterR / c, rm = (BoreR + Chamfer) / c;
            // the chamfer at the mouth is part of the stave (a separate piece leaves a seam the plug catches on)
            Vector3[] Profile(float a) => new[] { P(ri, a, -Seat), P(ri, a, -Chamfer), P(rm, a, 0), P(ro, a, 0), P(ro, a, -Seat) };
            p.Prism("stave", Profile(a0), Profile(a1), black, 900);
        }
        // the halved gasket on its shelf, the body behind it, the hose shank with its clamp
        p.Material = PropPart.Friction("Gasket (EPDM)", 0.7f, 0.6f);
        p.Rod("gasket (cut to half)", new Vector3(0, 0, -Seat), new Vector3(0, 0, -Seat - GasketHalf), OuterR - 0.001f, rubber, 1100, true, Vector3.up);
        p.Material = Poly;
        p.Rod("body", new Vector3(0, 0, -Seat - GasketHalf), new Vector3(0, 0, -CupLen), OuterR, black, 900, true, Vector3.up);
        PropJoints.Piece(p.Space, "bore (dark)", PropJoints.Cylinder(0.0190f, -Seat - 0.0002f, -Seat + 0.0002f, 24), PropJoints.Mat(null, Color.black, 0, 0));
        p.Rod("neck", new Vector3(0, 0, -CupLen), new Vector3(0, 0, -CupLen - 0.012f), OuterR * 0.85f, black, 900, true, Vector3.up, ShankR);
        p.Rod("shank", new Vector3(0, 0, -CupLen - 0.012f), new Vector3(0, 0, -CouplerLen), ShankR + 0.002f, black, 600, true, Vector3.up);
        p.Rod("hose clamp", new Vector3(0, 0, -0.082f), new Vector3(0, 0, -0.095f), ShankR + 0.0045f, steel, 0, false);
        foreach (float s in new[] { -1f, 1f })
        {
            p.Box("cam arm lug", new Vector3(s * (OuterR + LugHalf - 0.004f) / 2, 0, -0.027f), new Vector3(LugHalf - OuterR + 0.004f, 0.030f, 0.034f), black, 900);
            // arms and pull rings hang loose on their pins and give way to anything that touches them: shown, not solid
            var piv = new Vector3(s * (LugHalf - 0.003f), 0, -0.030f);
            var q = Quaternion.Euler(0, s * -32f, 0);
            p.Box("cam arm (loose)", piv + q * new Vector3(0, 0, -0.034f), new Vector3(0.003f, 0.017f, 0.068f), steel, 0, false, q);
            p.Rod("arm pin", new Vector3(s * (LugHalf - 0.003f), -0.016f, -0.030f), new Vector3(s * (LugHalf - 0.003f), 0.016f, -0.030f), 0.0028f, steel, 0, false);
            Ring(p.Space, piv + q * new Vector3(0, -0.012f, -0.066f), 0.013f, steel);
        }
        var b = p.Finish(CouplerMass);
        foreach (var col in p.Space.GetComponentsInChildren<Collider>()) col.contactOffset = ContactOffset;
        b.collisionDetectionMode = CollisionDetectionMode.Discrete;
        b.angularDrag = 0.2f;
        return b;
    }

    static void Ring(Transform parent, Vector3 at, float r, Material m)
    {
        var path = new List<Vector3>();
        for (int i = 0; i <= 20; i++) path.Add(new Vector3(0, Mathf.Cos(i * Mathf.PI / 10) * r, Mathf.Sin(i * Mathf.PI / 10) * r));
        PropJoints.Piece(parent, "pull ring", KeyboardMeshes.Tube(path, 0.0008f, 5), m, at);
    }

    /// <summary>The male plug under <paramref name="parent"/> (no Rigidbody: fixed), its face at the origin, pointing along +z.</summary>
    public static void BuildPlug(Transform parent)
    {
        var black = PropJoints.Mat(null, new Color(0.035f, 0.035f, 0.04f), 0, 0.35f);
        PropGeometry.Section S(float z, float r) => new PropGeometry.Section(new Vector3(0, 0, z), Vector3.right, r, Vector3.up, r, 2);
        // seen: face, rounded nose, lip, groove, shoulder, hex, thread into the pipe
        var m = PropGeometry.Loft(new[] { S(0, 0.0215f), S(-0.0004f, 0.0245f), S(-0.0015f, 0.0260f), S(-0.003f, PlugR), S(-0.0115f, PlugR), S(-0.0145f, 0.0235f), S(-0.0185f, 0.0226f), S(-0.0225f, 0.0235f), S(-0.0255f, PlugR), S(-PlugLen, PlugR) }, 40, "plug");
        PropJoints.Piece(parent, "plug (type F, 1-1/2 in)", m, black);
        PropJoints.Piece(parent, "bore", PropJoints.Cylinder(0.018f, -0.0002f, 0.0003f, 28), PropJoints.Mat(null, Color.black, 0, 0));
        PropJoints.Piece(parent, "hex", PropJoints.Cylinder(0.0310f, -PlugLen - 0.016f, -PlugLen, 8), black);
        // solid: the lip's cylinder and its rounded nose as a cone
        var pm = Poly;
        var a = PropJoints.Hull(parent, "plug hull", PropJoints.Cylinder(PlugR, -PlugLen, -Chamfer, Sides), pm);
        var n = PropJoints.Hull(parent, "nose hull", PropGeometry.Loft(new[] { S(-Chamfer, PlugR), S(0, PlugR - Chamfer) }, Sides, "nose"), pm);
        var h = PropJoints.Hull(parent, "hex hull", PropJoints.Cylinder(0.0310f, -PlugLen - 0.016f, -PlugLen, 8), pm);
        foreach (var c in new[] { a, n, h }) c.contactOffset = ContactOffset;
    }
}
