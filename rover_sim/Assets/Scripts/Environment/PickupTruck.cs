using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// A generic full-size pickup truck built from code (no assets, no brand): cab and hood from an extruded side profile
/// with wheel arches, an open bed with wheel wells, the tailgate down (held level by its cables), bumpers, lights, glass,
/// wheels. Truck frame: x right, y up, z forward; the rear edge of the bed is at z = 0, the ground at y = 0.
/// Used by the title screen (the rover waits in the bed). Visual only: no colliders.
/// </summary>
public static class PickupTruck
{
    public struct Materials { public Material paint, trim, glass, tire, rim, chrome, headlight, taillight, bedLiner; }

    /// <summary>Where a load sits: top of the bed floor (y), its centre (z), inner length and width, in truck space.</summary>
    public struct Bed { public float floorY, centreZ, length, width, tailgateEndZ; }

    public const float WheelRadius = 0.40f, WheelWidth = 0.28f, RearAxleZ = 0.95f, FrontAxleZ = 4.55f, Track = 1.68f;
    const float HalfW = 1.0f, BodyBottom = 0.50f, FloorY = 0.92f, BedTop = 1.42f, BedInner = 0.81f, BedFrontZ = 2.05f, BedRearZ = 0.10f;
    const float Tailgate = 0.50f;

    public static Bed Build(Transform parent, Materials m)
    {
        var root = new GameObject("Pickup truck").transform;
        root.SetParent(parent, false);

        // cab, hood and front fenders: one side profile (z, y) extruded across the body, front wheel arch cut out
        var cab = new List<Vector2> { new Vector2(2.10f, BodyBottom) };
        Arch(cab, FrontAxleZ, 0.50f);
        cab.AddRange(new[] {
            new Vector2(5.32f, BodyBottom), new Vector2(5.40f, 0.62f), new Vector2(5.42f, 1.02f), new Vector2(5.33f, 1.17f),
            new Vector2(3.85f, 1.25f), new Vector2(3.12f, 1.89f), new Vector2(2.30f, 1.93f), new Vector2(2.12f, 1.88f) });
        Part(root, "Cab", Extrude(cab, -HalfW, HalfW), m.paint);

        // bed sides: the same profile idea, rear wheel arch cut out, as thick as the bed's double wall
        var side = new List<Vector2> { new Vector2(BedRearZ, BodyBottom) };
        Arch(side, RearAxleZ, 0.50f);
        side.AddRange(new[] { new Vector2(BedFrontZ, BodyBottom), new Vector2(BedFrontZ, BedTop), new Vector2(BedRearZ, BedTop) });
        Part(root, "Bed side L", Extrude(side, -HalfW, -BedInner), m.paint);
        Part(root, "Bed side R", Extrude(side, BedInner, HalfW), m.paint);
        // top caps of the bed rails, a shade darker (plastic rail caps)
        Box(root, "Rail cap L", new Vector3(-(BedInner + HalfW) / 2, BedTop + 0.012f, (BedRearZ + BedFrontZ) / 2), new Vector3(HalfW - BedInner + 0.01f, 0.025f, BedFrontZ - BedRearZ), m.trim);
        Box(root, "Rail cap R", new Vector3((BedInner + HalfW) / 2, BedTop + 0.012f, (BedRearZ + BedFrontZ) / 2), new Vector3(HalfW - BedInner + 0.01f, 0.025f, BedFrontZ - BedRearZ), m.trim);
        Box(root, "Bed front wall", new Vector3(0, (FloorY + BedTop) / 2, BedFrontZ - 0.04f), new Vector3(2 * BedInner, BedTop - FloorY, 0.08f), m.paint);
        Box(root, "Bed floor", new Vector3(0, FloorY - 0.03f, (BedRearZ + BedFrontZ) / 2), new Vector3(2 * BedInner, 0.06f, BedFrontZ - BedRearZ), m.bedLiner);
        // floor ribs
        for (int i = -5; i <= 5; i++)
            Box(root, "Rib", new Vector3(i * 0.14f, FloorY + 0.008f, (BedRearZ + BedFrontZ) / 2 + 0.03f), new Vector3(0.05f, 0.016f, BedFrontZ - BedRearZ - 0.1f), m.bedLiner);
        // wheel wells inside the bed
        foreach (float s in new[] { -1f, 1f })
            Box(root, "Wheel well", new Vector3(s * (BedInner - 0.12f), FloorY + 0.13f, RearAxleZ), new Vector3(0.24f, 0.26f, 0.95f), m.bedLiner);
        Box(root, "Under bed", new Vector3(0, (BodyBottom + FloorY - 0.06f) / 2, (BedRearZ + BedFrontZ) / 2), new Vector3(1.24f, FloorY - 0.06f - BodyBottom, BedFrontZ - BedRearZ), m.trim);
        Box(root, "Frame", new Vector3(0, 0.42f, 2.7f), new Vector3(1.1f, 0.16f, 5.0f), m.trim);

        // tailgate down: level with the bed floor, hinged at the bed's rear edge, two cables up to the bed sides
        var tg = Box(root, "Tailgate (down)", new Vector3(0, FloorY - 0.035f, BedRearZ - Tailgate / 2), new Vector3(2 * BedInner - 0.02f, 0.07f, Tailgate), m.paint);
        Box(tg.transform.parent, "Tailgate liner", new Vector3(0, FloorY + 0.002f, BedRearZ - Tailgate / 2 + 0.02f), new Vector3(2 * BedInner - 0.12f, 0.01f, Tailgate - 0.08f), m.bedLiner);
        foreach (float s in new[] { -1f, 1f })
            Rod(root, "Tailgate cable", new Vector3(s * (BedInner - 0.03f), FloorY, BedRearZ - Tailgate + 0.03f), new Vector3(s * (BedInner + 0.02f), BedTop - 0.06f, BedRearZ + 0.04f), 0.008f, m.chrome);

        // bumpers, grille, lights
        Box(root, "Rear bumper", new Vector3(0, 0.50f, BedRearZ - 0.13f), new Vector3(2 * HalfW - 0.04f, 0.2f, 0.22f), m.chrome);
        Box(root, "Rear step", new Vector3(0, 0.56f, BedRearZ - 0.22f), new Vector3(0.5f, 0.03f, 0.12f), m.trim);
        Box(root, "Front bumper", new Vector3(0, 0.55f, 5.42f), new Vector3(2 * HalfW, 0.22f, 0.18f), m.chrome);
        Box(root, "Grille", new Vector3(0, 0.86f, 5.425f), new Vector3(1.1f, 0.30f, 0.03f), m.trim);
        for (int i = 0; i < 4; i++) Box(root, "Grille bar", new Vector3(0, 0.75f + i * 0.075f, 5.44f), new Vector3(1.04f, 0.018f, 0.02f), m.chrome);
        foreach (float s in new[] { -1f, 1f })
        {
            Box(root, "Headlight", new Vector3(s * 0.77f, 0.96f, 5.415f), new Vector3(0.36f, 0.14f, 0.04f), m.headlight);
            Box(root, "Taillight", new Vector3(s * (HalfW - 0.07f), 1.18f, BedRearZ - 0.005f), new Vector3(0.12f, 0.36f, 0.02f), m.taillight);
            Box(root, "Mirror", new Vector3(s * 1.13f, 1.42f, 3.72f), new Vector3(0.22f, 0.19f, 0.07f), m.trim);
            Box(root, "Mirror arm", new Vector3(s * 1.03f, 1.36f, 3.74f), new Vector3(0.08f, 0.04f, 0.04f), m.trim);
            Box(root, "Door handle", new Vector3(s * (HalfW + 0.012f), 1.17f, 3.18f), new Vector3(0.02f, 0.035f, 0.16f), m.trim);
            Box(root, "Door handle", new Vector3(s * (HalfW + 0.012f), 1.17f, 2.42f), new Vector3(0.02f, 0.035f, 0.14f), m.trim);
            Box(root, "Step bar", new Vector3(s * 1.05f, 0.42f, 3.0f), new Vector3(0.10f, 0.05f, 1.6f), m.trim);
            // door seams
            Box(root, "Door seam", new Vector3(s * (HalfW + 0.002f), 1.0f, 2.86f), new Vector3(0.006f, 0.95f, 0.012f), m.trim);
            Box(root, "Door seam", new Vector3(s * (HalfW + 0.002f), 0.98f, 3.82f), new Vector3(0.006f, 0.9f, 0.012f), m.trim);
        }

        // glass: just outside the body's faces
        Quad(root, "Windshield", new[] { new Vector3(-0.86f, 1.28f, 3.84f), new Vector3(0.86f, 1.28f, 3.84f), new Vector3(0.80f, 1.85f, 3.17f), new Vector3(-0.80f, 1.85f, 3.17f) }, new Vector3(0, 0.68f, 0.73f), 0.006f, m.glass);
        Quad(root, "Rear window", new[] { new Vector3(-0.72f, 1.36f, 2.10f), new Vector3(0.72f, 1.36f, 2.10f), new Vector3(0.70f, 1.80f, 2.11f), new Vector3(-0.70f, 1.80f, 2.11f) }, Vector3.back, 0.012f, m.glass);
        foreach (float s in new[] { -1f, 1f })
        {
            float x = s * (HalfW + 0.004f);
            // front door window (raked front edge following the windshield) and rear door window, a pillar between them
            Quad(root, "Side window", new[] { new Vector3(x, 1.30f, 2.93f), new Vector3(x, 1.30f, 3.70f), new Vector3(x, 1.82f, 3.20f), new Vector3(x, 1.84f, 2.93f) }, Vector3.right * s, 0, m.glass);
            Quad(root, "Side window", new[] { new Vector3(x, 1.30f, 2.24f), new Vector3(x, 1.30f, 2.82f), new Vector3(x, 1.84f, 2.82f), new Vector3(x, 1.86f, 2.30f) }, Vector3.right * s, 0, m.glass);
        }

        // wheels
        foreach (float z in new[] { RearAxleZ, FrontAxleZ })
            foreach (float s in new[] { -1f, 1f })
                Wheel(root, new Vector3(s * Track / 2, WheelRadius, z), s, m);

        return new Bed { floorY = FloorY, centreZ = (BedRearZ + BedFrontZ) / 2, length = BedFrontZ - BedRearZ - 0.08f, width = 2 * BedInner, tailgateEndZ = BedRearZ - Tailgate };
    }

    // Arch over a wheel at axle z (radius r about the wheel centre), from the rear end to the front end of the bottom edge.
    static void Arch(List<Vector2> pts, float z, float r)
    {
        float y0 = WheelRadius;
        float a0 = Mathf.Asin(Mathf.Clamp((BodyBottom - y0) / r, -1, 1));
        for (int i = 0; i <= 14; i++)
        {
            float a = Mathf.Lerp(Mathf.PI - a0, a0, i / 14f);
            pts.Add(new Vector2(z + r * Mathf.Cos(a), y0 + r * Mathf.Sin(a)));
        }
    }

    public static GameObject Part(Transform parent, string name, Mesh mesh, Material mat)
    {
        var go = new GameObject(name);
        go.transform.SetParent(parent, false);
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        go.AddComponent<MeshRenderer>().sharedMaterial = mat;
        return go;
    }

    public static GameObject Box(Transform parent, string name, Vector3 centre, Vector3 size, Material mat)
    {
        var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
        Object.Destroy(go.GetComponent<Collider>());
        go.name = name;
        go.transform.SetParent(parent, false);
        go.transform.localPosition = centre;
        go.transform.localScale = size;
        go.GetComponent<MeshRenderer>().sharedMaterial = mat;
        return go;
    }

    public static void Rod(Transform parent, string name, Vector3 a, Vector3 b, float radius, Material mat)
    {
        var go = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        Object.Destroy(go.GetComponent<Collider>());
        go.name = name;
        go.transform.SetParent(parent, false);
        go.transform.localPosition = (a + b) / 2;
        go.transform.localRotation = Quaternion.FromToRotation(Vector3.up, b - a);
        go.transform.localScale = new Vector3(2 * radius, (b - a).magnitude / 2, 2 * radius);
        go.GetComponent<MeshRenderer>().sharedMaterial = mat;
    }

    // A flat 4-corner panel (corners in order round its edge) facing `outward`, pushed out by `push` metres.
    static void Quad(Transform parent, string name, Vector3[] c, Vector3 outward, float push, Material mat)
    {
        var mesh = new Mesh { name = name };
        var off = outward.normalized * push;
        mesh.vertices = new[] { c[0] + off, c[1] + off, c[2] + off, c[3] + off };
        mesh.uv = new[] { new Vector2(0, 0), new Vector2(1, 0), new Vector2(1, 1), new Vector2(0, 1) };
        // Unity's face normal for (a, b, c) is cross(b - a, c - a); pick the order whose normal points outward
        bool keep = Vector3.Dot(Vector3.Cross(c[1] - c[0], c[2] - c[0]), outward) > 0;
        mesh.triangles = keep ? new[] { 0, 1, 2, 0, 2, 3 } : new[] { 0, 2, 1, 0, 3, 2 };
        mesh.RecalculateNormals(); mesh.RecalculateBounds();
        Part(parent, name, mesh, mat);
    }

    static void Wheel(Transform parent, Vector3 centre, float side, Materials m)
    {
        var w = new GameObject("Wheel").transform;
        w.SetParent(parent, false);
        w.localPosition = centre;
        Part(w, "Tyre", Cylinder(WheelRadius, WheelWidth, 32, WheelRadius * 0.62f), m.tire);
        var rim = Part(w, "Rim", Disc(WheelRadius * 0.6f, 24), m.rim);
        rim.transform.localPosition = new Vector3(side * (WheelWidth / 2 - 0.035f), 0, 0);
        rim.transform.localRotation = Quaternion.Euler(0, side > 0 ? 0 : 180, 0);
        var hub = Part(w, "Hub", Disc(WheelRadius * 0.17f, 12), m.chrome);
        hub.transform.localPosition = new Vector3(side * (WheelWidth / 2 - 0.025f), 0, 0);
        hub.transform.localRotation = rim.transform.localRotation;
        for (int i = 0; i < 6; i++)
        {
            float a = i * Mathf.PI / 3;
            var lug = GameObject.CreatePrimitive(PrimitiveType.Cube);
            Object.Destroy(lug.GetComponent<Collider>());
            lug.transform.SetParent(w, false);
            lug.transform.localPosition = new Vector3(side * (WheelWidth / 2 - 0.03f), 0.11f * Mathf.Sin(a), 0.11f * Mathf.Cos(a));
            lug.transform.localScale = new Vector3(0.02f, 0.025f, 0.025f);
            lug.GetComponent<MeshRenderer>().sharedMaterial = m.chrome;
        }
    }

    // Tyre: a tube along x (tread + sidewalls down to the rim radius), outward faces only.
    static Mesh Cylinder(float r, float width, int n, float rIn)
    {
        var v = new List<Vector3>(); var t = new List<int>(); var nr = new List<Vector3>();
        float h = width / 2;
        // tread, slightly rounded shoulders
        float[] xs = { -h, -h * 0.85f, h * 0.85f, h };
        float[] rs = { r - 0.025f, r, r, r - 0.025f };
        for (int i = 0; i <= n; i++)
        {
            float a = i * 2 * Mathf.PI / n;
            var d = new Vector3(0, Mathf.Sin(a), Mathf.Cos(a));
            for (int k = 0; k < 4; k++) { v.Add(new Vector3(xs[k], 0, 0) + d * rs[k]); nr.Add((d + Vector3.right * (k == 0 ? -0.6f : k == 3 ? 0.6f : 0)).normalized); }
        }
        for (int i = 0; i < n; i++)
            for (int k = 0; k < 3; k++)
            {
                int a = i * 4 + k, b = (i + 1) * 4 + k;
                t.AddRange(new[] { a, a + 1, b, a + 1, b + 1, b });
            }
        // sidewalls (rings from the shoulder down to the rim)
        foreach (float s in new[] { -1f, 1f })
        {
            int b0 = v.Count;
            for (int i = 0; i <= n; i++)
            {
                float a = i * 2 * Mathf.PI / n;
                var d = new Vector3(0, Mathf.Sin(a), Mathf.Cos(a));
                v.Add(new Vector3(s * h, 0, 0) + d * (r - 0.025f)); nr.Add(Vector3.right * s);
                v.Add(new Vector3(s * h * 0.9f, 0, 0) + d * rIn); nr.Add(Vector3.right * s);
            }
            for (int i = 0; i < n; i++)
            {
                int a = b0 + i * 2, b = b0 + (i + 1) * 2;
                if (s > 0) t.AddRange(new[] { a, a + 1, b, b, a + 1, b + 1 });
                else t.AddRange(new[] { a, b, a + 1, a + 1, b, b + 1 });
            }
        }
        var mesh = new Mesh { name = "Tyre" };
        mesh.SetVertices(v); mesh.SetNormals(nr); mesh.SetTriangles(t, 0); mesh.RecalculateBounds();
        return mesh;
    }

    /// <summary>A cone frustum along +y from y = 0 (bottom radius r0) to y = h (top radius r1), closed at the bottom.</summary>
    public static Mesh Frustum(float r0, float r1, float h, int n)
    {
        var v = new List<Vector3>(); var t = new List<int>();
        for (int i = 0; i <= n; i++)
        {
            float a = i * 2 * Mathf.PI / n;
            v.Add(new Vector3(r0 * Mathf.Cos(a), 0, r0 * Mathf.Sin(a)));
            v.Add(new Vector3(r1 * Mathf.Cos(a), h, r1 * Mathf.Sin(a)));
        }
        for (int i = 0; i < n; i++) { int a = 2 * i, b = 2 * i + 2; t.AddRange(new[] { a, a + 1, b, b, a + 1, b + 1 }); }
        int top = v.Count; v.Add(new Vector3(0, h, 0));
        for (int i = 0; i < n; i++) t.AddRange(new[] { top, 2 * i + 3, 2 * i + 1 });
        var mesh = new Mesh { name = "Frustum" };
        mesh.SetVertices(v); mesh.SetTriangles(t, 0); mesh.RecalculateNormals(); mesh.RecalculateBounds();
        return mesh;
    }

    // A dished disc facing +x (the wheel's outside), for rims and hub caps.
    static Mesh Disc(float r, int n)
    {
        var v = new List<Vector3> { new Vector3(0.02f, 0, 0) }; var t = new List<int>();
        for (int i = 0; i <= n; i++) { float a = i * 2 * Mathf.PI / n; v.Add(new Vector3(0, r * Mathf.Sin(a), r * Mathf.Cos(a))); }
        for (int i = 1; i <= n; i++) t.AddRange(new[] { 0, i + 1, i });
        var mesh = new Mesh { name = "Disc" };
        mesh.SetVertices(v); mesh.SetTriangles(t, 0); mesh.RecalculateNormals(); mesh.RecalculateBounds();
        return mesh;
    }

    /// <summary>Extrude a side profile (points (z, y), either winding) from x0 to x1: two caps + flat-shaded walls.</summary>
    static Mesh Extrude(List<Vector2> profile, float x0, float x1)
    {
        var p = new List<Vector2>(profile);
        if (SignedArea(p) < 0) p.Reverse();             // counter-clockwise in (z, y)
        var v = new List<Vector3>(); var t = new List<int>(); var uv = new List<Vector2>();
        var tri = EarClip(p);
        foreach (var (x, flip) in new[] { (x1, true), (x0, false) })
        {
            int b = v.Count;
            foreach (var q in p) { v.Add(new Vector3(x, q.y, q.x)); uv.Add(new Vector2(q.x, q.y)); }
            for (int i = 0; i < tri.Count; i += 3)
                if (flip) t.AddRange(new[] { b + tri[i], b + tri[i + 2], b + tri[i + 1] });
                else t.AddRange(new[] { b + tri[i], b + tri[i + 1], b + tri[i + 2] });
        }
        for (int i = 0; i < p.Count; i++)
        {
            var a = p[i]; var c = p[(i + 1) % p.Count];
            int b = v.Count;
            v.Add(new Vector3(x0, a.y, a.x)); v.Add(new Vector3(x1, a.y, a.x)); v.Add(new Vector3(x1, c.y, c.x)); v.Add(new Vector3(x0, c.y, c.x));
            float len = (c - a).magnitude;
            uv.Add(new Vector2(0, 0)); uv.Add(new Vector2(x1 - x0, 0)); uv.Add(new Vector2(x1 - x0, len)); uv.Add(new Vector2(0, len));
            t.AddRange(new[] { b, b + 1, b + 2, b, b + 2, b + 3 });
        }
        var mesh = new Mesh { name = "Extrusion" };
        mesh.SetVertices(v); mesh.SetUVs(0, uv); mesh.SetTriangles(t, 0);
        // Winding: the profile is counter-clockwise seen from +x (z right, y up), Unity's front faces are clockwise, so
        // the +x cap is reversed and the -x cap (seen mirrored) is not; each wall quad (x0,a)(x1,a)(x1,c) faces out.
        // Flat shading: walls have their own vertices, each cap shares its own.
        mesh.RecalculateNormals(); mesh.RecalculateBounds();
        return mesh;
    }

    static float SignedArea(List<Vector2> p)
    {
        float a = 0;
        for (int i = 0; i < p.Count; i++) { var u = p[i]; var w = p[(i + 1) % p.Count]; a += u.x * w.y - w.x * u.y; }
        return a / 2;
    }

    // Ear clipping for a simple counter-clockwise polygon; returns index triples.
    static List<int> EarClip(List<Vector2> p)
    {
        var idx = new List<int>(); for (int i = 0; i < p.Count; i++) idx.Add(i);
        var tris = new List<int>();
        int guard = 0;
        while (idx.Count > 3 && guard++ < 10000)
        {
            bool cut = false;
            for (int i = 0; i < idx.Count; i++)
            {
                int ia = idx[(i + idx.Count - 1) % idx.Count], ib = idx[i], ic = idx[(i + 1) % idx.Count];
                Vector2 a = p[ia], b = p[ib], c = p[ic];
                if ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) <= 1e-9f) continue;   // reflex
                bool inside = false;
                foreach (int j in idx)
                {
                    if (j == ia || j == ib || j == ic) continue;
                    if (InTri(p[j], a, b, c)) { inside = true; break; }
                }
                if (inside) continue;
                tris.AddRange(new[] { ia, ib, ic });
                idx.RemoveAt(i);
                cut = true;
                break;
            }
            if (!cut) break;
        }
        if (idx.Count == 3) tris.AddRange(new[] { idx[0], idx[1], idx[2] });
        return tris;
    }

    static bool InTri(Vector2 p, Vector2 a, Vector2 b, Vector2 c)
    {
        float d1 = (p.x - b.x) * (a.y - b.y) - (a.x - b.x) * (p.y - b.y);
        float d2 = (p.x - c.x) * (b.y - c.y) - (b.x - c.x) * (p.y - c.y);
        float d3 = (p.x - a.x) * (c.y - a.y) - (c.x - a.x) * (p.y - a.y);
        bool neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
        return !(neg && pos);
    }
}
