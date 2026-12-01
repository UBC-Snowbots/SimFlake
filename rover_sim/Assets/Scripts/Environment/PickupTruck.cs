using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The team's truck, from code: a mid-size crew-cab pickup in deep blue metallic, modelled on the team's Chevy Colorado
/// (its size and shape, no badges): cab and hood from an extruded side profile with wheel arches, a short open bed with
/// wheel wells, the tailgate down on its cables, a chrome step bumper with a plate, a hitch receiver (and what hangs
/// from it), tall taillights, a third brake light, a black grille with a chrome bar. Truck frame: x right, y up,
/// z forward; the rear edge of the bed is at z = 0, the ground at y = 0. Used by the title screen. Visual only: no colliders.
/// </summary>
public static class PickupTruck
{
    public struct Materials { public Material paint, trim, glass, tire, rim, chrome, headlight, taillight, bedLiner, plate, hitchToy; }

    /// <summary>Where a load sits: top of the bed floor (y), its centre (z), inner length and width, in truck space.</summary>
    public struct Bed { public float floorY, centreZ, length, width, tailgateEndZ; }

    // Colorado crew cab, short box: 1.88 m wide, 3.26 m wheelbase, 1.57 m bed, ~1.8 m tall
    public const float WheelRadius = 0.38f, WheelWidth = 0.26f, RearAxleZ = 0.80f, FrontAxleZ = 4.06f, Track = 1.58f;
    /// <summary>Top of the bed sides (truck space).</summary>
    public const float BedTopY = BedTop;
    const float HalfW = 0.94f, BodyBottom = 0.50f, FloorY = 0.86f, BedTop = 1.34f, BedInner = 0.735f, BedFrontZ = 1.67f, BedRearZ = 0.10f;
    const float Tailgate = 0.48f, ArchR = 0.47f;

    /// <summary>The thing hanging off the hitch (it sways a little); null until built.</summary>
    public static Transform HitchToy { get; private set; }
    /// <summary>End of the hitch receiver (where the pin goes through), for pointing at it (title screen).</summary>
    public static Transform Hitch { get; private set; }

    public static Bed Build(Transform parent, Materials m)
    {
        var root = new GameObject("Pickup truck").transform;
        root.SetParent(parent, false);

        // cab, hood and front fenders: one side profile (z, y) extruded across the body, front wheel arch cut out
        var cab = new List<Vector2> { new Vector2(1.73f, BodyBottom) };
        Arch(cab, FrontAxleZ, ArchR);
        cab.AddRange(new[] {
            new Vector2(4.90f, BodyBottom), new Vector2(4.98f, 0.60f), new Vector2(5.00f, 0.98f), new Vector2(4.92f, 1.10f),
            new Vector2(3.50f, 1.17f), new Vector2(2.78f, 1.76f), new Vector2(1.92f, 1.80f), new Vector2(1.75f, 1.76f) });
        Part(root, "Cab", Extrude(cab, -HalfW, HalfW), m.paint);

        // bed sides: the same profile idea, rear wheel arch cut out, as thick as the bed's double wall
        var side = new List<Vector2> { new Vector2(BedRearZ, BodyBottom) };
        Arch(side, RearAxleZ, ArchR);
        side.AddRange(new[] { new Vector2(BedFrontZ, BodyBottom), new Vector2(BedFrontZ, BedTop), new Vector2(BedRearZ, BedTop) });
        Part(root, "Bed side L", Extrude(side, -HalfW, -BedInner), m.paint);
        Part(root, "Bed side R", Extrude(side, BedInner, HalfW), m.paint);
        float bedMid = (BedRearZ + BedFrontZ) / 2, bedLen = BedFrontZ - BedRearZ;
        Box(root, "Rail cap L", new Vector3(-(BedInner + HalfW) / 2, BedTop + 0.012f, bedMid), new Vector3(HalfW - BedInner + 0.01f, 0.025f, bedLen), m.trim);
        Box(root, "Rail cap R", new Vector3((BedInner + HalfW) / 2, BedTop + 0.012f, bedMid), new Vector3(HalfW - BedInner + 0.01f, 0.025f, bedLen), m.trim);
        Box(root, "Bed front wall", new Vector3(0, (FloorY + BedTop) / 2, BedFrontZ - 0.04f), new Vector3(2 * BedInner, BedTop - FloorY, 0.08f), m.paint);
        Box(root, "Bed floor", new Vector3(0, FloorY - 0.03f, bedMid), new Vector3(2 * BedInner, 0.06f, bedLen), m.bedLiner);
        for (int i = -4; i <= 4; i++)
            Box(root, "Rib", new Vector3(i * 0.15f, FloorY + 0.008f, bedMid + 0.03f), new Vector3(0.05f, 0.016f, bedLen - 0.1f), m.bedLiner);
        foreach (float s in new[] { -1f, 1f })
            Box(root, "Wheel well", new Vector3(s * (BedInner - 0.11f), FloorY + 0.12f, RearAxleZ), new Vector3(0.22f, 0.24f, 0.9f), m.bedLiner);
        Box(root, "Under bed", new Vector3(0, (BodyBottom + FloorY - 0.06f) / 2, bedMid), new Vector3(1.08f, FloorY - 0.06f - BodyBottom, bedLen), m.trim);
        Box(root, "Frame", new Vector3(0, 0.40f, 2.5f), new Vector3(1.0f, 0.14f, 4.6f), m.trim);

        // tailgate down: level with the bed floor, hinged at the bed's rear edge, two cables up to the bed sides
        Box(root, "Tailgate (down)", new Vector3(0, FloorY - 0.035f, BedRearZ - Tailgate / 2), new Vector3(2 * BedInner - 0.02f, 0.07f, Tailgate), m.paint);
        Box(root, "Tailgate liner", new Vector3(0, FloorY + 0.002f, BedRearZ - Tailgate / 2 + 0.02f), new Vector3(2 * BedInner - 0.12f, 0.01f, Tailgate - 0.08f), m.bedLiner);
        Box(root, "Tailgate handle", new Vector3(0, FloorY - 0.075f, BedRearZ - Tailgate + 0.07f), new Vector3(0.26f, 0.012f, 0.08f), m.trim);
        foreach (float s in new[] { -1f, 1f })
            Rod(root, "Tailgate cable", new Vector3(s * (BedInner - 0.03f), FloorY, BedRearZ - Tailgate + 0.03f), new Vector3(s * (BedInner + 0.02f), BedTop - 0.06f, BedRearZ + 0.04f), 0.007f, m.chrome);

        // chrome step bumper: black step pad on top, the plate in a recess, a black valance under it, the hitch receiver
        float bz = BedRearZ - 0.12f;
        Box(root, "Rear bumper", new Vector3(0, 0.50f, bz), new Vector3(1.78f, 0.22f, 0.22f), m.chrome);
        Box(root, "Bumper step pad", new Vector3(0, 0.615f, bz - 0.01f), new Vector3(0.72f, 0.015f, 0.17f), m.trim);
        Box(root, "Plate recess", new Vector3(0, 0.49f, bz - 0.106f), new Vector3(0.38f, 0.19f, 0.01f), m.trim);
        Plate(root, new Vector3(0, 0.49f, bz - 0.113f), m.plate);
        foreach (float s in new[] { -1f, 1f })
            Box(root, "Bumper sensor", new Vector3(s * 0.33f, 0.50f, bz - 0.111f), new Vector3(0.07f, 0.07f, 0.006f), m.trim);
        Box(root, "Valance", new Vector3(0, 0.36f, bz + 0.03f), new Vector3(1.6f, 0.07f, 0.16f), m.trim);
        Box(root, "Hitch receiver", new Vector3(0, 0.33f, bz - 0.08f), new Vector3(0.065f, 0.065f, 0.24f), m.trim);
        Rod(root, "Hitch pin", new Vector3(-0.05f, 0.33f, bz - 0.17f), new Vector3(0.05f, 0.33f, bz - 0.17f), 0.006f, m.chrome);
        Hitch = new GameObject("Hitch point").transform;
        Hitch.SetParent(root, false);
        Hitch.localPosition = new Vector3(0, 0.33f, bz - 0.17f);
        // only from the start with a material (TitleScreen.hitchAccessory); else it is earned (AddHitchToy)
        HitchToy = m.hitchToy != null ? AddHitchToy(m.hitchToy, m.chrome) : null;

        // lights
        foreach (float s in new[] { -1f, 1f })
        {
            Box(root, "Taillight", new Vector3(s * (HalfW - 0.06f), 1.13f, BedRearZ - 0.005f), new Vector3(0.10f, 0.30f, 0.02f), m.taillight);
            Box(root, "Reverse light", new Vector3(s * (HalfW - 0.06f), 0.95f, BedRearZ - 0.005f), new Vector3(0.10f, 0.07f, 0.02f), m.headlight);
        }
        Box(root, "Third brake light", new Vector3(0, 1.80f, 1.77f), new Vector3(0.30f, 0.035f, 0.05f), m.taillight);

        // front: body-coloured bumper over a black intake, black grille with a chrome bar, swept headlights
        Box(root, "Front bumper", new Vector3(0, 0.60f, 4.95f), new Vector3(2 * HalfW - 0.04f, 0.2f, 0.14f), m.paint);
        Box(root, "Lower intake", new Vector3(0, 0.48f, 5.01f), new Vector3(1.1f, 0.10f, 0.04f), m.trim);
        Box(root, "Grille", new Vector3(0, 0.86f, 5.005f), new Vector3(0.95f, 0.28f, 0.03f), m.trim);
        Box(root, "Grille bar", new Vector3(0, 0.86f, 5.02f), new Vector3(1.02f, 0.05f, 0.02f), m.chrome);
        foreach (float s in new[] { -1f, 1f })
        {
            Box(root, "Headlight", new Vector3(s * 0.69f, 0.93f, 4.975f), new Vector3(0.34f, 0.12f, 0.05f), m.headlight);
            Box(root, "Mirror", new Vector3(s * 1.04f, 1.34f, 3.32f), new Vector3(0.2f, 0.17f, 0.07f), m.trim);
            Box(root, "Mirror arm", new Vector3(s * 0.96f, 1.29f, 3.34f), new Vector3(0.08f, 0.04f, 0.04f), m.trim);
            Box(root, "Door handle", new Vector3(s * (HalfW + 0.012f), 1.10f, 2.78f), new Vector3(0.02f, 0.035f, 0.15f), m.trim);
            Box(root, "Door handle", new Vector3(s * (HalfW + 0.012f), 1.10f, 2.06f), new Vector3(0.02f, 0.035f, 0.14f), m.trim);
            Box(root, "Step bar", new Vector3(s * 0.99f, 0.40f, 2.6f), new Vector3(0.09f, 0.05f, 1.5f), m.trim);
            Box(root, "Door seam", new Vector3(s * (HalfW + 0.002f), 0.98f, 2.44f), new Vector3(0.006f, 0.9f, 0.012f), m.trim);
            Box(root, "Door seam", new Vector3(s * (HalfW + 0.002f), 0.95f, 3.44f), new Vector3(0.006f, 0.86f, 0.012f), m.trim);
            Box(root, "Door seam", new Vector3(s * (HalfW + 0.002f), 0.98f, 1.80f), new Vector3(0.006f, 0.9f, 0.012f), m.trim);
        }

        // glass: just outside the body's faces
        Quad(root, "Windshield", new[] { new Vector3(-0.80f, 1.20f, 3.48f), new Vector3(0.80f, 1.20f, 3.48f), new Vector3(0.74f, 1.72f, 2.84f), new Vector3(-0.74f, 1.72f, 2.84f) }, new Vector3(0, 0.77f, 0.63f), 0.006f, m.glass);
        Quad(root, "Rear window", new[] { new Vector3(-0.62f, 1.30f, 1.735f), new Vector3(0.62f, 1.30f, 1.735f), new Vector3(0.60f, 1.70f, 1.75f), new Vector3(-0.60f, 1.70f, 1.75f) }, Vector3.back, 0.012f, m.glass);
        foreach (float s in new[] { -1f, 1f })
        {
            float x = s * (HalfW + 0.004f);
            Quad(root, "Side window", new[] { new Vector3(x, 1.22f, 2.48f), new Vector3(x, 1.22f, 3.36f), new Vector3(x, 1.70f, 2.90f), new Vector3(x, 1.73f, 2.48f) }, Vector3.right * s, 0, m.glass);
            Quad(root, "Side window", new[] { new Vector3(x, 1.22f, 1.86f), new Vector3(x, 1.22f, 2.40f), new Vector3(x, 1.74f, 2.40f), new Vector3(x, 1.76f, 1.92f) }, Vector3.right * s, 0, m.glass);
        }

        // wheels
        foreach (float z in new[] { RearAxleZ, FrontAxleZ })
            foreach (float s in new[] { -1f, 1f })
                Wheel(root, new Vector3(s * Track / 2, WheelRadius, z), s, m);

        return new Bed { floorY = FloorY, centreZ = bedMid, length = bedLen - 0.08f, width = 2 * BedInner, tailgateEndZ = BedRearZ - Tailgate };
    }

    // A BC-style plate (white, blue letters), its own number. On the bumper, facing back.
    static void Plate(Transform parent, Vector3 centre, Material white)
    {
        var plate = Box(parent, "Licence plate", centre, new Vector3(0.31f, 0.155f, 0.006f), white);
        var font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        if (font == null) return;
        void Text(string text, float y, float size, Color c)
        {
            var go = new GameObject("Plate text");
            go.transform.SetParent(parent, false);
            go.transform.localPosition = centre + new Vector3(0, y, -0.0045f);
            // a TextMesh reads from its -z side: from behind the truck, as it is
            var tm = go.AddComponent<TextMesh>();
            tm.font = font; tm.text = text; tm.fontSize = 96; tm.characterSize = size; tm.color = c;
            tm.anchor = TextAnchor.MiddleCenter; tm.alignment = TextAlignment.Center;
            go.GetComponent<MeshRenderer>().sharedMaterial = WorldText.Material(font);
        }
        var blue = new Color(0.08f, 0.22f, 0.55f);
        Text("BRITISH COLUMBIA", 0.055f, 0.0016f, blue);
        Text("SNOWBOT", -0.012f, 0.0046f, blue);
    }

    /// <summary>Hang the accessory on the hitch pin (once); returns its pivot (it swings about it).</summary>
    public static Transform AddHitchToy(Material toy, Material ring)
    {
        if (HitchToy != null) return HitchToy;
        if (Hitch == null) return null;
        return HitchToy = Dangle(Hitch.parent, Hitch.localPosition + new Vector3(-0.045f, -0.025f, 0), toy, ring);
    }

    // Hanging off the hitch, as on the real truck. Small, pale, mostly in the bumper's shadow.
    static Transform Dangle(Transform parent, Vector3 top, Material mat, Material ring)
    {
        var pivot = new GameObject("Hitch accessory").transform;
        pivot.SetParent(parent, false);
        pivot.localPosition = top;
        Rod(pivot, "Ring", new Vector3(0, 0.012f, 0), new Vector3(0, -0.008f, 0), 0.006f, ring);
        Rod(pivot, "Neck", new Vector3(0, -0.005f, 0), new Vector3(0, -0.045f, 0), 0.011f, mat);
        foreach (float s in new[] { -1f, 1f })
        {
            var lobe = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            Object.Destroy(lobe.GetComponent<Collider>());
            lobe.name = "Lobe";
            lobe.transform.SetParent(pivot, false);
            lobe.transform.localPosition = new Vector3(s * 0.021f, -0.075f - (s > 0 ? 0.006f : 0f), 0);
            lobe.transform.localScale = new Vector3(0.046f, 0.058f, 0.044f);
            lobe.GetComponent<MeshRenderer>().sharedMaterial = mat;
        }
        return pivot;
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
