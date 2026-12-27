using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The model of a Mossberg 500 pump-action 12 gauge (the 18.5" cylinder-bore "Persuader" type: 6 shots, 5 in the tube + 1),
/// built from its size and shape at run time (boxes, cylinders and an extruded stock; no badges, no textures). Frame like the
/// double-barrel's prefab: origin = the right hand's grip on the wrist of the stock, +z = muzzle, +y = up.
/// Sizes: overall 1.003 m (39.5"), barrel 470 mm (18.5") of ~21 mm outside diameter, length of pull 356 mm (14"), drop at comb
/// 38 mm and at heel 64 mm (1.5" / 2.5") under the line of sight, 3.1 kg (6.8 lb); maker's published numbers. Estimated (not
/// published, sized from photos): the receiver (220 x 30 x 46 mm), the 24 mm magazine tube, the forend (190 mm, ribbed) and its
/// stroke (95 mm: a 70 mm shell and the bolt's lock-up).
/// Children the item uses: "Muzzle", "Slide" (forend, action bars and bolt: moves back by <see cref="Stroke"/> to pump), and
/// "Forend" under the slide (where the left hand holds).
/// </summary>
public static class MossbergModel
{
    public const float Mass = 3.1f;
    /// <summary>Height of the bore above the grip.</summary>
    public const float Bore = 0.045f;
    /// <summary>Line of sight: over the flat top of the receiver (no rear sight) to the top of the bead.</summary>
    public const float SightLine = 0.066f, RearSightZ = 0.06f, BeadZ = 0.705f, MuzzleZ = 0.715f;
    /// <summary>m the forend (and the bolt) travels back to pump.</summary>
    public const float Stroke = 0.095f;
    /// <summary>Where cases leave: the ejection port on the right of the receiver.</summary>
    public static readonly Vector3 Port = new Vector3(0.02f, Bore + 0.004f, 0.15f);
    /// <summary>The loading port under the receiver (shells go into the tube from below).</summary>
    public static readonly Vector3 LoadPort = new Vector3(0, 0.0f, 0.2f);
    const float ReceiverFront = 0.245f, TubeY = Bore - 0.0105f - 0.012f;

    static readonly Dictionary<string, Material> mats = new Dictionary<string, Material>();

    static Material M(string key, Color c, float smooth, float metal)
    {
        if (mats.TryGetValue(key, out var m) && m != null) return m;
        // a material the build has (Shader.Find only finds shaders something references): the astronaut's, else Standard
        var template = ActorItem.PuppetTemplate;
        if (template == null) { var a = Object.FindObjectOfType<AstronautController>(); if (a != null) template = a.suitLight; }
        m = template != null ? new Material(template) : new Material(Shader.Find("Standard"));
        m.name = "Mossberg " + key;
        m.color = c; m.SetFloat("_Glossiness", smooth); m.SetFloat("_Metallic", metal);
        m.mainTexture = null;
        return mats[key] = m;
    }

    static GameObject Part(Transform parent, string name, Vector3 pos, Vector3 size, Material m, PrimitiveType type = PrimitiveType.Cube, Vector3? euler = null)
    {
        var g = GameObject.CreatePrimitive(type);
        g.name = name;
        Object.Destroy(g.GetComponent<Collider>());
        g.transform.SetParent(parent, false);
        g.transform.localPosition = pos;
        g.transform.localScale = size;
        if (euler.HasValue) g.transform.localRotation = Quaternion.Euler(euler.Value);
        g.GetComponent<Renderer>().sharedMaterial = m;
        return g;
    }

    // a cylinder along z from z0 to z1 (Unity's cylinder is 2 m tall along y)
    static GameObject Tube(Transform parent, string name, float y, float z0, float z1, float d, Material m, float x = 0)
        => Part(parent, name, new Vector3(x, y, (z0 + z1) / 2), new Vector3(d, (z1 - z0) / 2, d), m, PrimitiveType.Cylinder, new Vector3(90, 0, 0));

    public static GameObject Build(Transform parent)
    {
        var g = new GameObject("Mossberg 500");
        if (parent != null) g.transform.SetParent(parent, false);
        var t = g.transform;
        var black = M("synthetic", new Color(0.055f, 0.055f, 0.06f), 0.22f, 0f);
        var anod = M("receiver", new Color(0.075f, 0.075f, 0.08f), 0.42f, 0.35f);
        var blued = M("barrel", new Color(0.11f, 0.115f, 0.125f), 0.6f, 0.85f);
        var steel = M("steel", new Color(0.45f, 0.46f, 0.48f), 0.55f, 0.9f);
        var pad = M("pad", new Color(0.03f, 0.03f, 0.03f), 0.1f, 0f);
        var brass = M("bead", new Color(0.85f, 0.7f, 0.35f), 0.75f, 1f);
        var hole = M("port", new Color(0.01f, 0.01f, 0.012f), 0.05f, 0f);

        // receiver (aluminium, black anodised): flat top, the trigger group under it, the ejection port on the right
        // rounded over the top and sloped down to the tang at its back (a slab of the full width there filled the view along the
        // sights): three layers, each narrower and set further forward
        Part(t, "Receiver", new Vector3(0, Bore - 0.0115f, 0.135f), new Vector3(0.030f, 0.031f, 0.22f), anod);
        for (int i = 0; i < 3; i++)
        {
            float w = new[] { 0.028f, 0.021f, 0.011f }[i], y0 = Bore + new[] { 0.004f, 0.011f, 0.0162f }[i], y1 = Bore + new[] { 0.011f, 0.0162f, 0.0192f }[i], z = new[] { 0.026f, 0.042f, 0.058f }[i];
            var layer = new GameObject("Receiver top " + i);
            layer.transform.SetParent(t, false);
            layer.AddComponent<MeshFilter>().sharedMesh = TopMesh(i, new[] { new Vector2(z, y0), new Vector2(z + 0.016f, y1), new Vector2(0.243f, y1), new Vector2(0.245f, y0) }, new Vector2(0.14f, (y0 + y1) / 2), w);
            layer.AddComponent<MeshRenderer>().sharedMaterial = anod;
        }
        Part(t, "Trigger housing", new Vector3(0, 0.008f, 0.07f), new Vector3(0.026f, 0.026f, 0.075f), black);
        Part(t, "Ejection port", new Vector3(0.0151f, Bore + 0.004f, 0.15f), new Vector3(0.002f, 0.02f, 0.065f), hole);
        Part(t, "Loading port", new Vector3(0, 0.0175f, 0.2f), new Vector3(0.022f, 0.002f, 0.07f), hole);
        // below the line of sight (it hid the bead when it stood above it)
        Part(t, "Tang safety", new Vector3(0, Bore + 0.017f, 0.052f), new Vector3(0.011f, 0.004f, 0.016f), black);
        Part(t, "Safety dot", new Vector3(0, Bore + 0.0192f, 0.056f), new Vector3(0.004f, 0.001f, 0.004f), M("red", new Color(0.8f, 0.1f, 0.08f), 0.4f, 0f));
        // trigger guard (a loop) and trigger
        Part(t, "Guard bottom", new Vector3(0, -0.021f, 0.068f), new Vector3(0.009f, 0.005f, 0.064f), black);
        Part(t, "Guard front", new Vector3(0, -0.009f, 0.098f), new Vector3(0.009f, 0.024f, 0.005f), black);
        Part(t, "Trigger", new Vector3(0, -0.006f, 0.072f), new Vector3(0.005f, 0.02f, 0.006f), steel, PrimitiveType.Cube, new Vector3(-12, 0, 0));
        Part(t, "Action release", new Vector3(-0.0145f, -0.004f, 0.09f), new Vector3(0.003f, 0.012f, 0.012f), steel);

        // barrel (blued), its lug on the receiver, the ring that clamps it to the magazine cap, the bead
        Tube(t, "Barrel", Bore, ReceiverFront, MuzzleZ, 0.021f, blued);
        Part(t, "Barrel extension", new Vector3(0, Bore - 0.003f, ReceiverFront + 0.012f), new Vector3(0.026f, 0.036f, 0.024f), blued);
        Tube(t, "Magazine tube", TubeY, ReceiverFront, 0.655f, 0.024f, blued);
        Part(t, "Barrel ring", new Vector3(0, (Bore + TubeY) / 2, 0.648f), new Vector3(0.024f, 0.05f, 0.016f), blued);
        Tube(t, "Magazine cap", TubeY, 0.655f, 0.69f, 0.028f, blued);
        Part(t, "Bead post", new Vector3(0, Bore + 0.012f, BeadZ), new Vector3(0.003f, 0.004f, 0.004f), blued);
        Part(t, "Front bead", new Vector3(0, SightLine - 0.0025f, BeadZ), Vector3.one * 0.005f, brass, PrimitiveType.Sphere);
        // the sling stud on the cap
        Part(t, "Sling stud", new Vector3(0, TubeY - 0.016f, 0.672f), new Vector3(0.006f, 0.008f, 0.006f), steel);

        // the slide: ribbed forend round the tube, twin action bars back into the receiver, the bolt seen in the port
        var slide = new GameObject("Slide").transform;
        slide.SetParent(t, false);
        Part(slide, "Forend", new Vector3(0, TubeY - 0.002f, 0.43f), new Vector3(0.044f, 0.046f, 0.19f), black);
        for (int i = 0; i < 8; i++)
            Part(slide, "Forend rib", new Vector3(0, TubeY - 0.002f, 0.355f + i * 0.0215f), new Vector3(0.048f, 0.05f, 0.008f), black);
        foreach (float x in new[] { -1f, 1f })
            Part(slide, "Action bar", new Vector3(x * 0.0125f, TubeY + 0.006f, 0.29f), new Vector3(0.003f, 0.006f, 0.1f), steel);
        Part(slide, "Bolt", new Vector3(0.0142f, Bore + 0.004f, 0.15f), new Vector3(0.002f, 0.014f, 0.05f), steel);
        var hand = new GameObject("Forend").transform;     // where the left hand holds
        hand.SetParent(slide, false);
        hand.localPosition = new Vector3(0, TubeY, 0.44f);

        // stock (synthetic): an extruded side profile, comb and heel dropped under the line of sight, a rubber pad
        var stock = new GameObject("Stock");
        stock.transform.SetParent(t, false);
        stock.AddComponent<MeshFilter>().sharedMesh = StockMesh();
        stock.AddComponent<MeshRenderer>().sharedMaterial = black;
        Part(t, "Recoil pad", new Vector3(0, -0.06f, -0.2935f), new Vector3(0.04f, 0.136f, 0.02f), pad, PrimitiveType.Cube, new Vector3(-6.5f, 0, 0));

        var muzzle = new GameObject("Muzzle").transform;
        muzzle.SetParent(t, false);
        muzzle.localPosition = new Vector3(0, Bore, MuzzleZ);
        foreach (var r in g.GetComponentsInChildren<Renderer>()) r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.On;
        return g;
    }

    static readonly Mesh[] topMesh = new Mesh[3];
    static Mesh TopMesh(int i, Vector2[] poly, Vector2 centre, float width) => topMesh[i] != null ? topMesh[i] : topMesh[i] = Extrude(poly, centre, width, width);

    static Mesh stockMesh;

    // Side profile (z, y) from the receiver's back round the butt: the wrist dips below the comb's nose, the comb 38 mm and the heel 64 mm under the line of sight,
    // the butt 356 mm behind the trigger (z 0.072), a straight bottom line from the toe up to the wrist.
    static Mesh StockMesh()
    {
        if (stockMesh != null) return stockMesh;
        var poly = new[]
        {
            new Vector2(0.025f, 0.046f), new Vector2(0.004f, 0.036f), new Vector2(-0.03f, 0.022f), new Vector2(-0.075f, SightLine - 0.038f),
            new Vector2(-0.272f, SightLine - 0.064f), new Vector2(-0.284f, -0.128f), new Vector2(-0.215f, -0.112f),
            new Vector2(-0.03f, -0.018f), new Vector2(0.02f, -0.006f), new Vector2(0.025f, 0.0f),
        };
        stockMesh = Extrude(poly, new Vector2(-0.12f, -0.02f), 0.038f, 0.03f);
        stockMesh.name = "Mossberg stock";
        return stockMesh;
    }

    /// <summary>A prism: the polygon (z, y) as both faces (x = ±width/2, narrowing to ±wrist/2 at the front) and its edges as
    /// flat sides. The polygon must be star-shaped round <paramref name="centre"/> (the faces are fans from it).</summary>
    internal static Mesh Extrude(Vector2[] poly, Vector2 centre, float width, float wrist)
    {
        var v = new List<Vector3>(); var n = new List<Vector3>(); var tri = new List<int>();
        float zMin = float.MaxValue, zMax = float.MinValue;
        foreach (var p in poly) { zMin = Mathf.Min(zMin, p.x); zMax = Mathf.Max(zMax, p.x); }
        float Half(float z) => Mathf.Lerp(width, wrist, Mathf.InverseLerp(zMin + 0.12f, zMax, z)) / 2;
        foreach (float s in new[] { -1f, 1f })
        {
            int c0 = v.Count;
            v.Add(new Vector3(s * Half(centre.x), centre.y, centre.x)); n.Add(new Vector3(s, 0, 0));
            foreach (var p in poly) { v.Add(new Vector3(s * Half(p.x), p.y, p.x)); n.Add(new Vector3(s, 0, 0)); }
            for (int i = 0; i < poly.Length; i++)
            {
                int a = c0 + 1 + i, b = c0 + 1 + (i + 1) % poly.Length;
                // the outline runs anticlockwise seen from +x: reversed there (Unity's front faces are clockwise)
                if (s > 0) { tri.Add(c0); tri.Add(b); tri.Add(a); } else { tri.Add(c0); tri.Add(a); tri.Add(b); }
            }
        }
        for (int i = 0; i < poly.Length; i++)
        {
            var p0 = poly[i]; var p1 = poly[(i + 1) % poly.Length];
            Vector3 a0 = new Vector3(-Half(p0.x), p0.y, p0.x), a1 = new Vector3(-Half(p1.x), p1.y, p1.x);
            Vector3 b0 = new Vector3(Half(p0.x), p0.y, p0.x), b1 = new Vector3(Half(p1.x), p1.y, p1.x);
            var e = new Vector3(0, p1.y - p0.y, p1.x - p0.x);
            var nn = new Vector3(0, -e.z, e.y).normalized;              // outward for this winding (checked below)
            var mid = new Vector3(0, (p0.y + p1.y) / 2 - centre.y, (p0.x + p1.x) / 2 - centre.x);
            if (Vector3.Dot(nn, mid) < 0) nn = -nn;
            int k = v.Count;
            v.Add(a0); v.Add(a1); v.Add(b1); v.Add(b0);
            for (int j = 0; j < 4; j++) n.Add(nn);
            // wind so the face points along nn
            var fn = Vector3.Cross(a1 - a0, b0 - a0);
            if (Vector3.Dot(fn, nn) > 0) { tri.Add(k); tri.Add(k + 1); tri.Add(k + 3); tri.Add(k + 1); tri.Add(k + 2); tri.Add(k + 3); }
            else { tri.Add(k); tri.Add(k + 3); tri.Add(k + 1); tri.Add(k + 1); tri.Add(k + 3); tri.Add(k + 2); }
        }
        var mesh = new Mesh();
        mesh.SetVertices(v); mesh.SetNormals(n); mesh.SetTriangles(tri, 0);
        mesh.RecalculateBounds();
        return mesh;
    }
}
