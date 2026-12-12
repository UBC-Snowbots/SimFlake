using UnityEngine;

/// <summary>
/// Builds one rigid part of a prop from boxes, cylinders and prisms: what you see, its colliders and its mass (from each
/// piece's volume and density, <see cref="PropGeometry.MassProps"/>) together. Pieces are given in the frame of <see cref="Space"/>,
/// which at rest coincides with the prop's own frame whatever way the part's joint axis points.
/// </summary>
public sealed class PropPart
{
    public readonly GameObject Go;
    public readonly Transform Space;
    readonly PropGeometry.MassProps mass = new PropGeometry.MassProps();
    public PhysicMaterial Material;

    /// <summary>A new part under <paramref name="prop"/>: its origin at <paramref name="at"/> and its axes turned by
    /// <paramref name="rot"/>, both in the prop's frame.</summary>
    public PropPart(Transform prop, string name, Vector3 at, Quaternion rot, PhysicMaterial pm)
    {
        Go = new GameObject(name);
        Go.transform.SetParent(prop, false);
        Go.transform.localPosition = at; Go.transform.localRotation = rot;
        Space = new GameObject("pieces").transform;
        Space.SetParent(Go.transform, false);
        Space.localRotation = Quaternion.Inverse(rot);
        Space.localPosition = Quaternion.Inverse(rot) * -at;
        Material = pm;
    }

    /// <summary>The part is the prop itself (a free body): pieces go under <paramref name="prop"/>.</summary>
    public PropPart(Transform prop, PhysicMaterial pm)
    {
        Go = prop.gameObject;
        Space = new GameObject("pieces").transform;
        Space.SetParent(prop, false);
        Material = pm;
    }

    Transform Add(string n, Mesh m, Material mat, float density, Vector3 at, Quaternion rot)
    {
        var t = PropJoints.Piece(Space, n, m, mat, at, rot);
        if (density > 0) mass.Add(m.vertices, m.triangles, density, Go.transform.worldToLocalMatrix * t.localToWorldMatrix);
        return t;
    }

    public Transform Box(string n, Vector3 centre, Vector3 size, Material mat, float density, bool collide = true, Quaternion? rot = null)
    {
        var t = Add(n, KeyboardMeshes.Box(size), mat, density, centre, rot ?? Quaternion.identity);
        if (collide) { var c = t.gameObject.AddComponent<BoxCollider>(); c.center = Vector3.zero; c.size = size; c.sharedMaterial = Material; }
        return t;
    }

    /// <summary>A round bar from a to b. Its collider has flats (not ridges) across <paramref name="flat"/>, so flat pads hold it.</summary>
    public Transform Rod(string n, Vector3 a, Vector3 b, float radius, Material mat, float density, bool collide = true, Vector3 flat = default, float radiusB = -1)
    {
        Vector3 d = b - a;
        var rot = Quaternion.LookRotation(d, flat == default ? (Mathf.Abs(d.normalized.y) > 0.9f ? Vector3.forward : Vector3.up) : flat);
        var t = Add(n, Tube(radius, radiusB < 0 ? radius : radiusB, d.magnitude, 24, 0), mat, density, a, rot);
        if (collide)
        {
            float f = 1f / Mathf.Cos(Mathf.PI / 12);
            PropJoints.Hull(t, "hull", Tube(radius * f, (radiusB < 0 ? radius : radiusB) * f, d.magnitude, 12, 0.5f), Material);
        }
        return t;
    }

    static Mesh Tube(float r0, float r1, float len, int seg, float phase) => PropGeometry.Loft(new[]
    {
        new PropGeometry.Section(Vector3.zero, Vector3.right, r0, Vector3.up, r0, 2),
        new PropGeometry.Section(new Vector3(0, 0, len), Vector3.right, r1, Vector3.up, r1, 2),
    }, seg, "rod", phase);

    /// <summary>A block with one top edge bevelled (a lead-in): <paramref name="toward"/> = the side it slopes to (±x or ±z). One convex
    /// piece, bevel and all: with the bevel as a piece of its own, whatever slid down it caught on the seam below (the cache, the tube
    /// and the coupler all stopped dead there, 2026-12-12).</summary>
    public Transform Lead(string n, Vector3 min, Vector3 max, Vector3 toward, float bevel, Material mat, float density)
    {
        // the profile across the bevelled edge, u along 'toward', drawn out along the other level axis
        bool x = Mathf.Abs(toward.x) > 0.5f;
        float near = x ? (toward.x > 0 ? max.x : min.x) : (toward.z > 0 ? max.z : min.z), far = x ? (toward.x > 0 ? min.x : max.x) : (toward.z > 0 ? min.z : max.z);
        float back = near - (x ? toward.x : toward.z) * bevel;
        var prof = new[] { new Vector2(far, min.y), new Vector2(near, min.y), new Vector2(near, max.y - bevel), new Vector2(back, max.y), new Vector2(far, max.y) };
        Vector3 P(Vector2 q, float w) => x ? new Vector3(q.x, q.y, w) : new Vector3(w, q.y, q.x);
        float w0 = x ? min.z : min.x, w1 = x ? max.z : max.x;
        return Prism(n, System.Array.ConvertAll(prof, q => P(q, w0)), System.Array.ConvertAll(prof, q => P(q, w1)), mat, density);
    }

    /// <summary>A convex piece between two matching polygons (corner k of one joined to corner k of the other).</summary>
    public Transform Prism(string n, Vector3[] a, Vector3[] b, Material mat, float density)
    {
        var m = PrismMesh(n, a, b);
        var r = Add(n, m, mat, density, Vector3.zero, Quaternion.identity);
        var col = r.gameObject.AddComponent<MeshCollider>(); col.sharedMesh = m; col.convex = true; col.sharedMaterial = Material;
        return r;
    }

    /// <summary>The convex solid between two matching polygons, flat shaded.</summary>
    public static Mesh PrismMesh(string n, Vector3[] a, Vector3[] b)
    {
        int k = a.Length;
        var v = new System.Collections.Generic.List<Vector3>(); var t = new System.Collections.Generic.List<int>();
        Vector3 mid = Vector3.zero;
        for (int i = 0; i < k; i++) mid += (a[i] + b[i]) / (2 * k);
        void Face(params Vector3[] p)
        {
            Vector3 c = Vector3.zero, nrm = Vector3.zero;
            for (int i = 0; i < p.Length; i++) { c += p[i] / p.Length; nrm += Vector3.Cross(p[i] - p[0], p[(i + 1) % p.Length] - p[0]); }
            if (Vector3.Dot(nrm, c - mid) < 0) System.Array.Reverse(p);
            int s = v.Count;
            v.AddRange(p);
            for (int i = 1; i + 1 < p.Length; i++) t.AddRange(new[] { s, s + i, s + i + 1 });
        }
        Face((Vector3[])a.Clone()); Face((Vector3[])b.Clone());
        for (int i = 0; i < k; i++) Face(a[i], a[(i + 1) % k], b[(i + 1) % k], b[i]);
        var m = new Mesh { name = n };
        m.SetVertices(v); m.SetTriangles(t, 0); m.RecalculateNormals(); m.RecalculateBounds();
        return m;
    }

    /// <summary>Gives the part its Rigidbody with the pieces' mass (or <paramref name="total"/> kg, same distribution).</summary>
    public Rigidbody Finish(float total = 0)
    {
        var b = Go.GetComponent<Rigidbody>();
        if (b == null) b = Go.AddComponent<Rigidbody>();
        var mp = mass;
        if (total > 0) { mp = new PropGeometry.MassProps(); mp.Add(mass, total / Mathf.Max(mass.Mass, 1e-9f)); }
        mp.Apply(b);
        b.collisionDetectionMode = CollisionDetectionMode.ContinuousSpeculative;
        b.interpolation = RigidbodyInterpolation.Interpolate;
        b.solverIterations = 32; b.solverVelocityIterations = 4;
        b.maxAngularVelocity = 50f; b.maxDepenetrationVelocity = 3f;     // low values let squeezing fingers sink in
        b.drag = 0; b.angularDrag = 0.05f;
        return b;
    }

    public static PhysicMaterial Friction(string n, float s, float d) => new PhysicMaterial(n)
    { staticFriction = s, dynamicFriction = d, bounciness = 0, frictionCombine = PhysicMaterialCombine.Average, bounceCombine = PhysicMaterialCombine.Minimum };
}
