using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The key for the lander's tubular pin tumbler locks (URC 2027 1.d.ii: "Remove a key from a panel mounted tubular pin tumbler
/// lock and insert into a different lock and turn the key. ArUco fiducial markers 1 x 1 cm will be placed on the key ...").
/// A standard 7-pin tubular key: barrel 0.375 in (9.53 mm) OD / 0.312 in (7.93 mm) ID (the "standard" size), with the alignment
/// nib on the barrel and a flat bow; ArUco 4x4_50 tag <see cref="tagFront"/> on one face of the bow and <see cref="tagBack"/> on the
/// other, as in the rules' figure (decoded: ids 5 and 6, image top toward the nib). Built in code at run time.
/// Local frame: +z = the insertion axis (the barrel's tip is the origin, the bow is at -z), +y = the nib side, +x = the face with
/// <see cref="tagFront"/>. Mass from the shape (nickel-plated brass). Inside a <see cref="TubularLock"/> the lock holds it on a joint.
/// LMB pushes it in (along its axis), Shift+LMB pulls it out, the mouse wheel turns it (<see cref="PropPoke"/>).
/// Details and sources: claude/props.md.
/// </summary>
public class TubularKey : MonoBehaviour, IPressable, ITurnable
{
    public static readonly List<TubularKey> All = new List<TubularKey>();

    [Header("Barrel (standard 7-pin tubular key)")]
    public float barrelOD = 9.53f, barrelID = 7.93f;
    [Tooltip("Barrel length from the tip to the collar (mm). Estimate from the rules' figure.")]
    public float barrelLength = 13f;
    public float collarOD = 11.5f, collarLength = 3f;
    [Tooltip("Alignment nib on the barrel at +y (mm): width, radial height, from / to (distance back from the tip).")]
    public float nibWidth = 1.5f, nibHeight = 1.2f, nibFrom = 0.8f, nibTo = 3.0f;
    [Header("Bow (estimates from the rules' figure)")]
    public float neckLength = 5f, neckWidth = 14f;
    public float bowLength = 20f, bowWidth = 20f, bowThickness = 2f;
    [Header("Tags (ArUco 4x4_50)")]
    public int tagFront = 5, tagBack = 6;
    [Tooltip("Printed square including the white border (m): \"1 x 1 cm\".")]
    public float tagSize = 0.01f;
    [Header("Material")]
    public float density = 8500f;   // brass
    public Material metalMaterial, paperMaterial;
    public Color metalColor = new Color(0.86f, 0.86f, 0.84f);

    public Rigidbody Body { get; private set; }
    public float Mass => Body != null ? Body.mass : 0;
    /// <summary>The lock it's in, or null.</summary>
    public TubularLock InLock { get; internal set; }
    public Collider[] Colliders { get; private set; }
    public string PressName => name;
    public string TurnName => name;
    /// <summary>Fingers on a key: ~0.2 N m turns a cam lock with margin.</summary>
    public float HandTorque => 0.2f;

    float pushN, turnNm;
    bool pushing, turning;
    /// <summary>The hand's push along the axis now (N, + = in), for the lock's friction.</summary>
    public float HandForce => pushing ? pushN : 0;
    /// <summary>The hand's torque now (N m, + = clockwise seen from the bow).</summary>
    public float HandTorqueSigned => turning ? turnNm : 0;

    void OnEnable() { if (!All.Contains(this)) All.Add(this); }
    void OnDisable() => All.Remove(this);

    void Awake() => Build();
    void Start() { SoilProp.Add(Body); ImpactSound.Add(Body, SimFlake.Audio.Things.Key); }

    void Build()
    {
        if (Body != null) return;
        var old = transform.Find("Generated (TubularKey)");
        if (old != null) Destroy(old.gameObject);
        var root = new GameObject("Generated (TubularKey)").transform;
        root.SetParent(transform, false);
        var metal = metalMaterial != null ? new Material(metalMaterial) : new Material(Shader.Find("Standard"));
        // brushed nickel plate: a polished 0.85 metal reflected the dark panel and read black in camera images
        metal.color = metalColor; metal.SetFloat("_Metallic", 0.6f); metal.SetFloat("_Glossiness", 0.5f);

        float mm = 0.001f;
        float rO = barrelOD * 0.5f * mm, rI = barrelID * 0.5f * mm, rC = collarOD * 0.5f * mm;
        float zBarrel = -barrelLength * mm, zCollar = zBarrel - collarLength * mm, zNeck = zCollar - neckLength * mm, zBow = zNeck - bowLength * mm;
        var mass = new PropGeometry.MassProps();

        // barrel: a tube (outer solid minus the bore), collar, nib, neck, bow
        var outer = Cylinder(rO, 0, zBarrel, 24); var inner = Cylinder(rI, 0.0005f, zBarrel - 0.0005f, 24);
        Part(root, "barrel", Tube(rO, rI, 0, zBarrel, 24), metal);
        mass.Add(outer, density); mass.Add(inner, -density);
        var collar = Cylinder(rC, zBarrel, zCollar, 24);
        Part(root, "collar", collar, metal); mass.Add(collar, density);
        var nib = KeyboardMeshes.Box(new Vector3(nibWidth * mm, nibHeight * mm, (nibTo - nibFrom) * mm));
        var nibAt = Matrix4x4.Translate(new Vector3(0, rO + nibHeight * 0.5f * mm - 0.0002f, -(nibFrom + nibTo) * 0.5f * mm));
        Part(root, "nib", nib, metal, nibAt); mass.Add(nib.vertices, nib.triangles, density, nibAt);
        var neck = KeyboardMeshes.Box(new Vector3(bowThickness * mm, neckWidth * mm, (zCollar - zNeck) + 0.0004f));
        var neckAt = Matrix4x4.Translate(new Vector3(0, 0, (zCollar + zNeck) * 0.5f));
        Part(root, "neck", neck, metal, neckAt); mass.Add(neck.vertices, neck.triangles, density, neckAt);
        var bow = BowMesh(bowThickness * mm, bowWidth * mm, bowLength * mm, 2.5f * mm);
        var bowAt = Matrix4x4.Translate(new Vector3(0, 0, (zNeck + zBow) * 0.5f));
        Part(root, "bow", bow, metal, bowAt); mass.Add(bow.vertices, bow.triangles, density, bowAt);

        // the tags on both faces of the bow, image top toward the nib (+y)
        Tag(root, tagFront, new Vector3(bowThickness * 0.5f * mm, 0, (zNeck + zBow) * 0.5f), Quaternion.LookRotation(Vector3.up, Vector3.right));
        Tag(root, tagBack, new Vector3(-bowThickness * 0.5f * mm, 0, (zNeck + zBow) * 0.5f), Quaternion.LookRotation(Vector3.up, Vector3.left));

        // contact: the barrel + collar as two small hulls (16 points each, see RockPickHammer: big hulls stall), neck and bow boxes
        var pm = new PhysicMaterial("Key brass") { staticFriction = 0.45f, dynamicFriction = 0.38f, bounciness = 0.15f, frictionCombine = PhysicMaterialCombine.Average };
        var cols = new List<Collider>();
        cols.Add(Hull(root, "barrel hull", Cylinder(rO, 0, zBarrel, 8), pm));
        cols.Add(Hull(root, "collar hull", Cylinder(rC, zBarrel, zCollar, 8), pm));
        cols.Add(BoxCol(root, "neck box", new Vector3(0, 0, (zCollar + zNeck) * 0.5f), new Vector3(bowThickness * mm, neckWidth * mm, zCollar - zNeck), pm));
        cols.Add(BoxCol(root, "bow box", new Vector3(0, 0, (zNeck + zBow) * 0.5f), new Vector3(bowThickness * mm, bowWidth * mm, bowLength * mm), pm));
        Colliders = cols.ToArray();

        Body = gameObject.GetComponent<Rigidbody>() ?? gameObject.AddComponent<Rigidbody>();
        Body.collisionDetectionMode = CollisionDetectionMode.ContinuousSpeculative;
        Body.interpolation = RigidbodyInterpolation.Interpolate;
        Body.maxDepenetrationVelocity = 0.2f;
        Body.solverIterations = 16; Body.solverVelocityIterations = 4;
        Body.maxAngularVelocity = 100f;
        mass.Apply(Body);
    }

    static Mesh Cylinder(float r, float z0, float z1, int seg)
    {
        var s = new[]
        {
            new PropGeometry.Section(new Vector3(0, 0, z0), Vector3.right, r, Vector3.up, r, 2),
            new PropGeometry.Section(new Vector3(0, 0, z1), Vector3.right, r, Vector3.up, r, 2),
        };
        return PropGeometry.Loft(s, seg, "cylinder");
    }

    /// <summary>Render mesh of a tube (outer and inner walls, annular ends).</summary>
    static Mesh Tube(float rO, float rI, float z0, float z1, int seg)
    {
        var v = new List<Vector3>(); var n = new List<Vector3>(); var t = new List<int>();
        void Wall(float r, bool outward)
        {
            int b = v.Count;
            for (int k = 0; k <= seg; k++)
            {
                float a = 2 * Mathf.PI * k / seg; var d = new Vector3(Mathf.Cos(a), Mathf.Sin(a), 0);
                v.Add(d * r + Vector3.forward * z0); v.Add(d * r + Vector3.forward * z1);
                n.Add(outward ? d : -d); n.Add(outward ? d : -d);
            }
            for (int k = 0; k < seg; k++)
            {
                int i = b + 2 * k;
                if (outward) t.AddRange(new[] { i, i + 2, i + 1, i + 1, i + 2, i + 3 });
                else t.AddRange(new[] { i, i + 1, i + 2, i + 1, i + 3, i + 2 });
            }
        }
        void Ring(float z, bool facePlus)
        {
            int b = v.Count;
            for (int k = 0; k <= seg; k++)
            {
                float a = 2 * Mathf.PI * k / seg; var d = new Vector3(Mathf.Cos(a), Mathf.Sin(a), 0);
                v.Add(d * rO + Vector3.forward * z); v.Add(d * rI + Vector3.forward * z);
                n.Add(facePlus ? Vector3.forward : Vector3.back); n.Add(facePlus ? Vector3.forward : Vector3.back);
            }
            for (int k = 0; k < seg; k++)
            {
                int i = b + 2 * k;
                if (facePlus) t.AddRange(new[] { i, i + 1, i + 2, i + 1, i + 3, i + 2 });
                else t.AddRange(new[] { i, i + 2, i + 1, i + 1, i + 2, i + 3 });
            }
        }
        Wall(rO, true); Wall(rI, false); Ring(z0, z0 > z1); Ring(z1, z1 > z0);
        var m = new Mesh { name = "tube" };
        m.SetVertices(v); m.SetNormals(n); m.SetTriangles(t, 0); m.RecalculateBounds();
        // winding check: an outward wall triangle's normal must agree with its vertex normal
        Vector3 tri = Vector3.Cross(v[t[1]] - v[t[0]], v[t[2]] - v[t[0]]);
        if (Vector3.Dot(tri, n[t[0]]) < 0) { for (int i = 0; i < t.Count; i += 3) { int x = t[i + 1]; t[i + 1] = t[i + 2]; t[i + 2] = x; } m.SetTriangles(t, 0); }
        return m;
    }

    /// <summary>The bow: a plate (thickness along x) with rounded corners in the y-z plane.</summary>
    static Mesh BowMesh(float th, float w, float l, float r)
    {
        var outline = KeyboardMeshes.RoundedRect(l * 0.5f, w * 0.5f, r, 4);   // (x, z) in that helper = (z, y) here
        // extrude the outline along x
        var v = new List<Vector3>(); var t = new List<int>();
        int N = outline.Count;
        foreach (float x in new[] { -th * 0.5f, th * 0.5f })
            foreach (var p in outline) v.Add(new Vector3(x, p.y, p.x));
        for (int k = 0; k < N; k++)
        {
            int a = k, b = (k + 1) % N, c = a + N, d = b + N;
            t.AddRange(new[] { a, b, c, b, d, c });
        }
        for (int k = 1; k < N - 1; k++) { t.AddRange(new[] { 0, k + 1, k }); t.AddRange(new[] { N, N + k, N + k + 1 }); }
        var m = new Mesh { name = "bow" };
        m.SetVertices(v); m.SetTriangles(t, 0);
        if (PropGeometry.Volume(m) < 0) { for (int i = 0; i < t.Count; i += 3) { int x = t[i + 1]; t[i + 1] = t[i + 2]; t[i + 2] = x; } m.SetTriangles(t, 0); }
        // flat shading: split vertices so the faces and the rim read as hard edges
        var fv = new List<Vector3>(); var ft = new List<int>();
        for (int i = 0; i < t.Count; i++) { fv.Add(v[t[i]]); ft.Add(i); }
        m.Clear(); m.SetVertices(fv); m.SetTriangles(ft, 0); m.RecalculateNormals(); m.RecalculateBounds();
        return m;
    }

    void Part(Transform root, string n, Mesh mesh, Material mat, Matrix4x4? at = null)
    {
        var go = new GameObject(n);
        go.transform.SetParent(root, false);
        if (at.HasValue) { go.transform.localPosition = at.Value.GetColumn(3); }
        if (mesh.normals == null || mesh.normals.Length == 0) mesh.RecalculateNormals();
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        go.AddComponent<MeshRenderer>().sharedMaterial = mat;
    }

    void Tag(Transform root, int id, Vector3 at, Quaternion rot)
    {
        var go = new GameObject($"ArUco {id}");
        go.SetActive(false);
        go.transform.SetParent(root, false);
        go.transform.localPosition = at; go.transform.localRotation = rot;
        var tag = go.AddComponent<ArucoTag>();
        tag.id = id; tag.size = tagSize; tag.template = paperMaterial;
        go.SetActive(true);
    }

    Collider Hull(Transform root, string n, Mesh mesh, PhysicMaterial pm)
    {
        var go = new GameObject(n);
        go.transform.SetParent(root, false);
        var c = go.AddComponent<MeshCollider>();
        c.sharedMesh = mesh; c.convex = true; c.sharedMaterial = pm;
        return c;
    }

    Collider BoxCol(Transform root, string n, Vector3 centre, Vector3 size, PhysicMaterial pm)
    {
        var go = new GameObject(n);
        go.transform.SetParent(root, false);
        var c = go.AddComponent<BoxCollider>();
        c.center = centre; c.size = size; c.sharedMaterial = pm;
        return c;
    }

    /// <summary>World position of the barrel's tip (the origin) and the insertion direction.</summary>
    public Vector3 Tip => transform.position;
    public Vector3 Axis => transform.forward;
    public Vector3 NibDir => transform.up;

    // ---- hand (PropPoke / tests) ------------------------------------------------------------------------------------------------
    /// <summary>Push along the key's axis (N): + = in (toward the tip), - = pull out. Every physics step.</summary>
    public void Press(float forceN, float fingerMassKg) { pushing = true; pushN = forceN; }
    public void ReleasePress() { pushing = false; pushN = 0; }
    /// <summary>Torque about the key's axis (N m), + = clockwise seen from the bow (looking along +z), the way a lock turns.</summary>
    public void Turn(float torqueNm) { turning = true; turnNm = torqueNm; }
    public void ReleaseTurn() { turning = false; turnNm = 0; }

    void FixedUpdate()
    {
        if (Body == null) return;
        if (pushing) Body.AddForce(Axis * pushN, ForceMode.Force);
        // clockwise looking along +z is a negative rotation about +z in Unity's left-handed frame
        if (turning) Body.AddTorque(-Axis * turnNm, ForceMode.Force);
    }
}
