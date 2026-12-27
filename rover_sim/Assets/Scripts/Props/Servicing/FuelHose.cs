using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The fuel hose (URC 2027 1.d.ii, the PDF's link: DEWALT "Polyester Hose", kit DXWP69646: 1-1/2 in x 25 ft lay-flat discharge hose,
/// white woven polyester over PVC, black polypropylene cam-lock fittings). Empty, so it lies flat: a ~63 mm wide, ~4 mm thick band that
/// folds easily across its width and hardly at all edgewise. Mass: the kit's 4.2 lb less its fittings, ~0.165 kg/m.
/// A chain of flat links (<see cref="linkLength"/>) from the tank's outlet to a free <see cref="CamLock"/> coupler. Links bend freely
/// about their width, and only <see cref="edgewiseDeg"/> per link edgewise and in twist (estimates). Lying still the whole chain sleeps.
/// <see cref="path"/>: where it lies, in this object's frame, from the outlet to the coupler; longer or shorter than the hose is fine,
/// the hose is laid along it and the rest cut short or run straight on.
/// </summary>
public class FuelHose : MonoBehaviour
{
    public static readonly List<FuelHose> All = new List<FuelHose>();
    public Vector3[] path = { Vector3.zero, Vector3.forward };
    public float length = 7.62f, linkLength = 0.12f, massPerMetre = 0.165f;
    public float flatWidth = 0.063f, thickness = 0.004f;
    [Header("Bending (estimates)")]
    public float edgewiseDeg = 16f, twistDeg = 20f;
    [Tooltip("Damping of the fold, N m s/rad per joint.")] public float foldDamping = 0.002f;

    public Rigidbody Coupler { get; private set; }
    public readonly List<Rigidbody> Links = new List<Rigidbody>();
    public const float Solid = 0.008f;      // collider thickness: a 4 mm one slips through terrain

    Mesh mesh; Vector3[] verts; Vector3 lastSum;
    const int Round = 12, Sub = 4;          // skin: points round it, rings per link
    int Rings => (Links.Count + 1) * Sub + 1;

    void OnEnable() { if (!All.Contains(this)) All.Add(this); }
    void OnDisable() => All.Remove(this);

    void Start() { MechSound.Add(this); ImpactSound.Add(Coupler, SimFlake.Audio.Things.Coupler); }

    void Awake()
    {
        int n = Mathf.Max(2, Mathf.RoundToInt(length / linkLength));
        float L = length / n;
        var pm = PropPart.Friction("Hose (woven polyester)", 0.5f, 0.45f);
        // the line it lies on, every L along it
        var pts = Walk(n, L, out Vector3 endDir);

        var bodies = new List<(Rigidbody b, float ahead, float behind)>();
        for (int i = 0; i < n; i++)
        {
            var go = new GameObject("hose link " + i);
            go.transform.SetParent(transform, false);
            var c = go.AddComponent<BoxCollider>();
            c.size = new Vector3(flatWidth, Solid, L * 0.92f); c.sharedMaterial = pm; c.contactOffset = 0.003f;
            float m = massPerMetre * L;
            var b = PropJoints.Body(go, m, Vector3.zero, Vector3.Max(new Vector3(m * L * L / 12, m * (L * L + flatWidth * flatWidth) / 12, m * flatWidth * flatWidth / 12), Vector3.one * 1e-5f));
            b.solverIterations = 12; b.maxDepenetrationVelocity = 0.5f; b.maxAngularVelocity = 30f;
            b.drag = 0.2f; b.angularDrag = 1f; b.sleepThreshold = 0.002f;
            b.interpolation = RigidbodyInterpolation.Interpolate;
            Links.Add(b); bodies.Add((b, L / 2, L / 2));
        }
        var cg = new GameObject("cam-lock coupler (type C)");
        cg.transform.SetParent(transform, false);
        Coupler = CamLock.BuildCoupler(cg.transform);
        Coupler.sleepThreshold = 0.002f;
        const float Clamped = 0.015f;       // the last link ends this far up the shank
        bodies.Add((Coupler, 0, CamLock.CouplerLen - Clamped));

        // joints are made with the chain straight (their rest), then everything goes where it lies
        Rigidbody prev = null; float prevAhead = 0;
        for (int i = 0; i < bodies.Count; i++)
        {
            var (b, ahead, behind) = bodies[i];
            b.transform.localPosition = prev == null ? pts[0] + Vector3.forward * behind : prev.transform.localPosition + Vector3.forward * (prevAhead + behind);
            b.transform.localRotation = Quaternion.identity;
            if (prev != null) Join(b, prev, -behind, prevAhead, i == bodies.Count - 1);
            prev = b; prevAhead = ahead;
        }
        Vector3 at = pts[0];
        for (int i = 0; i < n; i++)
        {
            Vector3 d = (pts[i + 1] - pts[i]).normalized;
            Put(Links[i], (pts[i] + pts[i + 1]) / 2, d);
            at = pts[i + 1];
        }
        Put(Coupler, at + endDir * (CamLock.CouplerLen - Clamped) + Vector3.up * (CamLock.OuterR - Solid / 2 + 0.002f), endDir);
        // the first link is clamped on the tank's outlet
        var tank = Links[0].gameObject.AddComponent<ConfigurableJoint>();
        tank.xMotion = tank.yMotion = tank.zMotion = ConfigurableJointMotion.Locked;
        tank.angularXMotion = tank.angularYMotion = tank.angularZMotion = ConfigurableJointMotion.Locked;
        tank.anchor = new Vector3(0, 0, -L / 2);
        BuildMesh();
    }

    void Put(Rigidbody b, Vector3 local, Vector3 dir)
    {
        b.transform.localPosition = local; b.transform.localRotation = Quaternion.LookRotation(dir, Vector3.up);
        b.position = b.transform.position; b.rotation = b.transform.rotation;
    }

    void Join(Rigidbody b, Rigidbody to, float zHere, float zThere, bool clamped)
    {
        var j = b.gameObject.AddComponent<ConfigurableJoint>();
        j.autoConfigureConnectedAnchor = false;
        j.connectedBody = to;
        j.axis = Vector3.right; j.secondaryAxis = Vector3.up;       // x = folding about its width
        j.anchor = new Vector3(0, 0, zHere); j.connectedAnchor = new Vector3(0, 0, zThere);
        j.xMotion = j.yMotion = j.zMotion = ConfigurableJointMotion.Locked;
        j.angularXMotion = ConfigurableJointMotion.Free;
        j.angularYMotion = j.angularZMotion = ConfigurableJointMotion.Limited;
        j.angularYLimit = new SoftJointLimit { limit = clamped ? 25f : edgewiseDeg };
        j.angularZLimit = new SoftJointLimit { limit = twistDeg };
        j.rotationDriveMode = RotationDriveMode.XYAndZ;
        j.angularXDrive = new JointDrive { positionSpring = 0, positionDamper = foldDamping, maximumForce = 1f };
        j.angularYZDrive = new JointDrive { positionSpring = 0, positionDamper = foldDamping * 2, maximumForce = 1f };
        j.enablePreprocessing = false;
    }

    /// <summary>Points every L along the path, n + 1 of them, and the direction it ends in.</summary>
    Vector3[] Walk(int n, float L, out Vector3 endDir)
    {
        var r = new Vector3[n + 1];
        r[0] = path[0];
        int k = 1; Vector3 p = path[0], dir = (path[1] - path[0]).normalized;
        for (int i = 1; i <= n; i++)
        {
            float left = L;
            while (k < path.Length && Vector3.Distance(p, path[k]) <= left) { left -= Vector3.Distance(p, path[k]); p = path[k]; k++; }
            if (k < path.Length) dir = (path[k] - p).normalized;
            p += dir * left;
            r[i] = p;
        }
        endDir = (r[n] - r[n - 1]).normalized;
        return r;
    }

    // ---- what you see: one skin over the links, flat, round where it is clamped onto the fittings ------------------------
    void BuildMesh()
    {
        int rings = Rings;
        ringAt = new Vector3[Links.Count + 2]; ringRot = new Quaternion[Links.Count + 2]; ringHalf = new Vector2[Links.Count + 2];
        verts = new Vector3[rings * (Round + 1)];
        var uv = new Vector2[verts.Length]; var tris = new List<int>();
        for (int r = 0; r < rings; r++)
            for (int s = 0; s <= Round; s++)
            {
                uv[r * (Round + 1) + s] = new Vector2((float)s / Round * 12, r * 12f / Sub);
                if (r == rings - 1 || s == Round) continue;
                int a = r * (Round + 1) + s, b = a + 1, c = a + Round + 1, d = c + 1;
                tris.AddRange(new[] { a, c, b, b, c, d });
            }
        mesh = new Mesh { name = "hose" };
        mesh.MarkDynamic();
        mesh.vertices = verts; mesh.uv = uv; mesh.SetTriangles(tris, 0);
        var go = new GameObject("hose (white woven polyester)");
        go.transform.SetParent(transform, false);
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        var m = PropJoints.Mat(null, new Color(0.86f, 0.86f, 0.84f), 0, 0.12f);
        m.mainTexture = Weave();
        go.AddComponent<MeshRenderer>().sharedMaterial = m;
        LateUpdate();
    }

    static Texture2D Weave()
    {
        var t = new Texture2D(32, 32, TextureFormat.RGB24, true) { wrapMode = TextureWrapMode.Repeat, name = "weave" };
        for (int y = 0; y < 32; y++)
            for (int x = 0; x < 32; x++)
            {
                bool over = ((x / 4) + (y / 4)) % 2 == 0;
                float u = (over ? x : y) % 4 / 3f, v = 0.80f + 0.20f * Mathf.Sin(Mathf.PI * u);
                t.SetPixel(x, y, new Color(v, v, v));
            }
        t.Apply();
        return t;
    }

    Vector3[] ringAt; Quaternion[] ringRot; Vector2[] ringHalf;

    void LateUpdate()
    {
        if (mesh == null) return;
        Vector3 sum = Coupler.transform.position;
        foreach (var l in Links) sum += l.transform.position;
        // (the first seconds always: the soil's surface is made after the hose)
        if ((sum - lastSum).sqrMagnitude < 1e-10f && Time.timeSinceLevelLoad > 3f) return;
        lastSum = sum;
        int n = Links.Count;
        float half = Vector3.Distance(Links[0].transform.position, Links[1].transform.position) / 2;
        for (int r = 0; r < n + 2; r++)
        {
            Transform a = Links[Mathf.Clamp(r - 1, 0, n - 1)].transform, b = r < n ? Links[r].transform : r == n ? a : Coupler.transform;
            ringAt[r] = r == 0 ? b.position - b.forward * half : r == n + 1 ? b.TransformPoint(0, 0, -CamLock.CouplerLen + 0.032f)
                      : r == n ? Coupler.transform.TransformPoint(0, 0, -CamLock.CouplerLen) : (a.position + a.forward * half + b.position - b.forward * half) / 2;
            ringRot[r] = r == n || r == n + 1 ? Coupler.transform.rotation : Quaternion.Slerp(a.rotation, b.rotation, 0.5f);
            // flat in the open, round on the fittings
            float round = r >= n || r == 0 ? 1 : r == n - 1 || r == 1 ? 0.45f : 0;
            ringHalf[r] = new Vector2(Mathf.Lerp(flatWidth / 2, CamLock.ShankR + 0.0035f, round), Mathf.Lerp(thickness / 2, CamLock.ShankR + 0.0035f, round));
        }
        // the links lie on the ground's collider; deformable soil is drawn with small bumps over it that would hide a 4 mm hose, so
        // the skin is laid over the surface you see
        var soil = SoilWorld.Instance;
        bool drape = soil != null && soil.Active;
        for (int r = 0; r < Rings; r++)
        {
            int k = Mathf.Min(r / Sub, n); float u = (float)(r - k * Sub) / Sub;
            Vector3 p0 = ringAt[Mathf.Max(k - 1, 0)], p1 = ringAt[k], p2 = ringAt[k + 1], p3 = ringAt[Mathf.Min(k + 2, n + 1)];
            Vector3 c = 0.5f * (2 * p1 + (p2 - p0) * u + (2 * p0 - 5 * p1 + 4 * p2 - p3) * (u * u) + (3 * p1 - p0 - 3 * p2 + p3) * (u * u * u));
            Quaternion q = Quaternion.Slerp(ringRot[k], ringRot[k + 1], u);
            Vector2 wh = Vector2.Lerp(ringHalf[k], ringHalf[k + 1], u);
            float up = 0;
            if (drape)
                for (int e = -1; e <= 1; e++)
                {
                    Vector3 x = c + q * new Vector3(e * wh.x, 0, 0);
                    float s = soil.SurfaceHeight(x);
                    if (x.y - s < 0.03f) up = Mathf.Max(up, s + wh.y + 0.002f - x.y);      // only where it lies on the ground
                }
            if (up < 0.1f) c.y += up;
            for (int s = 0; s <= Round; s++)
            {
                float t = s * 2 * Mathf.PI / Round;
                verts[r * (Round + 1) + s] = transform.InverseTransformPoint(c + q * new Vector3(Mathf.Cos(t) * wh.x, Mathf.Sin(t) * wh.y, 0));
            }
        }
        mesh.vertices = verts; mesh.RecalculateNormals(); mesh.RecalculateBounds();
    }
}
