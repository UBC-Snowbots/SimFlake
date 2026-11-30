using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Procedural meshes for keyboards (metres; +y up out of the plate, +z toward the back, +x right).
///   - <see cref="Keycap"/>: OEM-style sculpted keycap: rounded-rect skirt, tilted and dished top, soft top edge.
///   - <see cref="SwitchHousing"/>: the part of an MX-style switch that stands above the plate (floating-key boards show it).
///   - <see cref="Case"/>: the wedge-shaped case with a metal top plate and a chamfered edge.
/// Profile numbers are estimates of OEM profile (the K552's keycaps): heights and top angles per row.
/// </summary>
public static class KeyboardMeshes
{
    /// <summary>OEM row profile: keycap height at the centre of the top (mm) and top tilt (deg, + = faces the typist).</summary>
    public static readonly (float height, float tilt)[] Rows = { (11.6f, 8f), (11.3f, 8f), (9.9f, 4f), (9.3f, 0f), (9.6f, -5f), (9.6f, -5f) };
    public const float GapMm = 0.85f;          // between neighbouring keycap skirts
    public const float SideInsetMm = 2.95f;    // skirt to top, each side
    public const float FrontInsetMm = 2.3f, BackInsetMm = 1.5f;

    public static Vector2 BottomSizeMm(float widthU) => new Vector2(widthU * 19.05f - GapMm, 19.05f - GapMm);
    public static Vector2 TopSizeMm(float widthU)
    {
        var b = BottomSizeMm(widthU);
        return new Vector2(b.x - 2 * SideInsetMm, b.y - FrontInsetMm - BackInsetMm);
    }
    /// <summary>Offset (mm, +z = back) of the top's centre from the skirt's centre.</summary>
    public static float TopOffsetZMm => (FrontInsetMm - BackInsetMm) * 0.5f;

    // ---------------------------------------------------------------------------------------------------------------
    class Builder
    {
        public readonly List<Vector3> v = new List<Vector3>();
        public readonly List<Vector2> uv = new List<Vector2>();
        public readonly List<int>[] tris;
        public Builder(int submeshes = 1) { tris = new List<int>[submeshes]; for (int i = 0; i < submeshes; i++) tris[i] = new List<int>(); }
        public int Add(Vector3 p, Vector2 t = default) { v.Add(p); uv.Add(t); return v.Count - 1; }
        /// <summary>Triangle facing <paramref name="outward"/> (winding fixed up to match).</summary>
        public void Tri(int a, int b, int c, Vector3 outward, int sub = 0)
        {
            var n = Vector3.Cross(v[b] - v[a], v[c] - v[a]);
            if (Vector3.Dot(n, outward) < 0) { var t = b; b = c; c = t; }
            tris[sub].Add(a); tris[sub].Add(b); tris[sub].Add(c);
        }
        public void Quad(int a, int b, int c, int d, Vector3 outward, int sub = 0) { Tri(a, b, c, outward, sub); Tri(a, c, d, outward, sub); }
        public Mesh Make(string name, bool recalcNormals = true)
        {
            var m = new Mesh { name = name };
            if (v.Count > 65000) m.indexFormat = UnityEngine.Rendering.IndexFormat.UInt32;
            m.SetVertices(v); m.SetUVs(0, uv);
            m.subMeshCount = tris.Length;
            for (int i = 0; i < tris.Length; i++) m.SetTriangles(tris[i], i);
            if (recalcNormals) m.RecalculateNormals();
            m.RecalculateBounds();
            return m;
        }
    }

    /// <summary>Points of a rounded rectangle (half sizes, corner radius), counter-clockwise seen from +y, same count for any size.</summary>
    public static List<Vector2> RoundedRect(float hx, float hz, float r, int seg = 4)
    {
        r = Mathf.Min(r, Mathf.Min(hx, hz) * 0.99f);
        var pts = new List<Vector2>();
        Vector2[] centres = { new Vector2(hx - r, hz - r), new Vector2(-hx + r, hz - r), new Vector2(-hx + r, -hz + r), new Vector2(hx - r, -hz + r) };
        for (int c = 0; c < 4; c++)
            for (int i = 0; i <= seg; i++)
            {
                float a = (c * 90f + 90f * i / seg) * Mathf.Deg2Rad;
                pts.Add(centres[c] + new Vector2(Mathf.Cos(a), Mathf.Sin(a)) * r);
            }
        return pts;
    }

    /// <summary>
    /// Keycap: origin at the centre of the skirt's bottom edge. <paramref name="topUv"/> = the atlas cell for the top,
    /// <paramref name="plainUv"/> = a plain-plastic texel for the skirt. Two meshes: the render mesh and a few-point hull for
    /// a convex collider.
    /// </summary>
    public static (Mesh render, Mesh hull) Keycap(float widthU, int row, Rect topUv, Vector2 plainUv, bool convexTop = false)
    {
        var prof = Rows[Mathf.Clamp(row, 0, Rows.Length - 1)];
        var bs = BottomSizeMm(widthU) * 0.001f;
        var ts = TopSizeMm(widthU) * 0.001f;
        float topZ = TopOffsetZMm * 0.001f;
        float h = prof.height * 0.001f, tan = Mathf.Tan(prof.tilt * Mathf.Deg2Rad);
        float dish = convexTop ? -0.0003f : widthU <= 1.5f ? 0.00045f : widthU <= 2.75f ? 0.0003f : 0.00015f;
        float hxT = ts.x * 0.5f, hzT = ts.y * 0.5f;
        float TopY(float x, float z) => h + tan * (z - topZ) - dish * (1f - Mathf.Clamp01((x * x) / (hxT * hxT)));
        Vector2 TopUv(float x, float z) => new Vector2(topUv.x + (x / ts.x + 0.5f) * topUv.width, topUv.y + ((z - topZ) / ts.y + 0.5f) * topUv.height);

        const int seg = 4;
        var bottom = RoundedRect(bs.x * 0.5f, bs.y * 0.5f, 0.0009f, seg);
        var top = RoundedRect(hxT, hzT, 0.0019f, seg);
        int n = bottom.Count;
        // rings from the bottom edge to the top's centre: skirt (bottom, 55 %), the soft edge (a ring just outside and below the
        // top outline), then the top outline and concentric rings inward
        var rings = new List<Vector3[]>();
        var ringIsTop = new List<bool>();
        Vector3[] Ring(System.Func<int, Vector3> f) { var r = new Vector3[n]; for (int i = 0; i < n; i++) r[i] = f(i); return r; }
        Vector3 TopPoint(int i, float s, float grow, float drop)
        {
            var p = top[i] * s;
            if (grow != 0) p += top[i].normalized * grow;
            return new Vector3(p.x, TopY(p.x, p.y + topZ) - drop, p.y + topZ);
        }
        rings.Add(Ring(i => new Vector3(bottom[i].x, 0, bottom[i].y))); ringIsTop.Add(false);
        rings.Add(Ring(i =>
        {
            // skirt bulges slightly (keycap walls are drafted and a little convex)
            var t = TopPoint(i, 1, 0.0006f, 0.0007f);
            var b = new Vector3(bottom[i].x, 0, bottom[i].y);
            var m = Vector3.Lerp(b, t, 0.55f);
            m += new Vector3(bottom[i].x, 0, bottom[i].y).normalized * 0.00025f;
            return m;
        })); ringIsTop.Add(false);
        rings.Add(Ring(i => TopPoint(i, 1, 0.0006f, 0.0006f))); ringIsTop.Add(false);
        rings.Add(Ring(i => TopPoint(i, 1, 0, 0))); ringIsTop.Add(true);
        foreach (float s in new[] { 0.75f, 0.5f, 0.25f }) { float ss = s; rings.Add(Ring(i => TopPoint(i, ss, 0, 0))); ringIsTop.Add(true); }

        // pass 1: one shared grid to get smooth normals (the top edge comes out soft)
        var grid = new Builder();
        foreach (var r in rings) foreach (var p in r) grid.Add(p);
        int centre = grid.Add(new Vector3(0, TopY(0, topZ), topZ));
        for (int k = 0; k + 1 < rings.Count; k++)
            for (int i = 0; i < n; i++)
            {
                int j = (i + 1) % n;
                var mid = (rings[k][i] + rings[k + 1][j]) * 0.5f;
                var outward = ringIsTop[k + 1] ? Vector3.up : new Vector3(mid.x, 0, mid.z - topZ * 0.5f);
                grid.Quad(k * n + i, k * n + j, (k + 1) * n + j, (k + 1) * n + i, outward);
            }
        int last = (rings.Count - 1) * n;
        for (int i = 0; i < n; i++) grid.Tri(last + i, last + (i + 1) % n, centre, Vector3.up);
        var gm = grid.Make("grid");
        var normals = gm.normals;
        if (Application.isPlaying) Object.Destroy(gm); else Object.DestroyImmediate(gm);

        // pass 2: the real mesh. The top outline ring is doubled so the skirt samples plain plastic and the top its legend cell
        var b2 = new Builder();
        var nrm = new List<Vector3>();
        int[] idx = new int[rings.Count * n];
        int[] topOutlineSkirtCopy = new int[n];
        for (int k = 0; k < rings.Count; k++)
            for (int i = 0; i < n; i++)
            {
                var p = rings[k][i];
                idx[k * n + i] = b2.Add(p, ringIsTop[k] ? TopUv(p.x, p.z) : plainUv);
                nrm.Add(normals[k * n + i]);
            }
        int topRing = ringIsTop.IndexOf(true);
        for (int i = 0; i < n; i++) { topOutlineSkirtCopy[i] = b2.Add(rings[topRing][i], plainUv); nrm.Add(normals[topRing * n + i]); }
        int c2 = b2.Add(new Vector3(0, TopY(0, topZ), topZ), TopUv(0, topZ)); nrm.Add(normals[centre]);
        for (int k = 0; k + 1 < rings.Count; k++)
            for (int i = 0; i < n; i++)
            {
                int j = (i + 1) % n;
                bool skirtToTop = k + 1 == topRing;
                int a = idx[k * n + i], b = idx[k * n + j];
                int c = skirtToTop ? topOutlineSkirtCopy[j] : idx[(k + 1) * n + j], d = skirtToTop ? topOutlineSkirtCopy[i] : idx[(k + 1) * n + i];
                var mid = (rings[k][i] + rings[k + 1][j]) * 0.5f;
                var outward = ringIsTop[k + 1] ? Vector3.up : new Vector3(mid.x, 0, mid.z - topZ * 0.5f);
                b2.Quad(a, b, c, d, outward);
            }
        for (int i = 0; i < n; i++) b2.Tri(idx[last + i], idx[last + (i + 1) % n], c2, Vector3.up);
        // underside (flat, closes the cap: a stem and the switch sit under it, never seen)
        int bc = b2.Add(new Vector3(0, 0.0004f, 0), plainUv); nrm.Add(Vector3.down);
        int[] under = new int[n];
        for (int i = 0; i < n; i++) { under[i] = b2.Add(rings[0][i], plainUv); nrm.Add(Vector3.down); }
        for (int i = 0; i < n; i++) b2.Tri(under[i], under[(i + 1) % n], bc, Vector3.down);
        var mesh = b2.Make($"keycap {widthU}u r{row}", false);
        mesh.SetNormals(nrm);

        // collider hull: skirt bottom (slightly inside) + top outline
        var hb = new Builder();
        var hullPts = new List<Vector3>();
        for (int i = 0; i < n; i++) { hullPts.Add(new Vector3(bottom[i].x * 0.96f, 0.0005f, bottom[i].y * 0.96f)); hullPts.Add(rings[topRing][i]); }
        hullPts.Add(new Vector3(0, TopY(0, topZ), topZ));
        foreach (var p in hullPts) hb.Add(p);
        var hull = new Mesh { name = "keycap hull" };
        hull.SetVertices(hullPts);
        // a convex MeshCollider only needs the points; give it a valid triangle list anyway
        var t = new List<int>();
        for (int i = 0; i + 2 < hullPts.Count; i++) { t.Add(0); t.Add(i + 1); t.Add(i + 2); }
        hull.SetTriangles(t, 0);
        return (mesh, hull);
    }

    /// <summary>Upper switch housing above the plate (MX footprint 14 x 14 mm, narrowing to ~11 mm at the top, 5.3 mm high).</summary>
    public static void SwitchHousing(List<CombineInstance> into, Matrix4x4 at, Mesh unit)
    {
        into.Add(new CombineInstance { mesh = unit, transform = at });
    }

    public static Mesh SwitchHousingUnit()
    {
        var b = new Builder();
        var lo = RoundedRect(0.0070f, 0.0070f, 0.0008f, 2);
        var hi = RoundedRect(0.0056f, 0.0058f, 0.0012f, 2);
        int n = lo.Count;
        int[] a = new int[n], c = new int[n];
        for (int i = 0; i < n; i++) { a[i] = b.Add(new Vector3(lo[i].x, 0, lo[i].y)); c[i] = b.Add(new Vector3(hi[i].x, 0.0053f, hi[i].y)); }
        for (int i = 0; i < n; i++) b.Quad(a[i], a[(i + 1) % n], c[(i + 1) % n], c[i], new Vector3(lo[i].x, 0, lo[i].y));
        int top = b.Add(new Vector3(0, 0.0053f, 0));
        int[] c2 = new int[n];
        for (int i = 0; i < n; i++) c2[i] = b.Add(new Vector3(hi[i].x, 0.0053f, hi[i].y));
        for (int i = 0; i < n; i++) b.Tri(c2[i], c2[(i + 1) % n], top, Vector3.up);
        return b.Make("switch housing");
    }

    /// <summary>A stabiliser housing (plate-mount style) under the end of a long key.</summary>
    public static Mesh StabiliserUnit()
    {
        var b = new Builder();
        var lo = RoundedRect(0.0035f, 0.0060f, 0.0006f, 1);
        int n = lo.Count;
        int[] a = new int[n], c = new int[n], c2 = new int[n];
        for (int i = 0; i < n; i++) { a[i] = b.Add(new Vector3(lo[i].x, 0, lo[i].y)); c[i] = b.Add(new Vector3(lo[i].x * 0.9f, 0.0045f, lo[i].y * 0.9f)); }
        for (int i = 0; i < n; i++) b.Quad(a[i], a[(i + 1) % n], c[(i + 1) % n], c[i], new Vector3(lo[i].x, 0, lo[i].y));
        int top = b.Add(new Vector3(0, 0.0045f, 0));
        for (int i = 0; i < n; i++) c2[i] = b.Add(new Vector3(lo[i].x * 0.9f, 0.0045f, lo[i].y * 0.9f));
        for (int i = 0; i < n; i++) b.Tri(c2[i], c2[(i + 1) % n], top, Vector3.up);
        return b.Make("stabiliser");
    }

    /// <summary>
    /// Case: footprint <paramref name="w"/> x <paramref name="d"/> (m), plate top at <paramref name="hFront"/> at the front edge
    /// rising to <paramref name="hBack"/> at the back; origin = centre of the footprint on the desk. Submesh 0 = plastic case
    /// (walls, bottom), 1 = metal top plate with its chamfered edge.
    /// </summary>
    public static Mesh Case(float w, float d, float hFront, float hBack, float cornerR = 0.004f, float chamfer = 0.0012f)
    {
        var b = new Builder(2);
        float PlateY(float z) => Mathf.Lerp(hFront, hBack, z / d + 0.5f);
        var outline = RoundedRect(w * 0.5f, d * 0.5f, cornerR, 4);
        var inner = RoundedRect(w * 0.5f - chamfer, d * 0.5f - chamfer, Mathf.Max(cornerR - chamfer, 0.0005f), 4);
        var foot = RoundedRect(w * 0.5f - 0.0015f, d * 0.5f - 0.0015f, Mathf.Max(cornerR - 0.0015f, 0.0005f), 4);
        int n = outline.Count;
        int[] r0 = new int[n], r1 = new int[n], r2 = new int[n], p0 = new int[n], p1 = new int[n];
        for (int i = 0; i < n; i++)
        {
            r0[i] = b.Add(new Vector3(foot[i].x, 0, foot[i].y));
            r1[i] = b.Add(new Vector3(outline[i].x, 0.0025f, outline[i].y));
            r2[i] = b.Add(new Vector3(outline[i].x, PlateY(outline[i].y) - chamfer - 0.0012f, outline[i].y));
            // the metal top: its own vertices (hard edge between the plastic wall and the metal)
            p0[i] = b.Add(new Vector3(outline[i].x, PlateY(outline[i].y) - chamfer - 0.0012f, outline[i].y));
            p1[i] = b.Add(new Vector3(inner[i].x, PlateY(inner[i].y), inner[i].y));
        }
        // an extra ring for the chamfer's outer edge (metal band 1.2 mm high, then the 45 deg chamfer)
        int[] pm = new int[n];
        for (int i = 0; i < n; i++) pm[i] = b.Add(new Vector3(outline[i].x, PlateY(outline[i].y) - chamfer, outline[i].y));
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            var o = new Vector3(outline[i].x, 0, outline[i].y);
            b.Quad(r0[i], r0[j], r1[j], r1[i], o + Vector3.down * 0.01f, 0);
            b.Quad(r1[i], r1[j], r2[j], r2[i], o, 0);
            b.Quad(p0[i], p0[j], pm[j], pm[i], o, 1);
            b.Quad(pm[i], pm[j], p1[j], p1[i], o + Vector3.up * 0.01f, 1);
        }
        int bottom = b.Add(Vector3.zero);
        for (int i = 0; i < n; i++) b.Tri(r0[i], r0[(i + 1) % n], bottom, Vector3.down, 0);
        // flat top: fan from the centre (separate vertices for a hard chamfer edge)
        int[] tp = new int[n];
        for (int i = 0; i < n; i++) tp[i] = b.Add(new Vector3(inner[i].x, PlateY(inner[i].y), inner[i].y), new Vector2(inner[i].x / w + 0.5f, inner[i].y / d + 0.5f));
        int tc = b.Add(new Vector3(0, PlateY(0), 0), new Vector2(0.5f, 0.5f));
        for (int i = 0; i < n; i++) b.Tri(tp[i], tp[(i + 1) % n], tc, Vector3.up, 1);
        return b.Make("keyboard case");
    }

    /// <summary>A box mesh (centre, size), for small parts (logo panel, feet, LEDs).</summary>
    public static Mesh Box(Vector3 size, Rect topUv = default, Vector2 sideUv = default)
    {
        var b = new Builder();
        Vector3 h = size * 0.5f;
        void Face(Vector3 n, Vector3 u, Vector3 v, bool top)
        {
            Vector3 c = Vector3.Scale(n, h);
            Vector3 hu = Vector3.Scale(u, h), hv = Vector3.Scale(v, h);
            int a = b.Add(c - hu - hv, top ? new Vector2(topUv.xMin, topUv.yMin) : sideUv);
            int bb = b.Add(c + hu - hv, top ? new Vector2(topUv.xMax, topUv.yMin) : sideUv);
            int cc = b.Add(c + hu + hv, top ? new Vector2(topUv.xMax, topUv.yMax) : sideUv);
            int d = b.Add(c - hu + hv, top ? new Vector2(topUv.xMin, topUv.yMax) : sideUv);
            b.Quad(a, bb, cc, d, n);
        }
        Face(Vector3.up, Vector3.right, Vector3.forward, true);
        Face(Vector3.down, Vector3.right, Vector3.forward, false);
        Face(Vector3.right, Vector3.forward, Vector3.up, false);
        Face(Vector3.left, Vector3.forward, Vector3.up, false);
        Face(Vector3.forward, Vector3.right, Vector3.up, false);
        Face(Vector3.back, Vector3.right, Vector3.up, false);
        return b.Make("box");
    }

    /// <summary>A round tube along a polyline (cable).</summary>
    public static Mesh Tube(IList<Vector3> path, float radius, int sides = 8)
    {
        var b = new Builder();
        int m = path.Count;
        var ring = new int[m, sides];
        for (int k = 0; k < m; k++)
        {
            Vector3 t = (path[Mathf.Min(k + 1, m - 1)] - path[Mathf.Max(k - 1, 0)]).normalized;
            Vector3 nrm = Vector3.Cross(t, Mathf.Abs(t.y) < 0.9f ? Vector3.up : Vector3.right).normalized, bin = Vector3.Cross(t, nrm);
            for (int s = 0; s < sides; s++)
            {
                float a = s * Mathf.PI * 2 / sides;
                ring[k, s] = b.Add(path[k] + (nrm * Mathf.Cos(a) + bin * Mathf.Sin(a)) * radius);
            }
        }
        for (int k = 0; k + 1 < m; k++)
            for (int s = 0; s < sides; s++)
            {
                int s2 = (s + 1) % sides;
                var mid = (b.v[ring[k, s]] + b.v[ring[k + 1, s2]]) * 0.5f;
                var axis = (path[k] + path[k + 1]) * 0.5f;
                b.Quad(ring[k, s], ring[k, s2], ring[k + 1, s2], ring[k + 1, s], mid - axis);
            }
        return b.Make("tube");
    }
}
