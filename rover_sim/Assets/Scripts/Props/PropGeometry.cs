using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Geometry for props built in code: lofted solids and their exact mass properties.
///   - <see cref="Loft"/>: a closed mesh through superellipse cross-sections (|u/a|^n + |v/b|^n = 1: n 2 = ellipse, 4-6 = a
///     rounded rectangle) along a path, capped at both ends. Hand tools, handles, forged heads.
///   - <see cref="MassProps"/>: mass, centre of mass and inertia tensor of closed triangle meshes (divergence theorem, exact for
///     the mesh: Eberly, "Polyhedral Mass Properties"), summed over solids of different densities. A solid with a negative
///     density takes material out (e.g. the steel tang inside a rubber grip: grip at rubber density, tang at steel - rubber).
///   - <see cref="MassProps.Apply"/>: principal axes for <see cref="Rigidbody.inertiaTensor"/> / <c>inertiaTensorRotation</c>.
/// </summary>
public static class PropGeometry
{
    /// <summary>One cross-section: centre, the two half-axes' directions (unit) and sizes, superellipse exponent.</summary>
    public struct Section
    {
        public Vector3 centre, uDir, vDir;
        public float a, b, n;
        public Section(Vector3 centre, Vector3 uDir, float a, Vector3 vDir, float b, float n)
        { this.centre = centre; this.uDir = uDir; this.a = a; this.vDir = vDir; this.b = b; this.n = n; }
        public Vector3 Point(float theta)
        {
            float c = Mathf.Cos(theta), s = Mathf.Sin(theta), e = 2f / n;
            return centre + uDir * (a * Mathf.Sign(c) * Mathf.Pow(Mathf.Abs(c), e)) + vDir * (b * Mathf.Sign(s) * Mathf.Pow(Mathf.Abs(s), e));
        }
    }

    /// <summary>
    /// Closed mesh through <paramref name="sections"/> (<paramref name="segments"/> points round each), flat caps at both ends
    /// (separate vertices: a hard edge). Smooth normals along the sides. Triangles face outward whichever way the sections run.
    /// <paramref name="phase"/> turns the points round each section by that many segments (0.5: flats instead of vertices on the
    /// half-axes, see <see cref="FlatsOnAxes"/>).
    /// </summary>
    public static Mesh Loft(IList<Section> sections, int segments, string name = "loft", float phase = 0f)
    {
        var v = new List<Vector3>(); var t = new List<int>();
        int S = sections.Count;
        for (int i = 0; i < S; i++)
            for (int k = 0; k < segments; k++) v.Add(sections[i].Point(2 * Mathf.PI * (k + phase) / segments));
        for (int i = 0; i < S - 1; i++)
            for (int k = 0; k < segments; k++)
            {
                int a = i * segments + k, b = i * segments + (k + 1) % segments, c = a + segments, d = b + segments;
                t.AddRange(new[] { a, c, b, b, c, d });
            }
        foreach (int end in new[] { 0, S - 1 })
        {
            int centre = v.Count;
            v.Add(sections[end].centre);
            for (int k = 0; k < segments; k++) v.Add(v[end * segments + k]);
            for (int k = 0; k < segments; k++)
            {
                int p = centre + 1 + k, q = centre + 1 + (k + 1) % segments;
                if (end == 0) t.AddRange(new[] { centre, p, q }); else t.AddRange(new[] { centre, q, p });
            }
        }
        // outward: the signed volume must be positive
        if (SignedVolume(v, t) < 0)
            for (int i = 0; i < t.Count; i += 3) { int x = t[i + 1]; t[i + 1] = t[i + 2]; t[i + 2] = x; }
        var m = new Mesh { name = name };
        m.SetVertices(v); m.SetTriangles(t, 0);
        m.RecalculateNormals(); m.RecalculateBounds();
        return m;
    }

    /// <summary>
    /// Sections for a coarse collision hull (loft them with phase 0.5): a flat on each end of both half-axes, sitting on the true
    /// half-width (a, b), instead of a vertex there. With a vertex on the axis a hull is a polygon squeezed on its corners: between
    /// two flat pads it is unstable and rolls (its width only shrinks as it turns), while the real section (n > 2: locally flat
    /// there) is stable. A hammer shank rolled out of the arm's gripper that way (2026-12-06). The corners bulge out by less than
    /// (1/cos(pi/segments)^(2/n) - 1) of the half-axis (0.6 mm on the 17 mm shank at 8 segments).
    /// </summary>
    public static List<Section> FlatsOnAxes(IList<Section> sections, int segments)
    {
        var l = new List<Section>();
        foreach (var q in sections)
        {
            float f = 1f / Mathf.Pow(Mathf.Cos(Mathf.PI / segments), 2f / q.n);
            l.Add(new Section(q.centre, q.uDir, q.a * f, q.vDir, q.b * f, q.n));
        }
        return l;
    }

    static double SignedVolume(List<Vector3> v, List<int> t)
    {
        double s = 0;
        for (int i = 0; i < t.Count; i += 3) s += Vector3.Dot(v[t[i]], Vector3.Cross(v[t[i + 1]], v[t[i + 2]]));
        return s / 6.0;
    }

    /// <summary>Volume of a closed mesh (m³). Unity front faces have cross(b - a, c - a) pointing out (what RecalculateNormals
    /// uses; "clockwise" on screen is the left-handed axes), which is the winding the divergence theorem wants.</summary>
    public static double Volume(Mesh m) => SignedVolume(new List<Vector3>(m.vertices), new List<int>(m.triangles));

    /// <summary>Mass properties summed over solids (closed meshes, outward Unity winding).</summary>
    public sealed class MassProps
    {
        readonly double[] s = new double[10];   // integrals of 1, x, y, z, x², y², z², xy, yz, zx (times density)

        public void Add(Mesh mesh, float density) => Add(mesh.vertices, mesh.triangles, density, Matrix4x4.identity);

        /// <summary>Adds solids integrated at density 1 (<paramref name="unit"/>) at <paramref name="density"/>: cache the shape, vary the material.</summary>
        public void Add(MassProps unit, float density) { for (int k = 0; k < 10; k++) s[k] += unit.s[k] * density; }

        public void Add(Vector3[] v, int[] t, float density, Matrix4x4 toLocal)
        {
            var acc = new double[10];
            for (int i = 0; i < t.Length; i += 3)
            {
                Vector3 p0 = toLocal.MultiplyPoint3x4(v[t[i]]), p1 = toLocal.MultiplyPoint3x4(v[t[i + 1]]), p2 = toLocal.MultiplyPoint3x4(v[t[i + 2]]);
                Triangle(p0, p1, p2, acc);
            }
            double[] mult = { 1 / 6.0, 1 / 24.0, 1 / 24.0, 1 / 24.0, 1 / 60.0, 1 / 60.0, 1 / 60.0, 1 / 120.0, 1 / 120.0, 1 / 120.0 };
            for (int k = 0; k < 10; k++) s[k] += acc[k] * mult[k] * density;
        }

        static void Sub(double w0, double w1, double w2, out double f1, out double f2, out double f3, out double g0, out double g1, out double g2)
        {
            double t0 = w0 + w1; f1 = t0 + w2;
            double t1 = w0 * w0, t2 = t1 + w1 * t0;
            f2 = t2 + w2 * f1; f3 = w0 * t1 + w1 * t2 + w2 * f2;
            g0 = f2 + w0 * (f1 + w0); g1 = f2 + w1 * (f1 + w1); g2 = f2 + w2 * (f1 + w2);
        }

        static void Triangle(Vector3 p0, Vector3 p1, Vector3 p2, double[] acc)
        {
            double x0 = p0.x, y0 = p0.y, z0 = p0.z, x1 = p1.x, y1 = p1.y, z1 = p1.z, x2 = p2.x, y2 = p2.y, z2 = p2.z;
            double a1 = x1 - x0, b1 = y1 - y0, c1 = z1 - z0, a2 = x2 - x0, b2 = y2 - y0, c2 = z2 - z0;
            double d0 = b1 * c2 - b2 * c1, d1 = a2 * c1 - a1 * c2, d2 = a1 * b2 - a2 * b1;
            Sub(x0, x1, x2, out var f1x, out var f2x, out var f3x, out var g0x, out var g1x, out var g2x);
            Sub(y0, y1, y2, out var f1y, out var f2y, out var f3y, out var g0y, out var g1y, out var g2y);
            Sub(z0, z1, z2, out var f1z, out var f2z, out var f3z, out var g0z, out var g1z, out var g2z);
            acc[0] += d0 * f1x;
            acc[1] += d0 * f2x; acc[2] += d1 * f2y; acc[3] += d2 * f2z;
            acc[4] += d0 * f3x; acc[5] += d1 * f3y; acc[6] += d2 * f3z;
            acc[7] += d0 * (y0 * g0x + y1 * g1x + y2 * g2x);
            acc[8] += d1 * (z0 * g0y + z1 * g1y + z2 * g2y);
            acc[9] += d2 * (x0 * g0z + x1 * g1z + x2 * g2z);
        }

        public float Mass => (float)s[0];
        public Vector3 CentreOfMass => s[0] > 0 ? new Vector3((float)(s[1] / s[0]), (float)(s[2] / s[0]), (float)(s[3] / s[0])) : Vector3.zero;

        /// <summary>Inertia tensor about the centre of mass (kg m²), symmetric 3x3 [row, col].</summary>
        public double[,] Inertia()
        {
            double m = s[0], cx = s[1] / m, cy = s[2] / m, cz = s[3] / m;
            double xx = s[5] + s[6] - m * (cy * cy + cz * cz), yy = s[4] + s[6] - m * (cz * cz + cx * cx), zz = s[4] + s[5] - m * (cx * cx + cy * cy);
            double xy = -(s[7] - m * cx * cy), yz = -(s[8] - m * cy * cz), zx = -(s[9] - m * cz * cx);
            return new[,] { { xx, xy, zx }, { xy, yy, yz }, { zx, yz, zz } };
        }

        /// <summary>Principal moments and the rotation whose x, y, z axes are the principal axes (right-handed).</summary>
        public void Principal(out Vector3 moments, out Quaternion rotation)
        {
            var a = Inertia();
            var e = new double[3, 3] { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
            for (int sweep = 0; sweep < 50; sweep++)   // cyclic Jacobi
            {
                double off = a[0, 1] * a[0, 1] + a[0, 2] * a[0, 2] + a[1, 2] * a[1, 2];
                if (off < 1e-30) break;
                for (int p = 0; p < 2; p++)
                    for (int q = p + 1; q < 3; q++)
                    {
                        if (Math.Abs(a[p, q]) < 1e-30) continue;
                        double th = 0.5 * (a[q, q] - a[p, p]) / a[p, q];
                        double t = Math.Sign(th) / (Math.Abs(th) + Math.Sqrt(th * th + 1));
                        if (th == 0) t = 1;
                        double c = 1 / Math.Sqrt(t * t + 1), sn = t * c;
                        for (int k = 0; k < 3; k++)
                        {
                            double akp = a[k, p], akq = a[k, q];
                            a[k, p] = c * akp - sn * akq; a[k, q] = sn * akp + c * akq;
                        }
                        for (int k = 0; k < 3; k++)
                        {
                            double apk = a[p, k], aqk = a[q, k];
                            a[p, k] = c * apk - sn * aqk; a[q, k] = sn * apk + c * aqk;
                        }
                        for (int k = 0; k < 3; k++)
                        {
                            double ekp = e[k, p], ekq = e[k, q];
                            e[k, p] = c * ekp - sn * ekq; e[k, q] = sn * ekp + c * ekq;
                        }
                    }
            }
            moments = new Vector3((float)a[0, 0], (float)a[1, 1], (float)a[2, 2]);
            var x = new Vector3((float)e[0, 0], (float)e[1, 0], (float)e[2, 0]);
            var y = new Vector3((float)e[0, 1], (float)e[1, 1], (float)e[2, 1]);
            var z = Vector3.Cross(x, y);   // right-handed
            rotation = Quaternion.LookRotation(z, y);
        }

        /// <summary>Gives <paramref name="rb"/> this mass, centre of mass and inertia (overrides what Unity derives from the colliders).</summary>
        public void Apply(Rigidbody rb)
        {
            Principal(out var moments, out var rot);
            rb.mass = Mass;
            rb.centerOfMass = CentreOfMass;
            rb.inertiaTensor = Vector3.Max(moments, Vector3.one * 1e-7f);
            rb.inertiaTensorRotation = rot;
        }
    }
}
