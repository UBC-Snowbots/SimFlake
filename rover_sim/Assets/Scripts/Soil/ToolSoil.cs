using System;
using System.Collections.Generic;
using Unity.Burst;
using UnityEngine;

/// <summary>
/// Something rigid that moves soil: a gripper finger, the hand, an object on the ground. Its shape is a lattice of points through its
/// volume (only those near its surface are kept), so it works for thin parts at any angle and needs no PhysX per step.
/// Every step: <see cref="SetPose"/>, then <see cref="ToolSoil.Step"/> with all tools, then read <see cref="Soil"/>.
/// </summary>
public sealed class SoilTool
{
    public struct Result
    {
        public bool inSoil;
        public GroundSpec ground;
        public float level;         // m, the soil's surface round the tool (world height)
        public float ahead;         // m, the surface in front of it, where it is moving to
        public float lowest;        // m, the tool's lowest point
        public Vector3 velocity;    // of the tool's footprint, from its last two poses
        /// <summary>What the soil can hold, N: pushed down, dragged sideways (add friction under it: tan(2/3 phi) x the push), pulled out.</summary>
        public float bearing, drag, pullOut;
        /// <summary>Where that force acts (world): the middle of the footprint, a third of the depth up.</summary>
        public Vector3 point;
        public float area, width;   // m², m: the footprint, and its width across the motion
        public float moved;         // m³ of soil pushed out of the way this step
        public float Depth => inSoil ? level - lowest : 0;
    }

    public readonly string name;
    /// <summary>m between the points. At most the size of a sub-cell (<see cref="ToolSoil.Spacing"/>), or the soil finds gaps in the tool.</summary>
    public readonly float spacing;
    public Result Soil;

    internal readonly float[] lx, ly, lz;
    internal readonly Vector3 lo, hi;
    internal Vector3 pos, prevPos; internal Quaternion rot, prevRot;
    internal bool posed, was;
    // memory while in the soil: the level it went in at, the depth ahead (smoothed), how open its front is, the highest soil round it
    internal float refLevel, zAhead, looseAhead, open, width, top;
    // this step: points under the surface (world), then the cells they cover
    internal readonly float[] wx, wy, wz;
    internal int nw, n;
    internal int i0, j0, i1, j1;
    internal int[] cell = new int[256]; internal float[] c = new float[256], y = new float[256];

    /// <summary>Points in the tool's own frame.</summary>
    public SoilTool(string name, IReadOnlyList<Vector3> points, float spacing)
    {
        this.name = name; this.spacing = spacing;
        int m = points.Count;
        lx = new float[m]; ly = new float[m]; lz = new float[m]; wx = new float[m]; wy = new float[m]; wz = new float[m];
        lo = Vector3.one * float.MaxValue; hi = -lo;
        for (int i = 0; i < m; i++)
        {
            var p = points[i]; lx[i] = p.x; ly[i] = p.y; lz[i] = p.z;
            lo = Vector3.Min(lo, p); hi = Vector3.Max(hi, p);
        }
    }

    public int Points => lx.Length;

    public void SetPose(Vector3 position, Quaternion rotation)
    {
        pos = position; rot = rotation;
        if (posed && (pos - prevPos).sqrMagnitude < 0.25f * 0.25f) return;
        prevPos = pos; prevRot = rot; posed = true; was = false;        // first pose, or it was moved there by hand
    }

    /// <summary>Forget where it was (it comes back from being switched off).</summary>
    public void Reset() { posed = was = false; Soil = default; }

    /// <summary>A box of the given size; <paramref name="origin"/> is the middle of its bottom face in the tool's frame.</summary>
    public static SoilTool Box(string name, Vector3 size, Vector3 origin, float spacing)
    {
        int N(float s) => Mathf.Max(1, Mathf.RoundToInt(s / spacing));
        int nx = N(size.x), ny = N(size.y), nz = N(size.z);
        var pts = new List<Vector3>();
        for (int i = 0; i < nx; i++) for (int j = 0; j < ny; j++) for (int k = 0; k < nz; k++)
            if (i == 0 || j == 0 || k == 0 || i == nx - 1 || j == ny - 1 || k == nz - 1)
                pts.Add(origin + new Vector3((i + 0.5f) * size.x / nx - size.x / 2, (j + 0.5f) * size.y / ny, (k + 0.5f) * size.z / nz - size.z / 2));
        return new SoilTool(name, pts, spacing);
    }

    /// <summary>The shape of these convex colliders together, in <paramref name="frame"/> (they must not move against it, its scale must
    /// be 1). Main thread, colliders enabled and where PhysX has them. A few ms: once per tool.</summary>
    public static SoilTool FromColliders(string name, IReadOnlyList<Collider> colliders, Transform frame, float spacing)
    {
        // bounds in the frame, by each collider's closest point to far away along the frame's axes
        Vector3 a = Vector3.one * float.MaxValue, b = -a;
        var box = new (Vector3 a, Vector3 b)[colliders.Count];
        for (int c = 0; c < colliders.Count; c++)
        {
            var col = colliders[c]; Vector3 lo = Vector3.one * float.MaxValue, hi = -lo;
            for (int ax = 0; ax < 3; ax++) for (int s = -1; s <= 1; s += 2)
            {
                Vector3 d = Vector3.zero; d[ax] = s;
                float v = frame.InverseTransformPoint(col.ClosestPoint(col.bounds.center + frame.TransformDirection(d) * 10f))[ax];
                if (s < 0) lo[ax] = v; else hi[ax] = v;
            }
            box[c] = (lo, hi); a = Vector3.Min(a, lo); b = Vector3.Max(b, hi);
        }
        Vector3 size = b - a;
        var n = new Vector3Int(); for (int ax = 0; ax < 3; ax++) n[ax] = Mathf.Max(1, Mathf.RoundToInt(size[ax] / spacing));
        Vector3 cell = new Vector3(size.x / n.x, size.y / n.y, size.z / n.z);
        var full = new bool[n.x + 2, n.y + 2, n.z + 2];        // a rim of empty ones round it
        // each collider, column by column along the longest side: a ray from either end finds where it starts and stops
        int L = size.x >= size.y && size.x >= size.z ? 0 : size.y >= size.z ? 1 : 2, U = (L + 1) % 3, V = (L + 2) % 3;
        const float back = 0.02f;
        Vector3 along = Vector3.zero; along[L] = 1; along = frame.TransformDirection(along);
        for (int c = 0; c < colliders.Count; c++)
        for (int i = 1; i <= n[U]; i++)
        for (int j = 1; j <= n[V]; j++)
        {
            Vector3 p = a; p[U] += (i - 0.5f) * cell[U]; p[V] += (j - 0.5f) * cell[V];
            if (p[U] < box[c].a[U] || p[U] > box[c].b[U] || p[V] < box[c].a[V] || p[V] > box[c].b[V]) continue;
            Vector3 q = p; p[L] -= back; q[L] += size[L] + back;
            float far = size[L] + 2 * back;
            if (!colliders[c].Raycast(new Ray(frame.TransformPoint(p), along), out var h0, far) || !colliders[c].Raycast(new Ray(frame.TransformPoint(q), -along), out var h1, far)) continue;
            float s0 = (h0.distance - back) / cell[L], s1 = (size[L] + back - h1.distance) / cell[L];       // in cells from the start
            int k0 = Mathf.CeilToInt(s0 + 0.5f), k1 = Mathf.FloorToInt(s1 + 0.5f);
            if (k0 > k1) k0 = k1 = Mathf.RoundToInt((s0 + s1) / 2 + 0.5f);       // thinner than a cell
            var at = new Vector3Int(); at[U] = i; at[V] = j;
            for (int k = Mathf.Max(1, k0); k <= Mathf.Min(n[L], k1); k++) { at[L] = k; full[at.x, at.y, at.z] = true; }
        }
        var pts = new List<Vector3>();
        for (int i = 1; i <= n.x; i++) for (int j = 1; j <= n.y; j++) for (int k = 1; k <= n.z; k++)
            if (full[i, j, k] && !(full[i - 1, j, k] && full[i + 1, j, k] && full[i, j - 1, k] && full[i, j + 1, k] && full[i, j, k - 1] && full[i, j, k + 1]))
                pts.Add(a + new Vector3((i - 0.5f) * cell.x, (j - 0.5f) * cell.y, (k - 0.5f) * cell.z));
        return new SoilTool(name, pts, spacing);
    }
}

/// <summary>
/// Moves the soil that tools (<see cref="SoilTool"/>) push out of the way, and works out how hard the soil can push back. Port of
/// <c>tools/soil/arm_soil_proto.py</c> (change both together; <c>Editor/ToolRig.cs</c> runs the same cases); why it is built like this:
/// <c>claude/arm-soil-plan.md</c>. Per step, for tools near each other together:
///   1. Coverage: the tool's points fall into sub-cells; per cell c = the share of them hit, y = the mean of their lowest points.
///   2. Cut: a cell may hold at most c y + (1 - c) L (L = the highest free cell next to it); what stands above that is cut out. (With the
///      mean level round the tool for L, the soil in front of it fell in and was dug out again every step.)
///   3. Soil pressed down to a depth it never had before is partly compacted; the rest goes to the free cells round the tool, ahead of its
///      motion, or outward when it goes straight down. Nothing else adds or removes soil.
///   4. Slopes over the angle of repose slump (loose spoil at its own, flatter angle), into a tool's cell only as far as the tool leaves room.
/// Stones in the grid (<see cref="SoilField.IsRock"/>) and ground that isn't deformable stay as they are.
/// Slumping goes on after the tools have left, until nothing moves. Main thread (it fetches tiles), no allocations per step. The hot loops
/// (slump, dip, cover) are compiled by Burst (<see cref="Kernels"/>): about twice as fast, the same bits as plain C# (Mono works float
/// sums out in double and rounds them when stored: the kernels write those sums in double, keep it so when changing them).
/// </summary>
public sealed class ToolSoil
{
    /// <summary>Dug-up soil of any kind, as loose sand (Bekker, kPa units as in <see cref="GroundSpec"/>; cohesion kPa).</summary>
    const float LooseKc = 0.99f, LooseKphi = 1528f, LooseN = 1.1f, LooseCohesion = 1.04f;
    /// <summary>Smoothing of the depth ahead (s): from one cell to the next it jumps.</summary>
    const float AheadTime = 0.04f;
    /// <summary>Slump passes per step at most (2-4 on average; what is left settles in the next steps). With 6, a finger at 0.3 m/s outran the
    /// slump: its heap stood too high and dragged 12-28 % too hard.</summary>
    const int MaxPasses = 12;
    const int Margin = 4, MaxSide = 224;
    const float Settled = 3e-4f;        // m: largest move in a slump pass that is left for the next step
    /// <summary>Share of what is too steep that slides in one pass. Stable below 0.5 (a cell has two neighbours along an axis); the higher, the sooner a slope is at rest.</summary>
    const float SlideShare = 0.4f;
    const float Still = 2e-5f;          // m: slower than this per pass, a slope is at rest

    /// <summary>Sub-cells per cell side.</summary>
    public static int Sub(float cell) => cell < 0.0125f ? 2 : cell < 0.02f ? 3 : 4;
    /// <summary>The point spacing a tool needs on a grid of this cell size, m.</summary>
    public static float Spacing(float cell) => 0.7f * cell / Sub(cell);
    /// <summary>What the soil carries under a tool, and how hard it holds one back that moves through it, times this (ADVANCED &gt; SOIL, for trying out
    /// how much the estimates matter; 1 = the model). The gripper's push back (<see cref="SoilPush"/>) and the props' sinking and drag (<see cref="SoilProp"/>) follow.</summary>
    public static float BearingScale = 1, DragScale = 1;

    /// <summary>Totals since the start, m³: soil moved, and what compaction took (tests: the grid's volume + this stays the same).</summary>
    public double Moved { get; private set; }
    public double Compacted { get; private set; }
    /// <summary>Slump passes in the last step, and cells in its patches (for profiling).</summary>
    public int Passes { get; private set; }
    public int Cells { get; private set; }
    /// <summary>After the last step: soil still moving somewhere, or a tool in it. False = the next step has nothing to do unless a tool comes.</summary>
    public bool Busy => live.Count > 0;

    internal struct Box
    {
        public int i0, j0, i1, j1;
        public bool Empty => i1 < i0;
        public static Box None => new Box { i0 = int.MaxValue, j0 = int.MaxValue, i1 = int.MinValue, j1 = int.MinValue };
        public void Add(int i, int j) { if (i < i0) i0 = i; if (i > i1) i1 = i; if (j < j0) j0 = j; if (j > j1) j1 = j; }
        public void Add(in Box b) { if (b.Empty) return; Add(b.i0, b.j0); Add(b.i1, b.j1); }
        public Box Grow(int m) => new Box { i0 = i0 - m, j0 = j0 - m, i1 = i1 + m, j1 = j1 + m };
        public bool Meets(in Box b) => i0 <= b.i1 && b.i0 <= i1 && j0 <= b.j1 && b.j0 <= j1;
        public int Side => Math.Max(i1 - i0, j1 - j0) + 1;
    }

    SoilField field;
    List<Box> live = new List<Box>(), next = new List<Box>();       // where soil was still moving (cell indices)
    readonly List<Box> boxes = new List<Box>();
    readonly List<int> group = new List<int>();
    readonly List<SoilTool> here = new List<SoilTool>();
    readonly SoilField.Patch patch = new SoilField.Patch { withFloor = true };
    float[] ceil = new float[0], low = new float[0], qNow = new float[0];
    int[] owner = new int[0], stamp = new int[0];
    int stampNow;
    int[] ring = new int[256], cutCell = new int[256];
    float[] cutBy = new float[256], weight = new float[256], gain = new float[256], rgx = new float[256], rgz = new float[256];
    int nRing;
    int nx, nz;

    /// <summary>One step for all tools (their poses set before). They are worked out together: fingers closing on an object push soil past
    /// each other, not into each other. Every second physics step (dt = 10 ms) gives the same results at half the cost (ToolRig).</summary>
    public void Step(SoilField f, IReadOnlyList<SoilTool> tools, float dt)
    {
        if (f != field) { field = f; live.Clear(); foreach (var t in tools) t.was = false; }       // a new grid (quality changed, ruts cleared)
        Passes = Cells = 0;
        if (f == null) return;
        if (!said) { said = true; Debug.Log($"[soil] tools: hot loops {(UseBurst && BurstCompiler.IsEnabled ? "Burst" : "plain C#")}"); }
        boxes.Clear(); group.Clear();
        for (int t = 0; t < tools.Count; t++)
        {
            var tool = tools[t];
            tool.Soil = default; tool.n = 0;
            Dip(tool);
            boxes.Add(tool.nw > 0 ? new Box { i0 = tool.i0, j0 = tool.j0, i1 = tool.i1, j1 = tool.j1 }.Grow(3) : Box.None); group.Add(tool.nw > 0 ? t : -1);
            if (tool.nw == 0) tool.was = false;
        }
        for (int i = 0; i < live.Count; i++) { boxes.Add(live[i]); group.Add(tools.Count + i); }
        // groups of boxes that meet
        for (bool again = true; again;)
        {
            again = false;
            for (int a = 0; a < boxes.Count; a++)
            for (int b = a + 1; b < boxes.Count; b++)
                if (group[a] >= 0 && group[b] >= 0 && group[a] != group[b] && boxes[a].Meets(boxes[b]))
                {
                    int from = group[b], to = group[a];
                    for (int k = 0; k < group.Count; k++) if (group[k] == from) group[k] = to;
                    again = true;
                }
        }
        next.Clear();
        for (int a = 0; a < boxes.Count; a++)
        {
            int g = group[a];
            if (g < 0) continue;
            Box all = Box.None, own = Box.None;
            here.Clear();
            for (int k = a; k < boxes.Count; k++)
            {
                if (group[k] != g) continue;
                group[k] = -1;
                all.Add(boxes[k]);
                if (k < tools.Count) { own.Add(boxes[k]); here.Add(tools[k]); }
            }
            if (all.Side + 2 * Margin > MaxSide) all = own;         // a long trail still creeping: leave it as it is
            if (all.Empty || all.Side + 2 * Margin > MaxSide) continue;
            var left = Region(all, dt);
            if (!left.Empty) next.Add(left);
        }
        (live, next) = (next, live);
        for (int t = 0; t < tools.Count; t++) { tools[t].prevPos = tools[t].pos; tools[t].prevRot = tools[t].rot; }
    }

    // The tool's points that may be under the surface, in the world, and the cells they span. nw = 0: not in the soil.
    unsafe void Dip(SoilTool t)
    {
        t.nw = 0;
        Matrix4x4 m = Matrix4x4.Rotate(t.rot);
        Vector3 p = t.pos;
        // its lowest point, by its bounds
        float down = p.y + Mathf.Min(m.m10 * t.lo.x, m.m10 * t.hi.x) + Mathf.Min(m.m11 * t.lo.y, m.m11 * t.hi.y) + Mathf.Min(m.m12 * t.lo.z, m.m12 * t.hi.z);
        float top;
        if (t.was) top = t.top + 0.02f;
        else
        {
            Vector3 mid = p + t.rot * ((t.lo + t.hi) / 2);
            var soil = field.BaseAt(mid.x, mid.z);
            if (soil == null || down > soil.BaseHeight(mid.x, mid.z) + 0.4f) return;
            top = float.MinValue;
            for (int k = 0; k < 5; k++)
            {
                Vector3 q = k == 0 ? mid : p + t.rot * new Vector3(k % 2 == 0 ? t.lo.x : t.hi.x, (t.lo.y + t.hi.y) / 2, k < 3 ? t.lo.z : t.hi.z);
                float h = field.PeekHeight(q.x, q.z);
                if (h > top) top = h;           // (NaN off the soil: never greater)
            }
            top += 0.02f;
        }
        if (down >= top) return;
        var pose = new Kernels.Pose { m00 = m.m00, m01 = m.m01, m02 = m.m02, m10 = m.m10, m11 = m.m11, m12 = m.m12, m20 = m.m20, m21 = m.m21, m22 = m.m22, px = p.x, py = p.y, pz = p.z, top = top };
        var span = new Kernels.Span();
        fixed (float* lx = t.lx, ly = t.ly, lz = t.lz, wx = t.wx, wy = t.wy, wz = t.wz)
        {
            if (UseBurst) Kernels.Dip(lx, ly, lz, t.lx.Length, ref pose, wx, wy, wz, ref span);
            else Kernels.DipManaged(lx, ly, lz, t.lx.Length, ref pose, wx, wy, wz, ref span);
        }
        t.nw = span.n;
        if (span.n == 0) return;
        t.i0 = field.CellIndex(span.x0); t.i1 = field.CellIndex(span.x1); t.j0 = field.CellIndex(span.z0); t.j1 = field.CellIndex(span.z1);
    }

    // One patch of ground with the tools in it. Returns where soil is still moving.
    Box Region(Box area, float dt)
    {
        var b = area.Grow(Margin);
        nx = b.i1 - b.i0 + 1; nz = b.j1 - b.j0 + 1;
        if (!field.Fetch(patch, b.i0, b.j0, nx, nz)) { foreach (var t in here) t.was = false; return Box.None; }       // the edge of the soil
        int total = nx * nz;
        Cells += total;
        float y0 = patch.y0;           // from here to the results, heights are over this
        foreach (var t in here) { var y = t.wy; for (int i = 0; i < t.nw; i++) y[i] -= y0; t.refLevel -= y0; }
        if (ceil.Length < total) { ceil = new float[total]; owner = new int[total]; stamp = new int[total]; stampNow = 0; }
        for (int k = 0; k < total; k++) { ceil[k] = float.MaxValue; owner[k] = 0; }
        for (int t = 0; t < here.Count; t++) Cover(here[t], 1 << (t & 31));
        GroundSpec ground = null;
        for (int t = 0; t < here.Count; t++) { Push(here[t], dt); if (here[t].Soil.inSoil) ground = here[t].Soil.ground; }
        // in patch coordinates from here
        var scan = new Box { i0 = area.i0 - b.i0, j0 = area.j0 - b.j0, i1 = area.i1 - b.i0, j1 = area.j1 - b.j0 };
        if (ground == null)
        {
            float x = (area.i0 + area.i1 + 1) * 0.5f * field.cell, z = (area.j0 + area.j1 + 1) * 0.5f * field.cell;
            ground = field.BaseAt(x, z)?.SpecAt(x, z);
        }
        var moving = ground != null && ground.deformable ? Slump(ground, scan) : Box.None;
        field.Store(patch);
        // back to world heights, and the highest soil round each tool, for its next dip
        foreach (var t in here)
        {
            t.refLevel += y0;
            if (!t.Soil.inSoil) continue;
            t.Soil.level += y0; t.Soil.ahead += y0; t.Soil.lowest += y0; t.Soil.point.y += y0;
            float top = float.MinValue;
            int ia = Math.Max(0, t.i0 - b.i0 - 2), ib = Math.Min(nx - 1, t.i1 - b.i0 + 2), ja = Math.Max(0, t.j0 - b.j0 - 2), jb = Math.Min(nz - 1, t.j1 - b.j0 + 2);
            for (int j = ja; j <= jb; j++) for (int i = ia; i <= ib; i++) { float h = patch.h[j * nx + i]; if (h > top) top = h; }
            t.top = top + y0;
        }
        if (!moving.Empty) { moving.i0 += b.i0; moving.i1 += b.i0; moving.j0 += b.j0; moving.j1 += b.j0; }
        foreach (var t in here) if (t.Soil.inSoil) moving.Add(new Box { i0 = t.i0, j0 = t.j0, i1 = t.i1, j1 = t.j1 });      // what it leaves open next step
        return moving;
    }

    // Rule 1: the cells of the patch this tool is in or over, with its share of each and its underside there.
    unsafe void Cover(SoilTool t, int bit)
    {
        t.n = 0;
        int sub = Sub(field.cell), w = t.i1 - t.i0 + 1, h = t.j1 - t.j0 + 1, sw = w * sub, sh = h * sub;
        if (this.low.Length < sw * sh) this.low = new float[sw * sh];
        float inv = sub / field.cell, x0 = t.i0 * field.cell, z0 = t.j0 * field.cell;
        float[] low = this.low;
        fixed (float* wx = t.wx, wy = t.wy, wz = t.wz, lp = low)
        {
            if (UseBurst) Kernels.Bin(wx, wy, wz, t.nw, x0, z0, inv, sw, sh, lp);
            else Kernels.BinManaged(wx, wy, wz, t.nw, x0, z0, inv, sw, sh, lp);
        }
        float share = 1f / (sub * sub);
        int oi = t.i0 - patch.ix0, oj = t.j0 - patch.iz0;
        for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++)
        {
            int hit = 0; float sum = 0;
            for (int b = 0; b < sub; b++)
            {
                int row = (j * sub + b) * sw + i * sub;
                for (int a = 0; a < sub; a++) { float v = low[row + a]; if (v < float.MaxValue) { hit++; sum += v; } }
            }
            if (hit == 0) continue;
            int k = (oj + j) * nx + oi + i;
            if (SoilField.IsRock(patch.sy[k])) continue;
            if (t.n == t.cell.Length) { Array.Resize(ref t.cell, 2 * t.n); Array.Resize(ref t.c, 2 * t.n); Array.Resize(ref t.y, 2 * t.n); }
            t.cell[t.n] = k; t.c[t.n] = hit * share; t.y[t.n++] = sum / hit;
            if (sum / hit < patch.h[k] + 1e-4f) owner[k] |= bit;
        }
    }

    // Rules 2 and 3 for one tool, and what the soil can hold against it.
    void Push(SoilTool t, float dt)
    {
        float[] ph = patch.h, pf = patch.fl, pb = patch.b, psy = patch.sy, mark = patch.mark;
        float cell = field.cell;
        // only the cells where it is in the soil
        int n = 0; float ci = 0, cj = 0, lowest = float.MaxValue, share = 0;
        for (int a = 0; a < t.n; a++)
        {
            int k = t.cell[a];
            if (t.y[a] >= ph[k] + 1e-4f) continue;
            t.cell[n] = k; t.c[n] = t.c[a]; t.y[n++] = t.y[a];
            ci += k % nx; cj += k / nx; share += t.c[n - 1];
            if (t.y[n - 1] < lowest) lowest = t.y[n - 1];
        }
        t.n = n;
        if (n == 0) { t.was = false; return; }
        ci /= n; cj /= n;
        Vector3 mid = new Vector3((patch.ix0 + ci + 0.5f) * cell, 0, (patch.iz0 + cj + 0.5f) * cell);
        var ground = field.BaseAt(mid.x, mid.z)?.SpecAt(mid.x, mid.z);
        if (ground == null || !ground.deformable) { t.was = false; return; }

        Ring(t);
        float H = 0, F = 0, sunk = 0;
        for (int a = 0; a < nRing; a++) { int k = ring[a]; H += ph[k]; F += pf[k]; sunk += Mathf.Min(0, pf[k] - pb[k]); }
        if (nRing > 0) { H /= nRing; F /= nRing; sunk /= nRing; }
        else { for (int a = 0; a < n; a++) H += ph[t.cell[a]]; H /= n; F = H; }

        // how the footprint moves
        mid.y = lowest;
        Vector3 from = mid - new Vector3(t.pos.x, t.pos.y - patch.y0, t.pos.z);        // that point of the tool, from its origin
        Vector3 v = (t.pos - t.prevPos + from - t.prevRot * (Quaternion.Inverse(t.rot) * from)) / dt;
        float speed = v.magnitude, vh = Mathf.Sqrt(v.x * v.x + v.z * v.z);
        if (speed < 5e-4f) { v = Vector3.zero; speed = vh = 0; }
        float down = speed > 0 ? Mathf.Max(0, -v.y) / speed : 0;

        // the level ahead, and how much of its front is free (the rest is behind another tool)
        float A = H, AF = F, open = 1;
        if (vh > 1e-4f && nRing > 0)
        {
            float ux = v.x / vh, uz = v.z / vh, sw = 0, sa = 0, sf = 0, all = 0, free = 0;
            int di = Mathf.RoundToInt(ux), dj = Mathf.RoundToInt(uz);
            for (int a = 0; a < nRing; a++)
            {
                int k = ring[a]; float w = Cos2(k, ci, cj, ux, uz);
                sw += w; sa += w * ph[k]; sf += w * pf[k];
            }
            if (sw > 1e-6f) { A = sa / sw; AF = sf / sw; }
            for (int a = 0; a < n; a++)
            {
                // one cell ahead of each of its cells: soil, or another tool? Deep cells count more
                int k = t.cell[a], i = k % nx + di, j = k / nx + dj; float deep = H - t.y[a];
                if (deep <= 0 || i < 0 || j < 0 || i >= nx || j >= nz) continue;
                int o = j * nx + i;
                if (stamp[o] == stampNow + 1) continue;
                all += deep; if (owner[o] == 0) free += deep;
            }
            open = free / Mathf.Max(all, 1e-9f);
        }
        Hold(t, ground, v, vh * dt, H, F, sunk, A, AF, open, lowest, ci, cj, share, dt);
        t.Soil.point = new Vector3(mid.x, lowest + Mathf.Max(0, H - lowest) / 3, mid.z);
        t.was = true;

        // cut
        if (cutCell.Length < n) { cutCell = new int[2 * n]; cutBy = new float[2 * n]; }
        int nCut = 0; float moved = 0;
        for (int a = 0; a < n; a++)
        {
            int k = t.cell[a];
            float cap = t.y[a];
            if (t.c[a] < 1)
            {
                float L = float.MinValue; int i = k % nx, j = k / nx;
                if (i > 0) L = Free(k - 1, L); if (i < nx - 1) L = Free(k + 1, L); if (j > 0) L = Free(k - nx, L); if (j < nz - 1) L = Free(k + nx, L);
                if (L > cap) cap = t.c[a] * cap + (1 - t.c[a]) * L;
            }
            if (cap < ceil[k]) ceil[k] = cap;
            float cut = ph[k] - cap;
            if (cut <= 1e-9f || nRing == 0) continue;
            // the part of it that was never this low is pressed together, as far as the tool comes from above
            float fresh = Mathf.Max(0, Mathf.Min(pf[k], ph[k]) - cap), lost = ground.compaction * down * fresh;
            ph[k] = cap; if (pf[k] > cap) pf[k] = cap;
            Compacted += lost * cell * cell; moved += cut;
            float mk = Mathf.Clamp01(0.45f + (pb[k] - cap) * 100f); if (mark[k] < mk) mark[k] = mk;
            if (t.Soil.area > 0) { float p = t.Soil.bearing / t.Soil.area * down; if (p > psy[k]) psy[k] = p; }      // pressed firm
            cutCell[nCut] = k; cutBy[nCut++] = cut - lost;
        }
        t.Soil.moved = moved * cell * cell; Moved += t.Soil.moved;

        // hand it on
        if (this.weight.Length < nRing) { this.weight = new float[2 * nRing]; this.gain = new float[2 * nRing]; this.rgx = new float[2 * nRing]; this.rgz = new float[2 * nRing]; }
        float[] weight = this.weight, gain = this.gain, rgx = this.rgx, rgz = this.rgz; int m = nRing;
        for (int q = 0; q < m; q++) { gain[q] = 0; rgx[q] = ring[q] % nx; rgz[q] = ring[q] / nx; }
        float dvx = speed > 0 ? v.x / speed : 0, dvz = speed > 0 ? v.z / speed : 0;
        for (int a = 0; a < nCut; a++)
        {
            float x = cutCell[a] % nx, z = cutCell[a] / nx;
            float rx = x - ci, rz = z - cj, r = Mathf.Sqrt(rx * rx + rz * rz) + 1e-9f;
            float dx = dvx + rx / r * down, dz = dvz + rz / r * down, d = Mathf.Sqrt(dx * dx + dz * dz);
            if (d > 1e-6f) { dx /= d; dz /= d; } else dx = dz = 0;
            float sum = 0;
            for (int q = 0; q < m; q++)
            {
                float ex = rgx[q] - x, ez = rgz[q] - z, e2 = ex * ex + ez * ez + 1e-9f, dot = ex * dx + ez * dz;
                float w = ((dot > 0 ? dot * dot / e2 : 0) + 0.02f) / e2;
                weight[q] = w; sum += w;
            }
            float per = cutBy[a] / sum;
            for (int q = 0; q < m; q++) gain[q] += weight[q] * per;
        }
        if (nCut > 0) for (int q = 0; q < m; q++) { ph[ring[q]] += gain[q]; Spoil(ring[q]); }
    }

    // The higher of L and a cell's level, if no tool and no rock is in that cell.
    float Free(int k, float L) => owner[k] == 0 && stamp[k] != stampNow + 1 && patch.h[k] > L && !SoilField.IsRock(patch.sy[k]) ? patch.h[k] : L;

    // A cell that got loose soil: it looks disturbed, and once there is a layer of it, it carries nothing yet.
    void Spoil(int k)
    {
        float layer = patch.h[k] - patch.fl[k];
        float mk = layer > 1e-3f ? 1f : 0.5f;
        if (patch.mark[k] < mk) patch.mark[k] = mk;
        if (layer > 1e-3f) patch.sy[k] = 0;
    }

    float Cos2(int k, float ci, float cj, float ux, float uz)
    {
        float x = k % nx - ci, z = k / nx - cj, dot = x * ux + z * uz;
        return dot > 0 ? dot * dot / (x * x + z * z) : 0;
    }

    static readonly int[] RingX = { 1, -1, 0, 0, 2, -2, 0, 0, 1, 1, -1, -1 }, RingZ = { 0, 0, 1, -1, 0, 0, 2, -2, 1, -1, 1, -1 };

    // The free cells within two steps of the tool's (no tool in them, no rock).
    void Ring(SoilTool t)
    {
        if (stampNow > int.MaxValue - 4) { Array.Clear(stamp, 0, stamp.Length); stampNow = 0; }
        int s = stampNow += 2;          // s = seen, s + 1 = the tool's own
        nRing = 0;
        for (int a = 0; a < t.n; a++) stamp[t.cell[a]] = s + 1;
        for (int e = 0; e < 12; e++)
        for (int a = 0; a < t.n; a++)
        {
            int k = t.cell[a], i = k % nx + RingX[e], j = k / nx + RingZ[e];
            if (i < 0 || j < 0 || i >= nx || j >= nz) continue;
            int o = j * nx + i;
            if (stamp[o] >= s || SoilField.IsRock(patch.sy[o])) continue;
            stamp[o] = s;
            if (owner[o] != 0) continue;
            if (nRing == ring.Length) Array.Resize(ref ring, 2 * nRing);
            ring[nRing++] = o;
        }
    }

    // What the soil can hold: bearing, drag, pull-out (Python: class Forces).
    void Hold(SoilTool t, GroundSpec g, Vector3 v, float movedH, float H, float F, float sunk, float A, float AF, float open, float lowest, float ci, float cj, float share, float dt)
    {
        float cell = field.cell;
        // Depth counts from the level the soil had before this tool raised a rim round itself. That memory fades as it moves on.
        t.refLevel = t.was ? Mathf.Min(H, t.refLevel + (H - t.refLevel) * Mathf.Min(1, movedH / 0.03f)) : H;

        // The footprint's sides, from the points: covered sub-cells overstate a thin finger by up to 40 %.
        float cxx = 0, czz = 0, cxz = 0, mx = 0, mz = 0;
        for (int a = 0; a < t.n; a++) { mx += t.c[a] * (t.cell[a] % nx); mz += t.c[a] * (t.cell[a] / nx); }
        mx /= share; mz /= share;
        for (int a = 0; a < t.n; a++) { float x = t.cell[a] % nx - mx, z = t.cell[a] / nx - mz, c = t.c[a]; cxx += c * x * x; czz += c * z * z; cxz += c * x * z; }
        float ang = 0.5f * Mathf.Atan2(2 * cxz, cxx - czz), ca = Mathf.Cos(ang), sa = Mathf.Sin(ang);
        bool moves = movedH > 1e-7f; float vh = moves ? Mathf.Sqrt(v.x * v.x + v.z * v.z) : 1, px = -v.z / vh, pz = v.x / vh;
        float a0 = float.MaxValue, a1 = float.MinValue, b0 = a0, b1 = a1, w0 = a0, w1 = a1;
        float[] wx = t.wx, wy = t.wy, wz = t.wz; float ox = t.pos.x, oz = t.pos.z;
        for (int i = 0, m = t.nw; i < m; i++)
        {
            if (wy[i] >= H) continue;
            float x = wx[i] - ox, z = wz[i] - oz, p = x * ca + z * sa, q = z * ca - x * sa, w = x * px + z * pz;
            if (p < a0) a0 = p; if (p > a1) a1 = p;
            if (q < b0) b0 = q; if (q > b1) b1 = q;
            if (w < w0) w0 = w; if (w > w1) w1 = w;
        }
        float d = t.spacing, s1 = a1 >= a0 ? a1 - a0 + d : d, s2 = b1 >= b0 ? b1 - b0 + d : d, more = cell / Sub(cell) - d;
        float covered = share * cell * cell, full = (s1 + more) * (s2 + more), area = s1 * s2 * Mathf.Min(1, covered / full), b = Mathf.Max(Mathf.Min(s1, s2), 0.01f);
        if (moves && w1 >= w0) t.width = w1 - w0 + d; else if (!t.was) t.width = Mathf.Max(s1, s2);

        float floor = Mathf.Min(F, t.refLevel), whole = Mathf.Clamp01(1 + sunk / 0.003f), zA = Mathf.Max(0, A - lowest), lA = Mathf.Max(0, A - AF), f = Mathf.Min(1, dt / AheadTime);
        if (!t.was) { t.zAhead = zA; t.looseAhead = lA; t.open = open; }
        else { t.zAhead += (zA - t.zAhead) * f; t.looseAhead += (lA - t.looseAhead) * f; t.open += (open - t.open) * f; }
        float deep = Mathf.Max(0, H - lowest), sides = 2 * (s1 + s2) * deep, bearing = 0, drag = 0, pull = 0.5f;
        // Where two soils meet under it, each carries its share: by the one under its middle, the force would jump from sand's to hardpack's and back.
        Soils(t, g);
        for (int s = 0; s < soils.Count; s++)
        {
            g = soils[s];
            // Bearing (Bekker): intact soil under the floor; the loose layer and the crust over it count as the depth of intact soil that presses the same.
            float k = (g.kc / b + g.kphi) * 1000f, n = Mathf.Max(g.n, 0.3f), kl = (LooseKc / b + LooseKphi) * 1000f;
            float Loose(float z) => z <= 0 ? 0 : Mathf.Min(kl * Mathf.Pow(z, LooseN), k * Mathf.Pow(z, n));
            float over = Mathf.Pow(Loose(t.refLevel - floor) / k, 1 / n) + Mathf.Pow(g.crustStrength * 1000f / k, 1 / n) * whole, sum = 0, part = 0;
            for (int a = 0; a < t.n; a++)
            {
                if (soils.Count > 1 && soilOf[a] != s) continue;
                part += t.c[a];
                sum += t.c[a] * (t.y[a] >= floor ? Loose(t.refLevel - t.y[a]) : k * Mathf.Pow(floor - t.y[a] + over, n));
            }
            bearing += sum / share * area;

            // Drag: passive earth pressure over the depth ahead, with a wedge of soil up to 3x as wide as the tool (ESTIMATE). Spoil has little cohesion.
            float zz = t.zAhead, l = Mathf.Min(zz, t.looseAhead), Kp = g.Kp, gam = g.density * 9.81f, co = g.cohesion * 1000f, wide = Mathf.Max(t.width, 1e-3f), of = soils.Count > 1 ? part / share : 1;
            drag += of * t.open * wide * (1 + Mathf.Min(zz / wide, 2)) * (0.5f * gam * zz * zz * Kp + 2 * Mathf.Sqrt(Kp) * (Mathf.Min(co, LooseCohesion * 1000f) * l + co * (zz - l)));

            // Pulling out: the sides stick (a fifth of the cohesion, ESTIMATE) and rub (earth pressure at rest ~ half the weight above, 2/3 of phi).
            pull += of * sides * (0.2f * co + 0.25f * gam * deep * Mathf.Tan(g.frictionAngle * Mathf.Deg2Rad * 2 / 3));
        }
        g = soils[0];

        t.Soil.inSoil = true; t.Soil.ground = g; t.Soil.level = H; t.Soil.ahead = A; t.Soil.lowest = lowest; t.Soil.velocity = v;
        t.Soil.bearing = bearing * BearingScale; t.Soil.drag = drag * DragScale; t.Soil.pullOut = pull; t.Soil.area = area; t.Soil.width = t.width;
    }

    readonly List<GroundSpec> soils = new List<GroundSpec>(); int[] soilOf = new int[256];

    // The soils under the tool, the one under its middle first, and which one each of its cells is (only filled in if there is more than one).
    void Soils(SoilTool t, GroundSpec mid)
    {
        soils.Clear(); soils.Add(mid);
        float cell = field.cell; bool same = true;
        for (int k = 0; k < 4 && same; k++)
            same = At(k % 2 == 0 ? t.i0 : t.i1, k < 2 ? t.j0 : t.j1) == mid;
        if (same) return;
        if (soilOf.Length < t.n) soilOf = new int[2 * t.n];
        for (int a = 0; a < t.n; a++)
        {
            var g = At(patch.ix0 + t.cell[a] % nx, patch.iz0 + t.cell[a] / nx);
            int s = soils.IndexOf(g);
            if (s < 0) { s = soils.Count; soils.Add(g); }
            soilOf[a] = s;
        }
        // rock (no soil to carry anything here: its collider does) counts as the soil beside it
        GroundSpec At(int i, int j) { float x = (i + 0.5f) * cell, z = (j + 0.5f) * cell; var g = field.BaseAt(x, z)?.SpecAt(x, z); return g != null && g.deformable ? g : mid; }
    }

    // Rule 4, on the cells of the box and then wherever soil moved. Every pass works on the heights before it (no direction is favoured).
    unsafe Box Slump(GroundSpec g, Box scan)
    {
        float ti = Mathf.Tan(g.reposeAngle * Mathf.Deg2Rad) * field.cell, ts = Mathf.Tan(g.spoilAngle * Mathf.Deg2Rad) * field.cell;
        int need = Math.Max(nx, nz) + 2;
        if (qNow.Length < need) qNow = new float[need + 32];
        Box moving = Box.None; int passes = 0;
        fixed (float* h = patch.h, fl = patch.fl, pb = patch.b, sy = patch.sy, mark = patch.mark, cl = ceil, q = qNow)
        {
            var grid = new Kernels.Grid { h = h, fl = fl, b = pb, sy = sy, mark = mark, ceil = cl, q = q, nx = nx, nz = nz };
            if (UseBurst) Kernels.Slump(ref grid, ref scan, ti, ts, ref moving, ref passes);
            else Kernels.SlumpManaged(ref grid, ref scan, ti, ts, ref moving, ref passes);
        }
        Passes += passes;
        return moving;
    }

    /// <summary>False = the hot loops run as plain C# (Mono), as before Burst: <c>--no-burst</c>, or to compare. With Burst switched off
    /// (<c>--burst-disable-compilation</c>, or a platform it can't build for) the same code runs as plain C# either way.</summary>
    static bool said;
    public static bool UseBurst = Array.IndexOf(Environment.GetCommandLineArgs(), "--no-burst") < 0;

    /// <summary>The hot loops, on pinned arrays, compiled by Burst (<c>com.unity.burst</c>). Strict float mode: the same results as the
    /// plain C# to the bit (ToolRig).</summary>
    [BurstCompile]
    internal static unsafe class Kernels
    {
        public struct Grid
        {
            public float* h, fl, b, sy, mark, ceil, q;
            public int nx, nz;
        }

        [BurstCompile(FloatMode = FloatMode.Strict, FloatPrecision = FloatPrecision.Standard, CompileSynchronously = true)]
        public static void Slump(ref Grid g, ref Box scan, float ti, float ts, ref Box moving, ref int passes) => SlumpCore(ref g, scan, ti, ts, ref moving, ref passes);

        public static void SlumpManaged(ref Grid g, ref Box scan, float ti, float ts, ref Box moving, ref int passes) => SlumpCore(ref g, scan, ti, ts, ref moving, ref passes);

        static void SlumpCore(ref Grid g, Box scan, float ti, float ts, ref Box moving, ref int passes)
        {
            moving = Box.None;
            for (int p = 0; p < MaxPasses; p++)
            {
                passes++;
                var touched = Box.None; moving = Box.None;
                float a = Pass(ref g, scan, ti, ts, true, ref touched, ref moving), b = Pass(ref g, scan, ti, ts, false, ref touched, ref moving);
                float most = a > b ? a : b;
                if (most < Settled) break;
                scan = touched;
            }
        }

        public struct Pose { public float m00, m01, m02, m10, m11, m12, m20, m21, m22, px, py, pz, top; }
        public struct Span { public int n; public float x0, x1, z0, z1; }

        // Dip: the tool's points (its frame) to the world, those under top kept, and their bounds. Sums in double, as Mono works them out.
        [BurstCompile(FloatMode = FloatMode.Strict, FloatPrecision = FloatPrecision.Standard, CompileSynchronously = true)]
        public static void Dip(float* lx, float* ly, float* lz, int count, ref Pose p, float* wx, float* wy, float* wz, ref Span s) => DipCore(lx, ly, lz, count, ref p, wx, wy, wz, ref s);
        public static void DipManaged(float* lx, float* ly, float* lz, int count, ref Pose p, float* wx, float* wy, float* wz, ref Span s) => DipCore(lx, ly, lz, count, ref p, wx, wy, wz, ref s);
        static void DipCore(float* lx, float* ly, float* lz, int count, ref Pose p, float* wx, float* wy, float* wz, ref Span s)
        {
            float x0 = float.MaxValue, x1 = float.MinValue, z0 = float.MaxValue, z1 = float.MinValue, top = p.top;
            double m00 = p.m00, m01 = p.m01, m02 = p.m02, m10 = p.m10, m11 = p.m11, m12 = p.m12, m20 = p.m20, m21 = p.m21, m22 = p.m22;
            int n = 0;
            for (int i = 0; i < count; i++)
            {
                float a = lx[i], b = ly[i], c = lz[i], y = (float)(m10 * a + m11 * b + m12 * c + p.py);
                if (y >= top) continue;
                float x = (float)(m00 * a + m01 * b + m02 * c + p.px), z = (float)(m20 * a + m21 * b + m22 * c + p.pz);
                wx[n] = x; wy[n] = y; wz[n] = z; n++;
                if (x < x0) x0 = x; if (x > x1) x1 = x;
                if (z < z0) z0 = z; if (z > z1) z1 = z;
            }
            s.n = n; s.x0 = x0; s.x1 = x1; s.z0 = z0; s.z1 = z1;
        }

        // Cover: the lowest point in each sub-cell (sw x sh of them, float.MaxValue = none).
        [BurstCompile(FloatMode = FloatMode.Strict, FloatPrecision = FloatPrecision.Standard, CompileSynchronously = true)]
        public static void Bin(float* wx, float* wy, float* wz, int count, float x0, float z0, float inv, int sw, int sh, float* low) => BinCore(wx, wy, wz, count, x0, z0, inv, sw, sh, low);
        public static void BinManaged(float* wx, float* wy, float* wz, int count, float x0, float z0, float inv, int sw, int sh, float* low) => BinCore(wx, wy, wz, count, x0, z0, inv, sw, sh, low);
        static void BinCore(float* wx, float* wy, float* wz, int count, float x0, float z0, float inv, int sw, int sh, float* low)
        {
            for (int k = 0; k < sw * sh; k++) low[k] = float.MaxValue;
            for (int i = 0; i < count; i++)
            {
                int a = (int)(((double)wx[i] - x0) * inv), b = (int)(((double)wz[i] - z0) * inv);
                if (a < 0) a = 0; else if (a >= sw) a = sw - 1;
                if (b < 0) b = 0; else if (b >= sh) b = sh - 1;
                int k = b * sw + a;
                float y = wy[i];
                if (y < low[k]) low[k] = y;
            }
        }

        // Flows between neighbours along x (or z) for all pairs with one end in the box. Returns the largest, m.
        static float Pass(ref Grid g, Box scan, float ti, float ts, bool alongX, ref Box touched, ref Box moving)
        {
            float* ph = g.h, pf = g.fl, qNow = g.q, mark = g.mark;
            int nx = g.nx, nz = g.nz;
            int i0 = Math.Max(0, scan.i0 - 1), j0 = Math.Max(0, scan.j0 - 1), i1 = Math.Min(nx - 1, scan.i1 + 1), j1 = Math.Min(nz - 1, scan.j1 + 1);
            int step = alongX ? 1 : nx, rows = alongX ? j1 - j0 + 1 : i1 - i0 + 1, len = alongX ? i1 - i0 : j1 - j0;       // len pairs per row
            float least = ti < ts ? ti : ts, most = 0;
            for (int r = 0; r < rows; r++)
            {
                int start = alongX ? (j0 + r) * nx + i0 : j0 * nx + i0 + r;
                bool any = false;
                float here = ph[start];
                for (int a = 0, k = start; a < len; a++, k += step)
                {
                    float there = ph[k + step], df = here - there;
                    here = there;
                    if (df <= least && df >= -least) { qNow[a] = 0; continue; }
                    float q = Flow(ref g, k, k + step, df, ti, ts);
                    qNow[a] = q; any |= q != 0;
                }
                if (!any) continue;
                for (int a = 0, k = start; a < len; a++, k += step)
                {
                    float q = qNow[a];
                    if (q == 0) continue;
                    int o = k + step;
                    ph[k] -= q; ph[o] += q;
                    int hi = q > 0 ? k : o, lo = q > 0 ? o : k;
                    if (pf[hi] > ph[hi]) pf[hi] = ph[hi];
                    if (mark[hi] < 0.6f) mark[hi] = 0.6f;
                    Spoil(ref g, lo);
                    float m = q > 0 ? q : -q;
                    if (m > most) most = m;
                    int i = k % nx, j = k / nx, i2 = o % nx, j2 = o / nx;
                    touched.Add(i, j); touched.Add(i2, j2);
                    if (m > Still) { moving.Add(i, j); moving.Add(i2, j2); }
                }
            }
            return most;
        }

        // What slides from k to o (negative: from o to k), m.
        static float Flow(ref Grid g, int k, int o, float df, float ti, float ts)
        {
            int hi = df > 0 ? k : o, lo = df > 0 ? o : k;
            float* mark = g.mark, sy = g.sy, pb = g.b;
            if ((mark[hi] <= 0.4f && mark[lo] <= 0.4f) || sy[hi] >= SoilField.RockYield || sy[lo] >= SoilField.RockYield) return 0;
            float diff = df > 0 ? df : -df, layer = g.h[hi] - g.fl[hi], keep = layer > 1e-4f ? ts : ti;
            float natural = pb[hi] - pb[lo]; if (natural > keep) keep = natural;        // ground that always was this steep stays
            if (diff <= keep) return 0;
            float q = (float)(SlideShare * ((double)diff - keep)), room = g.ceil[lo] - g.h[lo];      // as Mono works it out (in double): the same bits
            if (layer > 1e-4f && q > layer) q = layer;
            if (q > room) q = room;
            return q < 1e-6f ? 0 : df > 0 ? q : -q;
        }

        // A cell that got loose soil (as ToolSoil.Spoil).
        static void Spoil(ref Grid g, int k)
        {
            float layer = g.h[k] - g.fl[k];
            float mk = layer > 1e-3f ? 1f : 0.5f;
            if (g.mark[k] < mk) g.mark[k] = mk;
            if (layer > 1e-3f) g.sy[k] = 0;
        }
    }
}
