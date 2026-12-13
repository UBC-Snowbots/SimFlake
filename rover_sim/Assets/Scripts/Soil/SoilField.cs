using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>Where the soil sits before any wheel touched it: a Unity Terrain (<see cref="SoilTerrain"/>) or a test plane.</summary>
public interface ISoilBase
{
    bool Contains(float x, float z);
    /// <summary>World height (m) of the undisturbed surface, without small-scale relief.</summary>
    float BaseHeight(float x, float z);
    GroundSpec SpecAt(float x, float z);
    /// <summary>Amplitudes (m) of the small-scale relief at a point.</summary>
    void Roughness(float x, float z, out float fine, out float coarse);
}

/// <summary>
/// Tileable band-limited noise shared by physics (array) and the terrain shader (texture), so wheels feel exactly the
/// bumps you see. Two uses of the same map: fine (clods, pebbles) and coarse (undulations).
/// </summary>
public static class SoilNoise
{
    public const int N = 256;
    public const float FineLength = 2.56f;     // m per repeat: 1 cm texels, features 15-20 cm
    public const float CoarseLength = 9.47f;   // m per repeat: 3.7 cm texels, features 0.3-1 m
    /// <summary>Scales all relief (0 = perfectly smooth ground). Set before the soil grid is built (SoilWorld does).</summary>
    public static float Scale = 1f;
    static float[] map;
    static Texture2D tex;

    public static float[] Map
    {
        get
        {
            if (map != null) return map;
            var rnd = new System.Random(20270531);
            var a = new float[N * N];
            var b = new float[N * N];
            for (int i = 0; i < a.Length; i++) a[i] = (float)rnd.NextDouble() * 2f - 1f;
            // Blurred white noise, no sharp grit: bumps shorter than a tyre's contact patch are swallowed by the rubber
            // in reality, but would make a wheel hop here (1.5 mm bumps 3 cm apart at 1 m/s need > 2 g to follow).
            // Fine visual grain is the terrain layers' normal maps' job.
            var lo = Blur(a, b, 3, 3);
            map = new float[N * N];
            float peak = 0;
            for (int i = 0; i < map.Length; i++) peak = Mathf.Max(peak, Mathf.Abs(lo[i]));
            for (int i = 0; i < map.Length; i++) map[i] = lo[i] / peak;
            return map;
        }
    }

    static float[] Blur(float[] src, float[] tmp, int radius, int passes)
    {
        float[] a = src, b = tmp;
        for (int p = 0; p < passes; p++)
        {
            for (int y = 0; y < N; y++) for (int x = 0; x < N; x++)
            {
                float s = 0;
                for (int k = -radius; k <= radius; k++) s += a[y * N + ((x + k) & (N - 1))];
                b[y * N + x] = s;
            }
            for (int y = 0; y < N; y++) for (int x = 0; x < N; x++)
            {
                float s = 0;
                for (int k = -radius; k <= radius; k++) s += b[((y + k) & (N - 1)) * N + x];
                a[y * N + x] = s;
            }
        }
        return a;
    }

    /// <summary>Bilinear, wrapping; u,v in repeats. Matches a Repeat/Bilinear texture lookup.</summary>
    public static float Sample(float u, float v)
    {
        var m = Map;
        float fx = u * N - 0.5f, fy = v * N - 0.5f;
        int x0 = Mathf.FloorToInt(fx), y0 = Mathf.FloorToInt(fy);
        float tx = fx - x0, ty = fy - y0;
        int x1 = (x0 + 1) & (N - 1), y1 = (y0 + 1) & (N - 1);
        x0 &= N - 1; y0 &= N - 1;
        float a = m[y0 * N + x0], b = m[y0 * N + x1], c = m[y1 * N + x0], d = m[y1 * N + x1];
        return (a + (b - a) * tx) * (1 - ty) + (c + (d - c) * tx) * ty;
    }

    public static float Relief(float x, float z, float fine, float coarse)
    {
        float r = 0;
        if (fine > 0) r += fine * Sample(x / FineLength, z / FineLength);
        if (coarse > 0) r += coarse * Sample(x / CoarseLength + 0.37f, z / CoarseLength + 0.11f);
        return r * Scale;
    }

    public static Texture2D Texture
    {
        get
        {
            if (tex != null) return tex;
            tex = new Texture2D(N, N, TextureFormat.RFloat, false, true) { name = "SoilNoise", wrapMode = TextureWrapMode.Repeat, filterMode = FilterMode.Bilinear, hideFlags = HideFlags.HideAndDontSave };
            tex.SetPixelData(Map, 0);
            tex.Apply(false, true);
            return tex;
        }
    }
}

/// <summary>
/// The deformable soil surface: a fine height grid stored as sparse tiles (only where a wheel has been), on top of an
/// <see cref="ISoilBase"/>. Per cell: the undisturbed height (base + relief, cached), how far it has been pushed down or
/// piled up, the highest pressure it has carried (soil that was pressed once is firmer the second time: wheels
/// following in a rut sink less), and a "disturbed" mark for the shader.
/// Cell (ix, iz) is centred on ((ix + 0.5) cell, (iz + 0.5) cell) in world x/z.
/// </summary>
public class SoilField
{
    public const int TileShift = 6, TileSize = 1 << TileShift, TileMask = TileSize - 1;

    public class Tile
    {
        public int tx, tz;
        public float[] b = new float[TileSize * TileSize];     // undisturbed height, m (world)
        public float[] d = new float[TileSize * TileSize];     // deformation, m (+ up)
        public float[] sy = new float[TileSize * TileSize];    // yield pressure, Pa
        public float[] mark = new float[TileSize * TileSize];  // 0..1 disturbed
        public int[] rid;                                       // which rock a rock cell belongs to (null = no rock in this tile)
        /// <summary>Deformation (m) of the lowest level the soil was ever pressed or dug to: above it lies loose spoil. Made when a tool
        /// (<see cref="ToolSoil"/>) first leaves spoil in the tile; until then, and wherever the surface is lower now, it is min(0, d)
        /// (wheels and boots don't keep it up to date: what they pile up counts as firm until a tool digs there).</summary>
        public float[] floor;
        public bool gpuDirty, touched;
        public int lastUsed;
        public ISoilBase soil;
    }

    public readonly float cell;
    public int maxTiles = 6000;

    /// <summary>Yield pressure of a cell that is rock (an embedded stone): nothing presses it down, digs it or slumps it.</summary>
    public const float RockYield = 5e6f;
    public static bool IsRock(float yieldPressure) => yieldPressure >= RockYield;
    /// <summary>Soil banked round a stamped stone: its edge is spread over this width (m), and at least 2 cells (a one-cell
    /// step makes wheels hop; a width in cells would make the presets disagree).</summary>
    public const float RockRimWidth = 0.02f;
    int RockRim => Mathf.Max(2, Mathf.CeilToInt(RockRimWidth / cell));

    /// <summary>Hard things embedded in the ground (<see cref="StoneField"/>): their colliders are stamped into the grid.</summary>
    public interface IRockSource
    {
        /// <summary>Colliders of the stamped rocks whose bounds overlap [x0, x1] x [z0, z1] (world, m).</summary>
        void Overlapping(float x0, float z0, float x1, float z1, List<Collider> into);
        /// <summary>A wheel pressed this rock dz (m) further into the soil: move its object down (the grid already follows).</summary>
        void Sunk(Collider c, float dz);
        /// <summary>A loose rock was pushed sideways harder than the soil holds it (force on it, N): let it go (it has been
        /// taken out of the grid already, leaving its dent).</summary>
        void Freed(Collider c, Vector3 push);
    }
    /// <summary>Asked for rocks whenever a tile is created. Rocks that appear later are added with <see cref="AddRock"/>.</summary>
    public IRockSource rocks;
    readonly List<Collider> rockList = new List<Collider>();
    float[] rockTop = new float[0];

    /// <summary>
    /// A stamped rock as a rigid footing in the soil. Wheels pressing on its cells push it down: the soil under it gives
    /// way by the same Bekker law as under a tyre (<c>p = (kc/b + kphi) z^n</c>, b = the rock's width, p = the wheels' push
    /// + its own weight over its footprint), once p passes what that soil has carried (crust, or an earlier push). So a stone
    /// in sand is pressed in and pushes back only as hard as the sand under it holds; on hardpack it stays put.
    /// </summary>
    public class Rock
    {
        public Collider col;
        public int id;
        public float area, width;       // m², m: the footprint (its horizontal outline, what bears on the soil)
        public float carried;           // Pa the soil under it has carried
        public float sunk;              // m pressed in so far
        public float weight;            // N
        public Vector3 load;            // N on the rock from the wheels, this step
        public float k;                 // N/m: how fast that push falls as the rock gives way (tyre + its series spring)
        public GroundSpec spec;
        public bool stamped;            // in the grid; else a rock the wheels meet by rays (WheelSoilModel), not in the grid
        public bool loose;              // lying loose: pushed sideways hard enough, it comes free (IRockSource.Freed)
        // what stamping changed, to take it out again (a loose stone that comes free leaves its dent): cell, raise, old yield
        public readonly List<Saved> saved = new List<Saved>();
    }
    public struct Saved { public Tile t; public int k; public float raise, sy; }
    readonly Dictionary<Collider, Rock> rockOf = new Dictionary<Collider, Rock>();
    readonly Dictionary<int, Rock> rockById = new Dictionary<int, Rock>();
    readonly List<Rock> loaded = new List<Rock>();
    int nextRockId = 1;
    /// <summary>Rocks pushed into the soil since the grid was built, and how far in all (for logs and tests).</summary>
    public int RocksSunk { get; private set; }
    public float RockSinkTotal { get; private set; }
    public Rock RockOf(Collider c) => c != null && rockOf.TryGetValue(c, out var r) ? r : null;
    public int frame;
    public event Action<Tile> TileChanged;
    readonly Dictionary<long, Tile> tiles = new Dictionary<long, Tile>();
    readonly Func<float, float, ISoilBase> findBase;
    Tile lastTile; long lastKey = long.MinValue;

    public SoilField(float cellSize, Func<float, float, ISoilBase> findBase) { cell = cellSize; this.findBase = findBase; }

    public int TileCount => tiles.Count;
    public IEnumerable<Tile> Tiles => tiles.Values;
    static long Key(int tx, int tz) => ((long)tx << 32) ^ (uint)tz;

    public Tile Find(int tx, int tz)
    {
        long k = Key(tx, tz);
        if (k == lastKey) return lastTile;
        tiles.TryGetValue(k, out var t);
        if (t != null) { lastKey = k; lastTile = t; }
        return t;
    }

    Tile GetOrCreate(int tx, int tz)
    {
        var t = Find(tx, tz);
        if (t != null) { t.lastUsed = frame; return t; }
        float x0 = tx * TileSize * cell, z0 = tz * TileSize * cell;
        var soil = findBase(x0 + TileSize * cell * 0.5f, z0 + TileSize * cell * 0.5f);
        if (soil == null) return null;
        if (tiles.Count >= maxTiles) Evict();
        t = new Tile { tx = tx, tz = tz, soil = soil, lastUsed = frame };
        float crustKey = -1; GroundSpec spec = null; float crust = 0;
        for (int j = 0; j < TileSize; j++)
        {
            float z = z0 + (j + 0.5f) * cell;
            for (int i = 0; i < TileSize; i++)
            {
                float x = x0 + (i + 0.5f) * cell;
                soil.Roughness(x, z, out float rf, out float rc);
                t.b[j * TileSize + i] = soil.BaseHeight(x, z) + SoilNoise.Relief(x, z, rf, rc);
                if ((i & 15) == 0 && (j & 15) == 0)
                {
                    spec = soil.SpecAt(x, z);
                    crust = spec != null ? spec.crustStrength * 1000f : 0;
                    crustKey = crust;
                }
                t.sy[j * TileSize + i] = crust;
            }
        }
        if (rocks != null)
        {
            float m = (RockRim + 1) * cell, size = TileSize * cell;
            rockList.Clear();
            rocks.Overlapping(x0 - m, z0 - m, x0 + size + m, z0 + size + m, rockList);
            foreach (var c in rockList) if (c != null) StampRock(t, c);
        }
        tiles[Key(tx, tz)] = t;
        lastKey = Key(tx, tz); lastTile = t;
        return t;
    }

    /// <summary>Stamp a rock into the tiles that already exist (tiles made later ask <see cref="rocks"/> themselves).
    /// Main thread, outside the soil step. Transforms must be synced (Physics.SyncTransforms) since it raycasts the collider.
    /// carried: pressure (Pa) the soil under it has already carried (a stone that was pressed in before); weight in N.
    /// stamp = false: not in the grid, only a footing the wheels push into the soil through their rays (taller stones).</summary>
    public void AddRock(Collider c, float carried = 0, float weight = 0, bool stamp = true, bool loose = false)
    {
        if (c == null) return;
        var rock = Register(c);
        rock.loose = loose;
        if (weight > 0) rock.weight = weight;
        rock.carried = Mathf.Max(rock.carried, carried, rock.area > 0 ? rock.weight / rock.area : 0);
        rock.stamped = stamp;
        if (!stamp) return;
        var bb = c.bounds;
        float m = (RockRim + 1) * cell, size = TileSize * cell;
        int tx0 = Mathf.FloorToInt((bb.min.x - m) / size), tx1 = Mathf.FloorToInt((bb.max.x + m) / size);
        int tz0 = Mathf.FloorToInt((bb.min.z - m) / size), tz1 = Mathf.FloorToInt((bb.max.z + m) / size);
        for (int tz = tz0; tz <= tz1; tz++)
        for (int tx = tx0; tx <= tx1; tx++)
        {
            var t = Find(tx, tz);
            if (t == null || !StampRock(t, c) || !t.touched) continue;
            t.gpuDirty = true; TileChanged?.Invoke(t);
        }
    }

    /// <summary>Forget a rock (its object goes away). Its cells stay in the grid. Returns the pressure its soil had carried, to
    /// give back to <see cref="AddRock"/> when it returns.</summary>
    public float RemoveRock(Collider c, bool unstamp = false)
    {
        if (c == null || !rockOf.TryGetValue(c, out var r)) return 0;
        rockOf.Remove(c); rockById.Remove(r.id); loaded.Remove(r);
        if (unstamp) Unstamp(r);
        return r.carried;
    }

    // Take a rock out of the grid: its cells drop back to the soil it lay on, pressed in as far as it was (its dent), and
    // carry what it pressed; the fillet round it goes. Later changes (ruts, heaped soil) stay.
    void Unstamp(Rock r)
    {
        foreach (var sv in r.saved)
        {
            var t = sv.t;
            if (t.d == null) continue;          // tile evicted since
            bool mine = t.rid != null && t.rid[sv.k] == r.id;
            if (sv.sy >= 0 && !mine) continue;  // another rock has this cell now
            t.d[sv.k] -= sv.raise;
            if (mine)
            {
                t.d[sv.k] -= r.sunk;            // what it pressed under it
                t.sy[sv.k] = Mathf.Max(sv.sy, r.carried); t.rid[sv.k] = 0;
                if (t.mark[sv.k] < 0.35f) t.mark[sv.k] = 0.35f;
            }
            if (!t.gpuDirty) { t.gpuDirty = true; t.touched = true; TileChanged?.Invoke(t); }
        }
        r.saved.Clear();
    }

    Rock Register(Collider c)
    {
        if (rockOf.TryGetValue(c, out var r)) return r;
        r = new Rock { col = c, id = nextRockId++ };
        // footprint: one ray straight down per cell over its bounds
        var bb = c.bounds;
        int ra = Mathf.FloorToInt(bb.min.x / cell), rb = Mathf.FloorToInt(bb.max.x / cell);
        int rc = Mathf.FloorToInt(bb.min.z / cell), rd = Mathf.FloorToInt(bb.max.z / cell);
        float yTop = bb.max.y + 0.05f, len = bb.size.y + 0.1f;
        int hits = 0;
        for (int iz = rc; iz <= rd; iz++)
        for (int ix = ra; ix <= rb; ix++)
            if (c.Raycast(new Ray(new Vector3((ix + 0.5f) * cell, yTop, (iz + 0.5f) * cell), Vector3.down), out _, len)) hits++;
        r.area = Mathf.Max(hits, 1) * cell * cell;
        r.width = Mathf.Sqrt(r.area);
        var soil = findBase(bb.center.x, bb.center.z);
        r.spec = soil != null ? soil.SpecAt(bb.center.x, bb.center.z) : null;
        // a stone of rock (2300 kg/m3) about half as tall as it is wide, until the owner says otherwise
        r.weight = 2300f * 9.81f * 0.5f * bb.size.x * bb.size.z * bb.size.y;
        r.carried = Mathf.Max(r.spec != null ? r.spec.crustStrength * 1000f : 0, r.weight / r.area);
        rockOf[c] = r; rockById[r.id] = r;
        return r;
    }

    /// <summary>A wheel's push on a rock this step (force on the rock, N; k = how fast it falls per metre the rock gives way).
    /// Main thread (the wheel's End phase).</summary>
    public void AddRockLoad(int id, Vector3 f, float k)
    {
        if (!rockById.TryGetValue(id, out var r)) return;
        if (r.load == Vector3.zero && r.k == 0) loaded.Add(r);
        r.load += f; r.k += k;
    }

    /// <summary>Off = stamped rocks never sink (as before; for comparisons: rig -stone-fixed).</summary>
    public static bool RockSinking = true;

    /// <summary>
    /// After all wheels' contacts this step: rocks pushed harder than their soil has carried sink to where Bekker's law
    /// carries the push (plastic, like the soil under a tyre: it doesn't spring back). The soil they push aside heaps up
    /// round them. Main thread.
    /// </summary>
    public void SettleRocks()
    {
        for (int i = 0; i < loaded.Count; i++)
        {
            var r = loaded[i];
            float down = -r.load.y, k = r.k;
            Vector3 push = r.load;
            r.load = Vector3.zero; r.k = 0;
            if (r.loose && r.col != null && rocks != null && r.spec != null)
            {
                // held by friction on the soil under it and, once pressed in, by the soil in front of it (passive pressure)
                float z = r.sunk, gam = r.spec.density * 9.81f, Kp = r.spec.Kp;
                float hold = r.spec.TanPhi * Mathf.Max(down + r.weight, 0) + r.width * (0.5f * gam * z * z * Kp + 2f * r.spec.cohesion * 1000f * z * Mathf.Sqrt(Kp));
                if (new Vector2(push.x, push.z).magnitude > hold)
                {
                    var col = r.col;
                    RemoveRock(col, unstamp: true);     // (also takes it off this list)
                    i--;
                    rocks.Freed(col, push);
                    continue;
                }
            }
            if (!RockSinking || down <= 0 || r.col == null || r.spec == null || !r.spec.deformable) continue;
            float F0 = down + r.weight;
            if (F0 <= r.carried * r.area) continue;
            // The push eases off as the rock gives way (F0 - k dz); the soil under it carries A ks z^n. Sink to where the two
            // meet (the same balance as the tyre against soil in WheelSoilModel.Press), not to what the full push would need.
            float en = Mathf.Max(r.spec.n, 0.3f), ks = r.spec.Stiffness(r.width), aks = r.area * ks;
            float z0 = MathF.Pow(r.carried / ks, 1f / en);
            float lo = 0, hi = MathF.Pow(F0 / aks, 1f / en) - z0;
            for (int it = 0; it < 24; it++)
            {
                float mid = 0.5f * (lo + hi);
                if (F0 - k * mid > aks * MathF.Pow(z0 + mid, en)) lo = mid; else hi = mid;
            }
            float dz = 0.5f * (lo + hi);
            r.carried = ks * MathF.Pow(z0 + dz, en);
            if (dz < 1e-5f) continue;
            Lower(r, dz);
        }
        loaded.Clear();
    }

    bool CellAt(int ix, int iz, out Tile t, out int k)
    {
        t = Find(ix >> TileShift, iz >> TileShift);
        k = (iz & TileMask) * TileSize + (ix & TileMask);
        return t != null && t.d != null;
    }

    bool[] lowerMask = new bool[0];

    void Lower(Rock r, float dz)
    {
        if (!r.stamped)
        {
            // not in the grid: only the object moves (the soil round it is not tracked)
            r.sunk += dz; RocksSunk += r.sunk == dz ? 1 : 0; RockSinkTotal += dz;
            rocks?.Sunk(r.col, dz);
            return;
        }
        var bb = r.col.bounds;
        int R = RockRim;
        int i0 = Mathf.FloorToInt(bb.min.x / cell) - R, i1 = Mathf.FloorToInt(bb.max.x / cell) + R;
        int j0 = Mathf.FloorToInt(bb.min.z / cell) - R, j1 = Mathf.FloorToInt(bb.max.z / cell) + R;
        int w = i1 - i0 + 1, h = j1 - j0 + 1;
        if (lowerMask.Length < w * h) lowerMask = new bool[w * h];
        int nRock = 0;
        for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++)
        {
            bool isR = CellAt(i0 + i, j0 + j, out var t, out int k) && t.rid != null && t.rid[k] == r.id;
            lowerMask[j * w + i] = isR;
            if (!isR) continue;
            t.d[k] -= dz; nRock++;
            t.gpuDirty = true; t.touched = true;
        }
        if (nRock == 0) return;
        // the soil it pushes aside heaps up round it (part of it is compacted, as under a wheel)
        float vol = nRock * cell * cell * dz * (1f - r.spec.compaction);
        int nRing = 0;
        for (int pass = 0; pass < 2; pass++)
        for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++)
        {
            if (lowerMask[j * w + i]) continue;
            bool near = false;
            for (int dj = -R; dj <= R && !near; dj++)
            {
                int jj = j + dj; if (jj < 0 || jj >= h) continue;
                for (int di = -R; di <= R; di++) { int ii = i + di; if (ii >= 0 && ii < w && lowerMask[jj * w + ii]) { near = true; break; } }
            }
            if (!near || !CellAt(i0 + i, j0 + j, out var t, out int k) || IsRock(t.sy[k])) continue;
            if (pass == 0) { nRing++; continue; }
            t.d[k] += vol / (nRing * cell * cell);
            if (t.mark[k] < 0.5f) t.mark[k] = 0.5f;
            t.gpuDirty = true; t.touched = true;
        }
        // tell the renderer once per tile
        for (int tz = j0 >> TileShift; tz <= j1 >> TileShift; tz++)
        for (int tx = i0 >> TileShift; tx <= i1 >> TileShift; tx++)
        {
            var t = Find(tx, tz);
            if (t != null && t.gpuDirty) TileChanged?.Invoke(t);
        }
        r.sunk += dz;
        RocksSunk += r.sunk == dz ? 1 : 0; RockSinkTotal += dz;
        rocks?.Sunk(r.col, dz);
    }

    /// <summary>
    /// Raise the cells under a rock to its top (rays straight down onto its collider, so wheels meet exactly the shape the
    /// lidar and cameras see) and make them rock (<see cref="RockYield"/>). Cells around it get a fillet of soil, the
    /// edge spread over <see cref="RockRim"/> cells. Where the rock's top is below the soil surface (its buried part)
    /// nothing changes. Returns true if any cell changed.
    /// </summary>
    bool StampRock(Tile t, Collider c)
    {
        var rock = Register(c);
        rock.stamped = true;
        var bb = c.bounds;
        int R = RockRim;
        // the rock's cells (world indices), and the part of the tile they can affect
        int ra = Mathf.FloorToInt(bb.min.x / cell), rb = Mathf.FloorToInt(bb.max.x / cell);
        int rc = Mathf.FloorToInt(bb.min.z / cell), rd = Mathf.FloorToInt(bb.max.z / cell);
        int bx = t.tx * TileSize, bz = t.tz * TileSize;
        int i0 = Mathf.Max(ra - R, bx), i1 = Mathf.Min(rb + R, bx + TileSize - 1);
        int j0 = Mathf.Max(rc - R, bz), j1 = Mathf.Min(rd + R, bz + TileSize - 1);
        if (i0 > i1 || j0 > j1) return false;
        // rock tops on the window [i0 - R, i1 + R] x [j0 - R, j1 + R] clipped to the rock (NaN = no rock there)
        int wa = Mathf.Max(i0 - R, ra), wb = Mathf.Min(i1 + R, rb), wc = Mathf.Max(j0 - R, rc), wd = Mathf.Min(j1 + R, rd);
        if (wa > wb || wc > wd) return false;
        int wn = wb - wa + 1, wm = wd - wc + 1;
        if (rockTop.Length < wn * wm) rockTop = new float[wn * wm];
        float yTop = bb.max.y + 0.05f, len = bb.size.y + 0.1f;
        bool any = false;
        for (int j = 0; j < wm; j++)
        for (int i = 0; i < wn; i++)
        {
            var ray = new Ray(new Vector3((wa + i + 0.5f) * cell, yTop, (wc + j + 0.5f) * cell), Vector3.down);
            bool hit = c.Raycast(ray, out var h, len);
            rockTop[j * wn + i] = hit ? h.point.y : float.NaN;
            any |= hit;
        }
        if (!any) return false;
        bool changed = false;
        float reach = R + 1f;
        for (int iz = j0; iz <= j1; iz++)
        for (int ix = i0; ix <= i1; ix++)
        {
            int k = (iz - bz) * TileSize + (ix - bx);
            float s = t.b[k] + t.d[k];
            if (ix >= wa && ix <= wb && iz >= wc && iz <= wd)
            {
                float top = rockTop[(iz - wc) * wn + (ix - wa)];
                if (!float.IsNaN(top))
                {
                    if (top > s) { rock.saved.Add(new Saved { t = t, k = k, raise = top - s, sy = t.sy[k] }); t.d[k] = top - t.b[k]; t.sy[k] = RockYield; changed = true; }
                    else if (!IsRock(t.sy[k]) || top < s - 0.003f) continue;      // its buried part
                    t.rid ??= new int[TileSize * TileSize];
                    t.rid[k] = rock.id;         // (a stone that comes back takes its cells again)
                    continue;
                }
            }
            if (IsRock(t.sy[k])) continue;
            // fillet: soil leaning on the rock's edge, falling off linearly over R cells
            float best = s;
            for (int dj = -R; dj <= R; dj++)
            {
                int jz = iz + dj;
                if (jz < wc || jz > wd) continue;
                for (int di = -R; di <= R; di++)
                {
                    int ix2 = ix + di;
                    if (ix2 < wa || ix2 > wb) continue;
                    float top = rockTop[(jz - wc) * wn + (ix2 - wa)];
                    if (float.IsNaN(top) || top <= s) continue;
                    float dist = Mathf.Sqrt(di * di + dj * dj);
                    if (dist >= reach) continue;
                    float hgt = s + (top - s) * (1f - dist / reach);
                    if (hgt > best) best = hgt;
                }
            }
            if (best > s + 1e-5f) { rock.saved.Add(new Saved { t = t, k = k, raise = best - s, sy = -1 }); t.d[k] = best - t.b[k]; changed = true; }
        }
        return changed;
    }

    void Evict()
    {
        var old = new List<Tile>(tiles.Values);
        old.Sort((a, b) => a.lastUsed.CompareTo(b.lastUsed));
        for (int i = 0; i < old.Count / 8; i++)
        {
            tiles.Remove(Key(old[i].tx, old[i].tz));
            old[i].d = null;   // marks it dead for the renderer
            TileChanged?.Invoke(old[i]);
        }
        lastKey = long.MinValue; lastTile = null;
    }

    public void Clear()
    {
        foreach (var t in tiles.Values) { t.d = null; TileChanged?.Invoke(t); }
        tiles.Clear(); lastKey = long.MinValue; lastTile = null;
    }

    /// <summary>Multiplayer client: the host's deformation and disturbance of one tile (made here if needed). False off the soil.</summary>
    public bool NetSetTile(int tx, int tz, float[] d, float[] mark)
    {
        var t = GetOrCreate(tx, tz);
        if (t == null || t.d == null) return false;
        Array.Copy(d, t.d, Math.Min(d.Length, t.d.Length));
        Array.Copy(mark, t.mark, Math.Min(mark.Length, t.mark.Length));
        t.gpuDirty = true; t.touched = true;
        TileChanged?.Invoke(t);
        return true;
    }

    /// <summary>A rectangular working copy of the grid around a wheel.</summary>
    public class Patch
    {
        public int ix0, iz0, nx, nz;
        public float[] b, h, sy, mark;     // h = b + d (current surface)
        public int[] rid;                  // rock id of rock cells (see Rock), 0 = soil
        public float[] h0, sy0, mark0;     // as fetched: only cells that changed are written back
        public bool valid, modified;
        public float maxH, minH;
        /// <summary>Set by who needs it (tools): <see cref="fl"/> = height of the lowest level reached so far, fetched and stored too. All
        /// heights in the patch (b, h, fl, maxH, minH) are then over <see cref="y0"/>, not over the world's origin: tens of metres up,
        /// float rounding would lose a few cm³ of the soil that is moved about.</summary>
        public bool withFloor;
        public float y0;
        public float[] fl, fl0;
        public void Ensure(int n)
        {
            if (b != null && b.Length >= n) return;
            b = new float[n]; h = new float[n]; sy = new float[n]; mark = new float[n]; rid = new int[n];
            h0 = new float[n]; sy0 = new float[n]; mark0 = new float[n];
            if (withFloor) { fl = new float[n]; fl0 = new float[n]; }
        }
    }

    public int CellIndex(float x) => Mathf.FloorToInt(x / cell);

    /// <summary>Copy cells [ix0, ix0+nx) x [iz0, iz0+nz) into the patch. False if any part has no soil under it.</summary>
    public bool Fetch(Patch p, int ix0, int iz0, int nx, int nz)
    {
        p.ix0 = ix0; p.iz0 = iz0; p.nx = nx; p.nz = nz; p.modified = false; p.valid = false;
        p.Ensure(nx * nz);
        bool first = p.withFloor; p.y0 = 0;
        float maxH = float.MinValue, minH = float.MaxValue;
        for (int j = 0; j < nz; j++)
        {
            int iz = iz0 + j, tz = iz >> TileShift, lz = iz & TileMask;
            int i = 0;
            while (i < nx)
            {
                int ix = ix0 + i, tx = ix >> TileShift, lx = ix & TileMask;
                int run = Mathf.Min(nx - i, TileSize - lx);
                var t = GetOrCreate(tx, tz);
                if (t == null) return false;
                int src = lz * TileSize + lx, dst = j * nx + i;
                if (first) { p.y0 = t.b[src]; first = false; }
                if (p.withFloor) { float y0 = p.y0; for (int k = 0; k < run; k++) p.b[dst + k] = t.b[src + k] - y0; }
                else Array.Copy(t.b, src, p.b, dst, run);
                Array.Copy(t.sy, src, p.sy, dst, run);
                Array.Copy(t.mark, src, p.mark, dst, run);
                if (t.rid != null) Array.Copy(t.rid, src, p.rid, dst, run); else Array.Clear(p.rid, dst, run);
                for (int k = 0; k < run; k++)
                {
                    float h = p.b[dst + k] + t.d[src + k];
                    p.h[dst + k] = h;
                    if (h > maxH) maxH = h;
                    if (h < minH) minH = h;
                }
                if (p.withFloor)
                {
                    float[] td = t.d, tf = t.floor, pf = p.fl, pb = p.b;
                    for (int k = 0; k < run; k++)
                    {
                        float d = td[src + k], f = tf != null ? tf[src + k] : 0;
                        pf[dst + k] = pb[dst + k] + (f < d ? f : d);
                    }
                }
                i += run;
            }
        }
        int total = nx * nz;
        Array.Copy(p.h, p.h0, total); Array.Copy(p.sy, p.sy0, total); Array.Copy(p.mark, p.mark0, total);
        if (p.withFloor) Array.Copy(p.fl, p.fl0, total);
        p.maxH = maxH; p.minH = minH; p.valid = true;
        return true;
    }

    public void Store(Patch p)
    {
        if (!p.valid) return;
        for (int j = 0; j < p.nz; j++)
        {
            int iz = p.iz0 + j, tz = iz >> TileShift, lz = iz & TileMask;
            int i = 0;
            while (i < p.nx)
            {
                int ix = p.ix0 + i, tx = ix >> TileShift, lx = ix & TileMask;
                int run = Mathf.Min(p.nx - i, TileSize - lx);
                var t = Find(tx, tz);
                if (t != null)
                {
                    int dst = lz * TileSize + lx, src = j * p.nx + i;
                    bool changed = false;
                    if (p.withFloor) StoreFloor(p, t, src, dst, run);
                    for (int k = 0; k < run; k++)
                    {
                        int s = src + k;
                        if (p.sy[s] != p.sy0[s]) t.sy[dst + k] = p.sy[s];
                        if (p.h[s] != p.h0[s] || p.mark[s] != p.mark0[s]) { t.d[dst + k] = p.h[s] - p.b[s]; t.mark[dst + k] = p.mark[s]; changed = true; }
                    }
                    if (changed) { t.gpuDirty = true; t.touched = true; TileChanged?.Invoke(t); }
                }
                i += run;
            }
        }
    }

    // Before the heights of this run are written (a new floor array starts from the tile as it was).
    static void StoreFloor(Patch p, Tile t, int src, int dst, int run)
    {
        for (int k = 0; k < run; k++)
        {
            int s = src + k;
            if (p.h[s] == p.h0[s] && p.fl[s] == p.fl0[s]) continue;
            float want = p.fl[s] - p.b[s], d = p.h[s] - p.b[s];
            if (t.floor == null)
            {
                if (want > Mathf.Min(0, d) - 1e-5f) continue;       // what it reads as without an array
                t.floor = new float[TileSize * TileSize];
                for (int i = 0; i < t.floor.Length; i++) t.floor[i] = Mathf.Min(0, t.d[i]);
            }
            t.floor[dst + k] = want;
        }
    }

    /// <summary>The terrain (or test plane) under a point, or null off the soil.</summary>
    public ISoilBase BaseAt(float x, float z) => findBase(x, z);

    /// <summary>Current surface height at a point (bilinear) without creating tiles: where there is no tile yet, the undisturbed
    /// base + relief (what a new tile would get, minus stamped stones). NaN off the soil. For tests and tools.</summary>
    public float PeekHeight(float x, float z)
    {
        float fx = x / cell - 0.5f, fz = z / cell - 0.5f;
        int ix = Mathf.FloorToInt(fx), iz = Mathf.FloorToInt(fz);
        float tx = fx - ix, tz = fz - iz;
        float a = PeekCell(ix, iz), b = PeekCell(ix + 1, iz), c = PeekCell(ix, iz + 1), d = PeekCell(ix + 1, iz + 1);
        return (a + (b - a) * tx) * (1 - tz) + (c + (d - c) * tx) * tz;
    }

    float PeekCell(int ix, int iz)
    {
        if (tiles.TryGetValue(Key(ix >> TileShift, iz >> TileShift), out var t) && t.d != null)
        {
            int k = (iz & TileMask) * TileSize + (ix & TileMask);
            return t.b[k] + t.d[k];
        }
        float x = (ix + 0.5f) * cell, z = (iz + 0.5f) * cell;
        var soil = findBase(x, z);
        if (soil == null) return float.NaN;
        soil.Roughness(x, z, out float rf, out float rc);
        return soil.BaseHeight(x, z) + SoilNoise.Relief(x, z, rf, rc);
    }

    /// <summary>Current surface height at a point (bilinear), or NaN where there is no soil. For cameras/tools, not the hot path.</summary>
    public float Height(float x, float z, Patch scratch)
    {
        float fx = x / cell - 0.5f, fz = z / cell - 0.5f;
        int ix = Mathf.FloorToInt(fx), iz = Mathf.FloorToInt(fz);
        if (!Fetch(scratch, ix, iz, 2, 2)) return float.NaN;
        float tx = fx - ix, tz = fz - iz;
        return (scratch.h[0] + (scratch.h[1] - scratch.h[0]) * tx) * (1 - tz) + (scratch.h[2] + (scratch.h[3] - scratch.h[2]) * tx) * tz;
    }
}
