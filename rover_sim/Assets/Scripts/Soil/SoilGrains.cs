using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Loose grains of soil thrown about by what moves soil (<see cref="SoilTools"/>: the gripper's parts, the objects that lie in the soil):
/// a few fall off a part as it comes out of the soil, the heap in front of a dragged part spills over, a part that comes down fast splashes.
/// The soil they are made of is taken out of the loose layer round the part (never out of ground nothing has dug up, nor out of rock) and put
/// back into the cell where each one lands, so the volume still adds up; while they are in the air it is in <see cref="Airborne"/>.
/// Each grain's flight is worked out when it is thrown (a parabola against the soil's height, no PhysX, no air drag: they are heavy and slow),
/// its particle lives exactly that long. A particle is one grain, or a clump of 2 mm for sand (ESTIMATE: finer would not be seen).
/// At most <see cref="Max"/> in the air. Same on every machine, with graphics or without; only the host throws them (a client gets the tiles).
/// Off with <c>--no-soil-tools</c> or <c>--no-soil-grains</c>. Nothing in the air and nothing in the soil: no cost.
/// </summary>
[AddComponentMenu(""), DefaultExecutionOrder(41)]
public class SoilGrains : MonoBehaviour
{
    public const int Max = 300;
    /// <summary>Grains (or clumps) a part drops on its way out, at most; and how fast they fall off it (s).</summary>
    const int MostOff = 40; const float OffTime = 0.3f, OffAll = 1.2f;
    /// <summary>Share of the soil a dragged part pushes along that spills over its heap (ESTIMATE).</summary>
    const float Spill = 0.005f;
    /// <summary>Share of a monolayer of grains over the soil-wetted skin of a part that falls off it when it comes out (ESTIMATE).</summary>
    const float Cling = 0.1f;

    public static bool On = SoilTools.On && Array.IndexOf(Environment.GetCommandLineArgs(), "--no-soil-grains") < 0;
    /// <summary>Time spent here (Stopwatch ticks; also counted in <see cref="SoilTools.Ticks"/>), grains thrown, m³ taken out of the soil and
    /// put back, and m³ on their way (on the parts or in the air).</summary>
    public static long Ticks; public static int Thrown; public static double Taken, Landed;
    /// <summary>Of <see cref="Ticks"/>: taking soil, working out flights, emitting particles, landing (Stopwatch ticks).</summary>
    public static long TakeTicks, FlightTicks, EmitTicks, LandTicks;
    public static double Airborne => Taken - Landed;
    public static int InAir => instance != null ? instance.flights.Count : 0;

    static SoilGrains instance;
    internal static SoilGrains Get()
    {
        var w = SoilWorld.Instance;
        if (w == null) return null;
        if (instance == null || instance.gameObject != w.gameObject) instance = w.TryGetComponent(out SoilGrains s) ? s : w.gameObject.AddComponent<SoilGrains>();
        return instance;
    }

    struct Flight { public float x, z, vol, when; }
    sealed class Carry { public int n; public float vg, size, t0, done; public Color colour; public Vector3 back, last; public bool seen; }

    readonly List<Flight> flights = new List<Flight>();
    readonly Dictionary<SoilTools.Part, Carry> carries = new Dictionary<SoilTools.Part, Carry>();
    readonly List<SoilTools.Part> gone = new List<SoilTools.Part>();
    readonly Dictionary<SoilTools.Part, float> spill = new Dictionary<SoilTools.Part, float>();       // m³ that will spill over a dragged part's heap
    readonly SoilField.Patch take = new SoilField.Patch { withFloor = true }, put = new SoilField.Patch { withFloor = true };
    // this soil step's events, and what lands in this step (one patch for all of it)
    struct Event { public SoilTools.Part p; public SoilTool.Result before, now; }
    readonly List<Event> events = new List<Event>();
    readonly List<Flight> due = new List<Flight>();
    SoilField field;
    ParticleSystem ps;
    Material mat; Color matColour = Color.clear;
    System.Random rng = new System.Random(1234);
    float R(float a, float b) => a + (float)rng.NextDouble() * (b - a);

    // ---- from SoilTools, after each soil step, for each part that took part in it -------------------------------------------------------
    /// <summary>The part's soil before (<paramref name="before"/>) and after this soil step (its <see cref="SoilTool.Soil"/>).</summary>
    internal void Saw(SoilTools.Part p, in SoilTool.Result before, SoilField f)
    {
        var now = p.Tool.Soil;
        if (!before.inSoil && !now.inSoil) return;
        if (before.inSoil && now.inSoil && (now.moved <= 0 || now.velocity.x * now.velocity.x + now.velocity.z * now.velocity.z < 1e-4f)) return;
        if (!before.inSoil && now.velocity.y >= -0.3f) return;
        if (f != field) Reset(f);
        events.Add(new Event { p = p, before = before, now = now });
    }

    /// <summary>After all parts of a soil step were seen: take the soil for this step's grains (one small patch per part that throws any; one
    /// patch round all of the step's parts was slower: most steps take nothing, and the big patch cost 20-50 us a step), throw them, land what is due.</summary>
    internal void End()
    {
        if (events.Count == 0) return;
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        foreach (var e in events)
        {
            if (e.before.inSoil && !e.now.inSoil) Off(e.p, e.before);
            else if (e.now.inSoil && e.before.inSoil) Drag(e.p, e.now);
            else Splash(e.now);
        }
        events.Clear();
        Land();
        Count(t0);
    }

    static float Size(GroundSpec g) => Mathf.Clamp(g != null ? g.grainSize : 0, 0.002f, 0.012f);
    static float Vol(float size) => Mathf.PI / 6 * size * size * size;

    // Out of the soil: some of what sticks to its skin falls off over the next second.
    void Off(SoilTools.Part p, in SoilTool.Result was)
    {
        float size = Size(was.ground), vg = Vol(size), w = Mathf.Max(was.width, 1e-3f);
        float skin = was.area + 2 * (w + was.area / w) * Mathf.Max(0, was.Depth);
        int want = Mathf.Min(MostOff, Mathf.RoundToInt(Cling * skin / (size * size)));
        if (want <= 0) return;
        Vector3 at = was.point; at.y = was.level;
        int n = Take(at, Mathf.Max(0.02f, Mathf.Sqrt(was.area)), want, vg);
        if (n == 0) return;
        if (!carries.TryGetValue(p, out var c)) carries[p] = c = new Carry();
        if (c.n > 0) Drop(c);       // (still dropping the last lot: what is left goes back at once)
        c.n = n; c.vg = vg; c.size = size; c.t0 = Time.fixedTime; c.done = 0; c.back = at; c.colour = Colour(was.ground, at); c.seen = false;
    }

    // Dragged: the heap in front of it spills over, grain by grain.
    void Drag(SoilTools.Part p, in SoilTool.Result s)
    {
        float vh = new Vector2(s.velocity.x, s.velocity.z).magnitude;
        if (vh < 0.01f || s.moved <= 0) return;
        float size = Size(s.ground), vg = Vol(size);
        spill.TryGetValue(p, out float sp); sp += Spill * s.moved;
        if (sp < vg) { spill[p] = sp; return; }
        Vector3 dir = new Vector3(s.velocity.x / vh, 0, s.velocity.z / vh), front = s.point + dir * (s.width / 2 + field.cell);
        front.y = s.ahead;
        int want = Mathf.Min(8, (int)(sp / vg));
        spill[p] = sp - want * vg;
        int n = Take(front, 2 * field.cell, want, vg);
        var colour = Colour(s.ground, front);
        for (int i = 0; i < n; i++)
        {
            var v = dir * (vh * R(0.5f, 1.5f)) + new Vector3(R(-0.1f, 0.1f), R(0.15f, 0.4f), R(-0.1f, 0.1f));
            Throw(front + new Vector3(R(-0.5f, 0.5f) * s.width, 0, R(-0.5f, 0.5f) * s.width), v, size, vg, colour, front);
        }
    }

    // Came down fast: a splash round it.
    void Splash(in SoilTool.Result s)
    {
        float hit = -s.velocity.y, size = Size(s.ground), vg = Vol(size);
        int want = Mathf.Min(30, Mathf.RoundToInt(hit * 15));
        Vector3 at = s.point; at.y = s.level;
        float r = Mathf.Max(0.02f, Mathf.Sqrt(s.area));
        int n = Take(at, r + 2 * field.cell, want, vg);
        var colour = Colour(s.ground, at);
        for (int i = 0; i < n; i++)
        {
            float a = R(0, 2 * Mathf.PI), out_ = hit * R(0.1f, 0.35f);
            var d = new Vector3(Mathf.Cos(a), 0, Mathf.Sin(a));
            Throw(at + d * r * 0.6f, d * out_ + Vector3.up * hit * R(0.15f, 0.45f), size, vg, colour, at);
        }
    }

    // ---- every physics step: grains falling off parts, grains landing ---------------------------------------------------------------
    void FixedUpdate()
    {
        if (flights.Count == 0 && carries.Count == 0) return;
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        var w = SoilWorld.Instance;
        if (w == null || w.Field != field) Reset(w != null ? w.Field : null);
        float now = Time.fixedTime, dt = Time.fixedDeltaTime;
        for (int i = flights.Count - 1; i >= 0; i--)
        {
            if (flights[i].when > now) continue;
            due.Add(flights[i]);
            flights[i] = flights[flights.Count - 1]; flights.RemoveAt(flights.Count - 1);
        }
        gone.Clear();
        foreach (var kv in carries)
        {
            var p = kv.Key; var c = kv.Value;
            if (c.n <= 0) { gone.Add(p); continue; }
            if (p.frame == null || p.Tool == null) { Drop(c); continue; }
            Vector3 pos = p.body != null ? p.body.position : p.frame.position; Quaternion rot = p.body != null ? p.body.rotation : p.frame.rotation;
            Vector3 v = c.seen ? (pos - c.last) / dt : Vector3.zero; c.last = pos; c.seen = true;
            float age = now - c.t0, due = age >= OffAll ? 1 : 1 - Mathf.Exp(-age / OffTime);
            int total = c.n + (int)c.done, k = Mathf.Min(c.n, Mathf.FloorToInt(due * total) - (int)c.done);
            var t = p.Tool;
            for (int i = 0; i < k; i++)
            {
                // from the lowest of three of its points: what clings falls off its underside
                Vector3 from = default; float low = float.MaxValue;
                for (int j = 0; j < 3; j++)
                {
                    int q = rng.Next(t.Points);
                    Vector3 x = pos + rot * new Vector3(t.lx[q], t.ly[q], t.lz[q]);
                    if (x.y < low) { low = x.y; from = x; }
                }
                Throw(from, v + new Vector3(R(-0.05f, 0.05f), R(-0.05f, 0.02f), R(-0.05f, 0.05f)), c.size, c.vg, c.colour, c.back);
                c.n--; c.done++;
            }
        }
        foreach (var p in gone) carries.Remove(p);
        Land();
        Count(t0);
    }

    void Count(long t0)
    {
        long t = System.Diagnostics.Stopwatch.GetTimestamp() - t0;
        Ticks += t; SoilTools.Ticks += t; SoilWorld.SoilTicks += t;
    }

    // What a part still carries goes straight back where it came from.
    void Drop(Carry c) { if (c.n > 0) Put(c.back.x, c.back.z, c.n * c.vg); c.n = 0; }

    // A new grid (soil quality changed, ruts cleared): what was on its way belonged to the old one.
    void Reset(SoilField f)
    {
        if (field != null) foreach (var fl in flights) Landed += fl.vol;
        if (field != null) foreach (var c in carries.Values) { Landed += c.n * c.vg; c.n = 0; }
        if (field != null) foreach (var d in due) Landed += d.vol;
        flights.Clear(); carries.Clear(); due.Clear(); events.Clear(); field = f;
        if (ps != null) ps.Clear();
    }

    // ---- the soil ---------------------------------------------------------------------------------------------------------------------
    // Up to want grains of vg m³ out of the loose layer (over the deepest level the soil was ever at) of the cells within r of at. Returns how many.
    int Take(Vector3 at, float r, int want, float vg)
    {
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        try { return TakeNow(at, r, want, vg); } finally { TakeTicks += System.Diagnostics.Stopwatch.GetTimestamp() - t0; }
    }

    int TakeNow(Vector3 at, float r, int want, float vg)
    {
        want = Mathf.Min(want, Max - flights.Count - Pending());
        if (want <= 0) return 0;
        var g = field.BaseAt(at.x, at.z)?.SpecAt(at.x, at.z);
        if (g == null || !g.deformable) return 0;
        int R = Mathf.Clamp(Mathf.CeilToInt(r / field.cell), 1, 6), i0 = field.CellIndex(at.x) - R, j0 = field.CellIndex(at.z) - R, side = 2 * R + 1;
        var pa = take;
        if (!field.Fetch(pa, i0, j0, side, side)) return 0;
        int stride = pa.nx, o = 0;
        float avail = 0;
        float[] h = pa.h, fl = pa.fl, sy = pa.sy;
        for (int b = 0; b < side; b++) for (int a = 0, k = o + b * stride; a < side; a++, k++) if (!SoilField.IsRock(sy[k]) && h[k] > fl[k]) avail += h[k] - fl[k];
        float a2 = field.cell * field.cell;
        int n = Mathf.Min(want, Mathf.FloorToInt(avail * a2 / vg));
        if (n <= 0) return 0;
        float share = n * vg / a2 / avail;
        for (int b = 0; b < side; b++) for (int a = 0, k = o + b * stride; a < side; a++, k++) if (!SoilField.IsRock(sy[k]) && h[k] > fl[k]) h[k] -= (h[k] - fl[k]) * share;
        field.Store(pa);
        Taken += n * vg;
        return n;
    }

    int Pending() { int n = 0; foreach (var c in carries.Values) n += c.n; return n; }

    // vol m³ onto the cell at x, z, with the others that land in this physics step (Land).
    void Put(float x, float z, float vol) => due.Add(new Flight { x = x, z = z, vol = vol });

    // All that lands now, in one patch (a tile is written and redrawn once per step, not once per grain).
    void Land()
    {
        if (due.Count == 0) return;
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        LandNow();
        LandTicks += System.Diagnostics.Stopwatch.GetTimestamp() - t0;
    }

    void LandNow()
    {
        if (field == null) { foreach (var d in due) Landed += d.vol; due.Clear(); return; }
        int i0 = int.MaxValue, j0 = int.MaxValue, i1 = int.MinValue, j1 = int.MinValue;
        foreach (var d in due)
        {
            int i = field.CellIndex(d.x), j = field.CellIndex(d.z);
            i0 = Math.Min(i0, i - 1); i1 = Math.Max(i1, i + 1); j0 = Math.Min(j0, j - 1); j1 = Math.Max(j1, j + 1);
        }
        if (Math.Max(i1 - i0, j1 - j0) < 128 && field.Fetch(put, i0, j0, i1 - i0 + 1, j1 - j0 + 1))
        {
            foreach (var d in due) Add(field.CellIndex(d.x), field.CellIndex(d.z), d.vol);
            field.Store(put);
        }
        else foreach (var d in due) Put1(d.x, d.z, d.vol);
        due.Clear();
    }

    // Into the fetched patch `put`: onto cell (i, j), or the first of its neighbours that isn't rock, as loose soil.
    void Add(int i, int j, float vol)
    {
        Landed += vol;
        int nx = put.nx, k = (j - put.iz0) * nx + i - put.ix0;
        if (SoilField.IsRock(put.sy[k]))
        {
            int c = k; k = -1;
            for (int b = -1; b <= 1 && k < 0; b++) for (int a = -1; a <= 1; a++) if (!SoilField.IsRock(put.sy[c + b * nx + a])) { k = c + b * nx + a; break; }
            if (k < 0) return;
        }
        put.h[k] += vol / (field.cell * field.cell);
        float layer = put.h[k] - put.fl[k];
        float mk = layer > 1e-3f ? 1f : 0.5f;
        if (put.mark[k] < mk) put.mark[k] = mk;
        if (layer > 1e-3f) put.sy[k] = 0;
    }

    // One on its own (the grains of this step are spread too far, or one is at the soil's edge).
    void Put1(float x, float z, float vol)
    {
        Landed += vol;
        if (field == null) return;
        int i = field.CellIndex(x), j = field.CellIndex(z), k = 0;
        if (!field.Fetch(put, i, j, 1, 1)) return;
        if (SoilField.IsRock(put.sy[0]))
        {
            if (!field.Fetch(put, i - 1, j - 1, 3, 3)) return;
            k = -1; for (int o = 0; o < 9; o++) if (!SoilField.IsRock(put.sy[o])) { k = o; break; }
            if (k < 0) return;
        }
        put.h[k] += vol / (field.cell * field.cell);
        float layer = put.h[k] - put.fl[k];
        float mk = layer > 1e-3f ? 1f : 0.5f;
        if (put.mark[k] < mk) put.mark[k] = mk;
        if (layer > 1e-3f) put.sy[k] = 0;
        field.Store(put);
    }

    // One grain from p at v: where and when it lands (no soil there: it goes straight back to `back`), and its particle.
    void Throw(Vector3 p, Vector3 v, float size, float vg, Color colour, Vector3 back)
    {
        // The parabola against the ground's height where it comes down: start with the height under it, then the height where that lands
        // (three rounds; the flights are short, a few cm, so the ground there is nearly flat). Two or four height reads, not one per 10 ms.
        long f0 = System.Diagnostics.Stopwatch.GetTimestamp();
        float G = -Physics.gravity.y;
        float h = field.PeekHeight(p.x, p.z);
        if (float.IsNaN(h)) { Put(back.x, back.z, vg); return; }
        if (p.y < h + size) p.y = h + size;
        Vector3 start = p, v0 = v; float t = 0; bool landed = false;
        for (int i = 0; i < 3; i++)
        {
            float disc = v.y * v.y + 2 * G * (p.y - h);
            if (disc < 0) break;        // the ground there is higher than it gets: where the round before had it land
            float tn = Mathf.Min((v.y + Mathf.Sqrt(disc)) / G, 1.5f);
            float hx = field.PeekHeight(p.x + v.x * tn, p.z + v.z * tn);
            if (float.IsNaN(hx)) break;
            t = tn; landed = true;
            if (Mathf.Abs(hx - h) < 5e-4f) break;
            h = hx;
        }
        Thrown++;
        long f1 = System.Diagnostics.Stopwatch.GetTimestamp(); FlightTicks += f1 - f0;
        if (!landed) { Put(back.x, back.z, vg); return; }
        flights.Add(new Flight { x = p.x + v.x * t, z = p.z + v.z * t, vol = vg, when = Time.fixedTime + t });
        if (ps == null) Make();
        if (ps != null)
        {
            if (matColour != colour) mat.color = matColour = colour;
            ps.Emit(new ParticleSystem.EmitParams { position = start, velocity = v0, startSize = Mathf.Max(size, 0.002f), startLifetime = Mathf.Max(t, 0.02f), startColor = colour, rotation3D = new Vector3(R(0, 360), R(0, 360), R(0, 360)), applyShapeToPosition = false }, 1);
        }
        EmitTicks += System.Diagnostics.Stopwatch.GetTimestamp() - f1;
    }

    // ---- the look ---------------------------------------------------------------------------------------------------------------------
    void Make()
    {
        if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) return;
        var go = new GameObject("SoilGrains") { hideFlags = HideFlags.DontSave };
        go.transform.SetParent(transform, false);
        ps = go.AddComponent<ParticleSystem>();
        ps.Stop(true, ParticleSystemStopBehavior.StopEmittingAndClear);
        var main = ps.main;
        main.playOnAwake = false; main.loop = true; main.maxParticles = Max; main.simulationSpace = ParticleSystemSimulationSpace.World;
        main.gravityModifier = 1; main.startSpeed = 0; main.scalingMode = ParticleSystemScalingMode.Shape; main.startRotation3D = true;
        var em = ps.emission; em.enabled = false;
        var sh = ps.shape; sh.enabled = false;
        var r = go.GetComponent<ParticleSystemRenderer>();
        r.renderMode = ParticleSystemRenderMode.Mesh; r.mesh = Stone();
        r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off; r.receiveShadows = true;
        // lit, so a grain in the shade is dark (Standard is in every player: the props' materials use it). It ignores the particle colour: the
        // material takes the colour of the ground they come from
        var s = Shader.Find("Standard");
        mat = s != null ? new Material(s) { name = "SoilGrains" } : new Material(Resources.Load<Material>("Effects/ParticleAlpha"));
        mat.SetFloat("_Glossiness", 0f);
        r.sharedMaterial = mat;
        ps.Play();
    }

    // A rough grain: an octahedron, squashed a little (1 unit across).
    static Mesh Stone()
    {
        var v = new[] { new Vector3(0.5f, 0, 0), new Vector3(-0.45f, 0, 0), new Vector3(0, 0.38f, 0), new Vector3(0, -0.42f, 0), new Vector3(0, 0, 0.47f), new Vector3(0, 0, -0.5f) };
        var tri = new[] { 0, 2, 4, 2, 1, 4, 1, 3, 4, 3, 0, 4, 2, 0, 5, 1, 2, 5, 3, 1, 5, 0, 3, 5 };
        var verts = new Vector3[tri.Length]; var idx = new int[tri.Length];
        for (int i = 0; i < tri.Length; i++) { verts[i] = v[tri[i]]; idx[i] = i; }        // flat faces
        var m = new Mesh { name = "SoilGrain", vertices = verts, triangles = idx };
        m.RecalculateNormals(); m.RecalculateBounds();
        return m;
    }

    readonly Dictionary<GroundSpec, Color> colours = new Dictionary<GroundSpec, Color>();

    /// <summary>What the ground dug up here looks like (also for the wheels' dust).</summary>
    internal Color ColourOf(GroundSpec g, Vector3 at) => Colour(g, at);

    // The colour of the ground's terrain layer (its texture averaged on the GPU, once per ground), dug up: as dark as the soil shader draws
    // disturbed soil. Without graphics or without a layer: sandy brown.
    Color Colour(GroundSpec g, Vector3 at)
    {
        if (g == null) return new Color(0.55f, 0.47f, 0.36f);
        if (colours.TryGetValue(g, out var c)) return c;
        c = new Color(0.55f, 0.47f, 0.36f);
        if (SystemInfo.graphicsDeviceType != UnityEngine.Rendering.GraphicsDeviceType.Null && SoilWorld.Instance.FindBase(at.x, at.z) is SoilTerrain st && st.layerSpecs != null)
        {
            int i = Array.IndexOf(st.layerSpecs, g); var layers = st.Terrain != null ? st.Terrain.terrainData.terrainLayers : null;
            var tex = i >= 0 && layers != null && i < layers.Length && layers[i] != null ? layers[i].diffuseTexture : null;
            if (tex != null)
            {
                var rt = RenderTexture.GetTemporary(8, 8, 0, RenderTextureFormat.ARGB32);
                var was = RenderTexture.active;
                Graphics.Blit(tex, rt);
                RenderTexture.active = rt;
                var read = new Texture2D(8, 8, TextureFormat.RGBA32, false);
                read.ReadPixels(new Rect(0, 0, 8, 8), 0, 0); read.Apply(false);
                RenderTexture.active = was; RenderTexture.ReleaseTemporary(rt);
                Color sum = Color.clear; foreach (var px in read.GetPixels()) sum += px;
                Destroy(read);
                c = sum / 64f; c.a = 1;
            }
        }
        float dark = 1 - 0.5f * g.disturbedDarkening;
        c = new Color(c.r * dark, c.g * dark, c.b * dark, 1);
        colours[g] = c;
        Debug.Log($"[grains] {g.name}: colour {c}, {Size(g) * 1000:0.0} mm");
        return c;
    }

    static double Ms(long ticks) => ticks * 1e3 / System.Diagnostics.Stopwatch.Frequency;

    void OnDestroy()
    {
        if (instance == this) instance = null;
        if (mat != null) Destroy(mat);
        if (Thrown > 0) Debug.Log($"[grains] {Thrown} thrown, {Taken * 1e6:0.000} cm3 taken out of the soil, {Landed * 1e6:0.000} put back, {Airborne * 1e6:0.000} on their way; {Ms(Ticks):0.0} ms in all (taking {Ms(TakeTicks):0.0}, flights {Ms(FlightTicks):0.0}, particles {Ms(EmitTicks):0.0}, landing {Ms(LandTicks):0.0})");
    }
}
