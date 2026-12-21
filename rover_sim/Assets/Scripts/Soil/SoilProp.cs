using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// An object that lies in the soil and not on the terrain's collider (which is up to a few cm off the ground you see): the hammer, the
/// cache, the sample tube, the key. On its Rigidbody, added by the prop itself (<see cref="Add"/>).
/// Near the ground it stands on a small hidden heightfield of its own, the visible, dug-up surface (<see cref="SoilField"/>), on a physics layer that
/// only such objects touch. It sinks in as far as its weight and what presses on it push it (Bekker, what <see cref="ToolSoil"/> says the soil carries under it), moves the
/// soil like the gripper does (<see cref="SoilTools"/>): no sand ends up inside it, and it leaves a dent when it is picked up. Sideways the soil holds it
/// back as it does a finger. Asleep it costs nothing; it wakes when the ground round it changes.
/// The heightfield never stands higher than the object's own underside, worked out from its collision hulls: the ground carries it but can't throw it out
/// when sand heaps up against it. It carries only this one object, and gives way where PhysX says the object stands on it until the soil there carries the load.
/// Before SoilTools (40): what PhysX let into the ground for a step is back up before the soil makes room for it.
/// Not on a multiplayer client (the host's poses come over the network). Soil quality Off: the terrain's collider again.
/// </summary>
[AddComponentMenu(""), DisallowMultipleComponent, DefaultExecutionOrder(39)]
public class SoilProp : MonoBehaviour
{
    /// <summary>Samples per side (the smallest a Unity heightfield can be).</summary>
    const int N = 33;
    /// <summary>m of heights the heightfield spans.</summary>
    const float Range = 0.8f, Nudge = 0.005f;
    /// <summary>s: smoothing of what presses it down. An impact is over in one physics step, the soil takes longer to give way.</summary>
    const float LoadTime = 0.05f;
    /// <summary>m: smaller changes of the ground aren't passed on (under it / further off): the solver's own play would keep it awake.</summary>
    const float Same = 1e-4f, SameFar = 1e-3f;
    /// <summary>m: at most this much deeper per soil step, pushed hard and under its own weight.</summary>
    const float MaxSink = 0.002f, Gently = 1e-4f;
    /// <summary>m/s: slower than this it is left alone (PhysX puts it to sleep; any force from outside would keep it awake).</summary>
    const float Slow = 0.01f;
    /// <summary>m: with its centre of mass this far under the ground it has fallen through it (a wheel presses a hammer a few cm into sand).</summary>
    const float Lost = 0.15f;
    /// <summary>m in one physics step: somebody put it there.</summary>
    const float Jump = 0.05f;

    /// <summary><c>--no-soil-props</c>: things lie on the terrain's collider as before (for comparisons; no SoilProp at all).</summary>
    static readonly bool Allowed = Array.IndexOf(Environment.GetCommandLineArgs(), "--no-soil-props") < 0;
    /// <summary>Off at run time (<see cref="SoilTools.ArmAndProps"/>): as for soil quality Off, onto the terrain's collider, and back into the soil when on again.</summary>
    public static bool On = Allowed;
    static readonly List<SoilProp> all = new List<SoilProp>();
    public static IReadOnlyList<SoilProp> All => all;
    static int propLayer = -2, groundLayer = -2;
    /// <summary>Layer of the objects on soil: touches all that Default does, and their own ground.</summary>
    public static int PropLayer { get { Layers(); return propLayer; } }
    public static int GroundLayer { get { Layers(); return groundLayer; } }

    // Before any world is there: changing it later wakes every body in it (the fuel hose then lies about for seconds).
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void Layers()
    {
        if (propLayer != -2) return;
        propLayer = LayerMask.NameToLayer("SoilProp"); groundLayer = LayerMask.NameToLayer("PropGround");
        if (propLayer < 0 || groundLayer < 0) { propLayer = groundLayer = -1; return; }
        for (int i = 0; i < 32; i++)
        {
            if (i != propLayer && i != groundLayer) Physics.IgnoreLayerCollision(propLayer, i, Physics.GetIgnoreLayerCollision(0, i));
            Physics.IgnoreLayerCollision(groundLayer, i, i != propLayer);
        }
        Physics.IgnoreLayerCollision(propLayer, propLayer, false);
    }

    /// <summary>Make this body lie in the soil, if the world has any. <paramref name="along"/>: bodies hinged to it, moved with it when it is lifted onto the
    /// visible ground at the start. <paramref name="box"/>: for the soil it is the box round it (thin-walled things: a solid shape is enough and much faster).</summary>
    public static SoilProp Add(Rigidbody body, Rigidbody[] along = null, bool box = false)
    {
        if (!Allowed || body == null || SoilWorld.Instance == null || PropLayer < 0) return null;
        if (!body.TryGetComponent(out SoilProp p)) p = body.gameObject.AddComponent<SoilProp>();
        p.along = along ?? Array.Empty<Rigidbody>(); p.box = box;
        return p;
    }

    /// <summary>Its ground is there: it is at or near the surface.</summary>
    public bool OnSoil => ground != null && ground.activeSelf;
    /// <summary>How deep its lowest point is under the soil round it, m (as of the last soil step; 0 = not in it).</summary>
    public float Depth => part != null && part.held.inSoil ? part.held.Depth : 0;
    /// <summary>What presses it into the ground (smoothed) and what the soil under it carries, N.</summary>
    public float Load { get; private set; }
    public float Carries { get; private set; }
    /// <summary>Times the hidden ground was changed (tests: it must come to rest).</summary>
    public int Updates { get; private set; }
    /// <summary>The soil's push sideways on it, N (world).</summary>
    public Vector3 Drag { get; private set; }
    public Rigidbody Body => body;

    // ---- its shape: convex hulls as planes, in the body's frame --------------------------------------------------------------------
    sealed class Hull { public Vector3[] n; public float[] d; public Vector3[] wn; public float[] wd; public Vector3[] points; public int verts; public float x0, x1, y0, z0, z1; }
    Hull[] hulls; float length;

    Rigidbody body; Rigidbody[] along = Array.Empty<Rigidbody>(); bool box;
    Collider[] cols; int[] layers;
    SoilTools tools; SoilTools.Part part;
    bool arranged; int bases;
    GameObject ground; TerrainCollider groundCol; TerrainData data;
    SoilField field; bool dirty; int since;
    float step, x0, z0, y0;                                             // the heightfield: sample spacing, its corner
    readonly float[] was = new float[N * N];                            // what they were before this step, where it has them in place
    float[] now = new float[N * N], next = new float[N * N];            // heights of its samples, world
    readonly float[] raw = new float[N * N]; readonly bool[] covered = new bool[N * N];         // the soil's own surface; samples under something that stands there
    readonly float[] under = new float[N * N];        // my underside over each sample (max value: not over me)
    readonly float[,] up = new float[N, N];
    readonly SoilField.Patch patch = new SoilField.Patch();
    float press, held, deepest; long soilStep; Vector3 last; bool placed;

    void Awake() { body = GetComponent<Rigidbody>(); }
    void OnEnable() { all.Add(this); }
    void OnDisable() { all.Remove(this); Off(); Arrange(false); if (tools != null && part != null) tools.Remove(part); tools = null; Hook(null); }
    void OnDestroy() { if (ground != null) Destroy(ground); if (data != null) Destroy(data); }

    void Shape()
    {
        var l = new List<Collider>(); var h = new List<Hull>();
        foreach (var c in GetComponentsInChildren<Collider>()) if (!c.isTrigger && c.attachedRigidbody == body) l.Add(c);
        cols = l.ToArray(); layers = Array.ConvertAll(cols, c => c.gameObject.layer);
        var toBody = transform.worldToLocalMatrix; Vector3 lo = Vector3.one * float.MaxValue, hi = -lo;
        foreach (var c in cols)
        {
            Vector3[] v; int[] t;
            if (c is MeshCollider mc && mc.sharedMesh != null && mc.sharedMesh.isReadable) { v = mc.sharedMesh.vertices; t = mc.sharedMesh.triangles; }
            else if (c is BoxCollider bc) (v, t) = BoxMesh(bc.center, bc.size);
            else { var b = c.bounds; Debug.LogWarning($"[SoilProp] {name}: {c.name} taken as its bounds ({c.GetType().Name})"); (v, t) = BoxMesh(c.transform.InverseTransformPoint(b.center), b.size); }
            var m = toBody * c.transform.localToWorldMatrix;
            for (int i = 0; i < v.Length; i++) { v[i] = m.MultiplyPoint3x4(v[i]); lo = Vector3.Min(lo, v[i]); hi = Vector3.Max(hi, v[i]); }
            h.Add(MakeHull(v, t));
        }
        hulls = h.ToArray(); length = (hi - lo).magnitude;
        part = box ? new SoilTools.Part(name, body, cols, (lo, hi)) : new SoilTools.Part(name, body, cols);
    }

    static (Vector3[], int[]) BoxMesh(Vector3 c, Vector3 s)
    {
        var v = new Vector3[8]; for (int i = 0; i < 8; i++) v[i] = c + Vector3.Scale(s / 2, new Vector3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2 - 1));
        return (v, new[] { 0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 1, 4, 1, 5, 4, 2, 6, 3, 3, 6, 7, 0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5 });
    }

    static Hull MakeHull(Vector3[] v, int[] t)
    {
        Vector3 mid = Vector3.zero; foreach (var p in v) mid += p / v.Length;
        var n = new List<Vector3>(); var d = new List<float>(); var pts = new List<Vector3>();
        bool New(Vector3 p) { foreach (var q in pts) if ((p - q).sqrMagnitude < 1e-8f) return false; return true; }
        foreach (var p in v) if (New(p)) pts.Add(p);
        int verts = pts.Count;
        for (int i = 0; i < t.Length; i += 3)
        {
            Vector3 a = v[t[i]], b = v[t[i + 1]], c = v[t[i + 2]], x = Vector3.Cross(b - a, c - a);
            if (x.sqrMagnitude < 1e-16f) continue;
            x.Normalize(); if (Vector3.Dot(x, a - mid) < 0) x = -x;
            float e = Vector3.Dot(x, a); bool have = false;
            for (int k = 0; k < n.Count && !have; k++) have = Vector3.Dot(n[k], x) > 0.99999f && Mathf.Abs(d[k] - e) < 1e-5f;
            if (!have) { n.Add(x); d.Add(e); }
            // points along the edges too (a hull narrower than the samples are apart may have none over it), not along the diagonals in a flat face
            foreach (var (p, q, o) in new[] { (a, b, c), (b, c, a), (c, a, b) })
            {
                if (Flat(p, q, o, x)) continue;
                for (int s = 1, m = Mathf.FloorToInt((q - p).magnitude / 0.01f); s <= m; s++) { var r = Vector3.Lerp(p, q, s / (m + 1f)); if (New(r)) pts.Add(r); }
            }
        }
        // Does the face go on over this edge? (another triangle has it, and its third corner lies in the same plane)
        bool Flat(Vector3 p, Vector3 q, Vector3 o, Vector3 up)
        {
            for (int i = 0; i < t.Length; i += 3) for (int k = 0; k < 3; k++)
            {
                Vector3 a = v[t[i + k]], b = v[t[i + (k + 1) % 3]], c = v[t[i + (k + 2) % 3]];
                bool mine = (a - p).sqrMagnitude < 1e-10f && (b - q).sqrMagnitude < 1e-10f || (a - q).sqrMagnitude < 1e-10f && (b - p).sqrMagnitude < 1e-10f;
                if (mine && (c - o).sqrMagnitude > 1e-10f && Mathf.Abs(Vector3.Dot(c - p, up)) < 1e-5f) return true;
            }
            return false;
        }
        return new Hull { n = n.ToArray(), d = d.ToArray(), wn = new Vector3[n.Count], wd = new float[n.Count], points = pts.ToArray(), verts = verts };
    }

    /// <summary>On the soil's own ground instead of the terrain's collider, or back.</summary>
    void Arrange(bool on)
    {
        if (cols == null || on == arranged && !on) return;
        var w = SoilWorld.Instance; arranged = on; bases = w != null ? w.Bases.Count : 0;
        if (on) foreach (var p in all) if (p != this && p.OnSoil) Apart(p, this);
        for (int i = 0; i < cols.Length; i++)
        {
            if (cols[i] == null) continue;
            int l = on ? PropLayer : layers[i]; if (cols[i].gameObject.layer != l) cols[i].gameObject.layer = l;
            if (w != null && cols[i].enabled) foreach (var b in w.Bases) if (b is SoilTerrain t && t.Collider != null) Physics.IgnoreCollision(cols[i], t.Collider, on);
        }
    }

    // Everybody's ground is made for one thing: another's reaches under this one, at heights that don't fit it, and throws it up (a tube let down into the cache
    // on the ground did: 580 N). PhysX forgets this when a collider is switched off.
    static void Apart(SoilProp whose, SoilProp from)
    {
        if (whose.groundCol == null || from.cols == null) return;
        foreach (var c in from.cols) if (c != null && c.enabled && c.gameObject.activeInHierarchy) Physics.IgnoreCollision(whose.groundCol, c, true);
    }

    void Off() { if (ground != null && ground.activeSelf) ground.SetActive(false); if (part != null) part.active = false; Load = press = held = 0; Carries = 0; Drag = Vector3.zero; }

    void Hook(SoilField f)
    {
        if (field == f) return;
        if (field != null) field.TileChanged -= OnTile;
        field = f; if (f != null) f.TileChanged += OnTile;
    }
    void OnTile(SoilField.Tile t)
    {
        float s = SoilField.TileSize * field.cell, a = t.tx * s, b = t.tz * s;
        if (a < x0 + (N - 1) * step && a + s > x0 && b < z0 + (N - 1) * step && b + s > z0) dirty = true;
    }

    /// <summary>Time spent here (Stopwatch ticks) and steps of things that were awake near the soil, for profiling.</summary>
    public static long Ticks, AwakeSteps;

    // ---- every physics step ----------------------------------------------------------------------------------------------------
    void FixedUpdate() { long t0 = System.Diagnostics.Stopwatch.GetTimestamp(); Step(); touches = 0; Ticks += System.Diagnostics.Stopwatch.GetTimestamp() - t0; }

    void Step()
    {
        var w = SoilWorld.Instance; float dt = Time.fixedDeltaTime;
        if (cols == null) Shape();
        bool free = cols.Length > 0 && cols[0] != null && cols[0].enabled && !body.isKinematic;
        if (w == null || !w.Active || !On || !free || SimFlake.Net.NetSession.IsClient) { if (OnSoil && free && w != null) OntoTerrain(w); Off(); Arrange(false); placed = false; Hook(null); return; }
        if (!arranged || bases != w.Bases.Count) Arrange(true);
        if (field != w.Field) { Hook(w.Field); if (ground != null) ground.SetActive(false); dirty = true; if (OnSoil || body.IsSleeping()) body.WakeUp(); }

        if (body.IsSleeping())
        {
            // whoever moves soil next to it must not put any inside it
            if (!OnSoil) return;
            since++; if (dirty) since = 0;
            part.active = since < 60;
            if (!dirty) return;
            dirty = false;
            Pose(); Array.Copy(now, was, now.Length); Heights(w, 0);
            if (Differs(5 * Same, 2 * SameFar)) { Upload(); body.WakeUp(); }
            return;
        }

        Pose();
        Vector3 c = body.worldCenterOfMass; float low = float.MaxValue;
        foreach (var h in hulls) low = Mathf.Min(low, h.y0);
        float surface = w.Field.PeekHeight(c.x, c.z);
        bool jumped = !placed || (body.position - last).sqrMagnitude > Jump * Jump; last = body.position; placed = true;
        if (surface - c.y > Lost) { jumped = true; var v = body.velocity; if (v.y < 0) { v.y = 0; body.velocity = v; } }       // it got through, however that was: up again
        if (float.IsNaN(surface) || low - surface > 0.06f + 0.3f * length + Mathf.Max(0, -body.velocity.y) * 4 * dt) { if (OnSoil) Off(); part.active = false; return; }
        if (tools == null && (tools = SoilTools.Get()) != null) tools.Add(part);
        part.active = true; AwakeSteps++;

        // how far it is in its ground: the solver lets it, a little, and the ground doesn't give way to that. Only under a thing that rests on it does it give way
        bool same = OnSoil && !jumped;
        // nothing has changed since the last time (it lies there, not asleep yet), or it is well over the ground (an arm carries it): the ground stays as it is
        Vector4 turn = new Vector4(br.x - doneRot.x, br.y - doneRot.y, br.z - doneRot.z, br.w - doneRot.w);
        bool still = same && !dirty && ((bp - doneAt).sqrMagnitude < 1e-10f && turn.sqrMagnitude < 1e-10f || low > topNow + 0.03f + 2 * dt * body.velocity.magnitude && !Outside());
        float into = still ? intoDone : same ? Into(now) : 0;
        // PhysX makes no contact with a heightfield before a hull is in it, whatever the contact offset: falling fast it is a cm or two in by then, a thin thing right
        // through. Back up to where it touched, the impact comes from there
        if (into > 0.003f && into < 1.5f * dt * -body.GetPointVelocity(deepAt).y) { Lift(into - 5e-4f); into = 5e-4f; }
        float give = Mathf.Clamp(into, 0, 0.002f); bool rests = press > 0.2f * body.mass * 9.81f;
        float more = Sink(w, dt); bool gives = same && rests && more > 0; if (gives) give -= more;
        yields = gives ? more : 0;
        if (gives) body.WakeUp();           // (PhysX calls anything slower than 10 cm/s still, and would stop it halfway down)
        if (still && !gives) { since = 0; Hold(dt); return; }
        if (!same || Outside()) Center(w, same); else Array.Copy(now, was, now.Length);
        Heights(w, give);
        if (jumped)
        {
            // put there, or the world starts: onto the ground you see, if it is in it
            if (box) Bed(w);
            else { float deep = Overlap(); if (deep > 0.001f) { Lift(deep); Heights(w, 0); } }
        }
        if (!OnSoil || Differs(gives ? 1e-6f : Same, SameFar)) Upload();
        dirty = false; since = 0; doneAt = body.position; doneRot = body.rotation; intoDone = Mathf.Max(into, 0); topNow = Top(now);
        Hold(dt);
    }
    Vector3 doneAt; Quaternion doneRot; float intoDone, topNow;

    // The soil is switched off: up onto the terrain's collider, which is a few mm to cm over the ground it lay on (under it there is nothing).
    void OntoTerrain(SoilWorld w)
    {
        Pose(); float deep = 0;
        foreach (var b in w.Bases) if (b is SoilTerrain t && t.Collider != null)
            foreach (var h in hulls) foreach (var q in h.points)
            { var v = World(q); if (t.Collider.Raycast(new Ray(v + Vector3.up, Vector3.down), out var hit, 2)) deep = Mathf.Max(deep, hit.point.y - v.y); }
        if (deep > 0 && deep < 0.2f) Lift(deep + 0.002f);
        body.WakeUp();
    }

    void Lift(float up)
    {
        body.position += Vector3.up * up; transform.position = body.position; last = body.position;
        foreach (var b in along) if (b != null) { b.position += Vector3.up * up; b.transform.position = b.position; }
        Pose();
    }

    Vector3 bp; Quaternion br;
    Vector3 World(Vector3 p) => bp + br * p;

    void Pose()
    {
        bp = body.position; br = body.rotation;
        foreach (var h in hulls)
        {
            for (int i = 0; i < h.n.Length; i++) { h.wn[i] = br * h.n[i]; h.wd[i] = h.d[i] + Vector3.Dot(h.wn[i], bp); }
            h.x0 = h.z0 = h.y0 = float.MaxValue; h.x1 = h.z1 = float.MinValue;
            for (int i = 0; i < h.verts; i++) { var p = World(h.points[i]); h.y0 = Mathf.Min(h.y0, p.y); h.x0 = Mathf.Min(h.x0, p.x); h.x1 = Mathf.Max(h.x1, p.x); h.z0 = Mathf.Min(h.z0, p.z); h.z1 = Mathf.Max(h.z1, p.z); }
        }
    }

    Travel travel; Vector3 sankAt;
    // How much further the soil gives way under it: as deep as it takes to carry what presses on it.
    float Sink(SoilWorld w, float dt)
    {
        Load += (press - Load) * Mathf.Min(1, dt / LoadTime); press = 0;
        if (!SoilTools.Moves || SoilTools.Steps == soilStep) return 0;
        soilStep = SoilTools.Steps;
        var s = part.held; Vector3 c = body.worldCenterOfMass; var spec = w.FindBase(c.x, c.z)?.SpecAt(c.x, c.z);
        if (spec == null || !spec.deformable) { Carries = float.PositiveInfinity; return 0; }
        // as under the fingers (SoilPush): what it carried at the lowest point it still carries, until the thing has moved on to other soil
        if (s.inSoil && s.lowest < deepest - 1e-4f) { held = 0; deepest = s.lowest; }
        held *= Mathf.Max(0, 1 - travel.Add(body.position - sankAt).side * 2 / 0.01f); sankAt = body.position;
        if (!s.inSoil && Load < 0.01f) { held = 0; deepest = float.MaxValue; }
        held = Mathf.Max(held, s.inSoil ? s.bearing : 0); Carries = held;
        if (Load <= held * 1.02f || Load < 1e-3f) return 0;
        // gently under its own weight: in jumps it would fall after the ground and hit it, and that is a load again
        float z = Mathf.Max(s.Depth, 3e-4f), more = z * (Mathf.Pow(Load / Mathf.Max(held, 0.05f * Load), 1 / Mathf.Max(spec.n, 0.3f)) - 1);
        float most = Mathf.Lerp(Gently, MaxSink, (Load / (body.mass * 9.81f) - 2) / 3);
        return Mathf.Min(0.5f * more, most);
    }

    // Moving through the soil it is held back as a finger is (no more than stops it: a light body must not be thrown about by a force from outside).
    void Hold(float dt)
    {
        Drag = Vector3.zero; var s = part.held;
        if (!s.inSoil || !SoilTools.Moves) return;
        // rolling: the soil it sinks into stands up in front of it, so what carries it acts ahead of its middle, by about half the chord it is in with (ESTIMATE:
        // plus a grain, 0.3 mm). On the heightfield alone a tube would roll for ever
        float r = Mathf.Max(body.worldCenterOfMass.y - s.lowest, 1e-3f), spin = body.angularVelocity.magnitude;
        if (spin > Slow / r)
        {
            Vector3 a = Quaternion.Inverse(br * body.inertiaTensorRotation) * (body.angularVelocity / spin), I = body.inertiaTensor;
            float inertia = a.x * a.x * I.x + a.y * a.y * I.y + a.z * a.z * I.z, arm = 0.5f * Mathf.Sqrt(2 * r * (Mathf.Max(0, s.Depth) + 3e-4f));
            body.angularVelocity *= 1 - Mathf.Min(1, Load * arm * dt / (inertia * spin));
        }
        Vector3 v = body.velocity; v.y = 0; float speed = v.magnitude;
        if (speed < Slow) return;
        Drag = -v / speed * Mathf.Min(s.drag, 0.3f * body.mass * speed / dt);
        body.AddForce(Drag);
    }

    void OnCollisionEnter(Collision c) => Press(c);
    void OnCollisionStay(Collision c) => Press(c);
    void Press(Collision c)
    {
        if (c.collider == null || c.collider.gameObject.layer != groundLayer) return;
        press += Mathf.Abs(c.impulse.y) / Time.fixedDeltaTime;
        int n = c.GetContacts(contacts);
        for (int i = 0; i < n && touches < touch.Length; i++) if (contacts[i].separation < 3e-4f) touch[touches++] = contacts[i].point;
    }
    static readonly ContactPoint[] contacts = new ContactPoint[64];
    // Where it stands on its ground, as PhysX has it: there the ground has to give way. (Between the points its edges are looked at in, it can stand on a ridge.)
    readonly Vector3[] touch = new Vector3[64]; int touches; float yields;

    // ---- the ground under it ------------------------------------------------------------------------------------------------------
    bool Outside()
    {
        float m = 2 * step;
        foreach (var h in hulls) if (h.x0 < x0 + m || h.z0 < z0 + m || h.x1 > x0 + (N - 1) * step - m || h.z1 > z0 + (N - 1) * step - m) return true;
        return false;
    }

    // Move the heightfield to the middle of it. keep: the ground it has made so far stays as it is.
    void Center(SoilWorld w, bool keep)
    {
        // samples on one lattice for all places: on the middles of the grid's cells if they are as far apart (the key, the tube, the hammer nearly)
        float cell = w.Field.cell, s = Mathf.Max(cell, 1.3f * length / (N - 1)), a = float.MaxValue, b = a, c = float.MinValue, d = c;
        foreach (var h in hulls) { a = Mathf.Min(a, h.x0); b = Mathf.Min(b, h.z0); c = Mathf.Max(c, h.x1); d = Mathf.Max(d, h.z1); }
        float half = (N - 1) / 2 * s, x = (Mathf.Round((a + c) / 2 / s) + 0.5f) * s - half, z = (Mathf.Round((b + d) / 2 / s) + 0.5f) * s - half;
        int di = Mathf.RoundToInt((x - x0) / s), dj = Mathf.RoundToInt((z - z0) / s); keep &= s == step;
        for (int j = 0; j < N; j++) for (int i = 0; i < N; i++)
        {
            int u = i + di, v = j + dj;
            was[j * N + i] = keep && u >= 0 && v >= 0 && u < N && v < N ? now[v * N + u] : float.MaxValue;
        }
        step = s; x0 = x; z0 = z;
        if (ground != null) ground.SetActive(false);        // all of it is new
        Cover();
    }

    // What stands on the ground (a rack, a lander's foot) carries what stands on it: the soil that would come up through it doesn't count. (The terrain under
    // it is up to a few cm off the ground you see.) Only what it can touch, and what reaches from the soil up: not what hangs over it, nor what is buried (the
    // arm's hard layer 0.3 m down, which nothing but the arm touches). Stones are part of the soil's grid.
    static readonly Collider[] found = new Collider[64];
    static int Touches() { int m = 0; for (int i = 0; i < 32; i++) if (i != groundLayer && !Physics.GetIgnoreLayerCollision(propLayer, i)) m |= 1 << i; return m; }
    void Cover()
    {
        Array.Clear(covered, 0, covered.Length);
        float s = (N - 1) * step / 2; var mid = new Vector3(x0 + s, bp.y, z0 + s);
        int n = Physics.OverlapBoxNonAlloc(mid, new Vector3(s, 0.5f, s), found, Quaternion.identity, Touches(), QueryTriggerInteraction.Ignore), stones = LayerMask.NameToLayer("SoilStone");
        for (int c = 0; c < n; c++)
        {
            var o = found[c]; found[c] = null;
            if (o is TerrainCollider || o is CharacterController || o.attachedRigidbody != null || o.attachedArticulationBody != null || o.gameObject.layer == stones) continue;
            var b = o.bounds;
            for (int j = 0; j < N; j++) for (int i = 0; i < N; i++)
            {
                float x = x0 + i * step, z = z0 + j * step;
                if (x < b.min.x - step || x > b.max.x + step || z < b.min.z - step || z > b.max.z + step) continue;
                var q = new Vector3(Mathf.Clamp(x, b.min.x + 1e-4f, b.max.x - 1e-4f), b.max.y + 0.1f, Mathf.Clamp(z, b.min.z + 1e-4f, b.max.z - 1e-4f));      // (and one sample round it)
                float soil = field.PeekHeight(x, z); if (float.IsNaN(soil) || b.min.y > soil + 0.03f || b.max.y < soil - 0.05f) continue;
                if (o.Raycast(new Ray(q, Vector3.down), out var hit, b.size.y + 0.2f) && hit.point.y > soil - 0.05f) covered[j * N + i] = true;
            }
        }
    }

    // The heights it should have: the soil's surface, but nowhere over the underside of a thing that lies in it. (give: m over my own underside)
    float give;
    void Heights(SoilWorld w, float give)
    {
        this.give = give;
        var f = w.Field; float cell = f.cell;
        int i0 = Mathf.FloorToInt(x0 / cell - 0.5f), j0 = Mathf.FloorToInt(z0 / cell - 0.5f);
        int n = Mathf.CeilToInt((N - 1) * step / cell) + 3;
        bool whole = f.Fetch(patch, i0, j0, n, n);
        for (int j = 0; j < N; j++) for (int i = 0; i < N; i++)
        {
            float x = x0 + i * step, z = z0 + j * step, h;
            if (whole)
            {
                float fx = x / cell - 0.5f - i0, fz = z / cell - 0.5f - j0; int a = (int)fx, b = (int)fz; float u = fx - a, v = fz - b; int k = b * n + a;
                h = (At(k) * (1 - u) + At(k + 1) * u) * (1 - v) + (At(k + n) * (1 - u) + At(k + n + 1) * u) * v;
            }
            else h = f.PeekHeight(x, z);
            if (covered[j * N + i]) h = float.NaN;
            raw[j * N + i] = next[j * N + i] = h;
        }
        foreach (var p in all) if (p != this && p.OnSoil && p.hulls != null && Meets(p)) Under(p, next, p.give);
        Under(this, next, give);
    }
    // The highest of them.
    static float Top(float[] heights) { float m = float.MinValue; foreach (float h in heights) if (h > m) m = h; return m; }
    // (a stone stamped into the grid: the soil's own level there. Its collider carries what lies on it, and sounds like stone)
    float At(int k) => SoilField.IsRock(patch.sy[k]) ? patch.b[k] : patch.h[k];

    bool Meets(SoilProp p)
    {
        float s = (N - 1) * step;
        foreach (var h in p.hulls) if (h.x0 < x0 + s && h.x1 > x0 && h.z0 < z0 + s && h.z1 > z0) return true;
        return false;
    }

    // Takes a thing out of the heights: nowhere more than give over its underside, at the samples under it and at points along its edges. Only as much as is over it:
    // ground lowered further than that would let it fall, and be lowered again, however much the soil carries.
    void Under(SoilProp p, float[] heights, float give)
    {
        for (int k = 0; k < N * N; k++) under[k] = float.MaxValue;
        float top = Top(heights) + 0.005f;          // what is over this has nothing to do with the ground
        foreach (var h in p.hulls)
        {
            if (h.y0 > top) continue;
            int ia = Mathf.Max(0, Mathf.CeilToInt((h.x0 - x0) / step)), ib = Mathf.Min(N - 1, Mathf.FloorToInt((h.x1 - x0) / step));
            int ja = Mathf.Max(0, Mathf.CeilToInt((h.z0 - z0) / step)), jb = Mathf.Min(N - 1, Mathf.FloorToInt((h.z1 - z0) / step));
            for (int j = ja; j <= jb; j++) for (int i = ia; i <= ib; i++)
            {
                float y = Bottom(h, x0 + i * step, z0 + j * step); int k = j * N + i;
                if (y < under[k]) under[k] = y;
            }
            foreach (var q in h.points)
            {
                var v = p.World(q); if (v.y > top) continue; int i = Mathf.FloorToInt((v.x - x0) / step), j = Mathf.FloorToInt((v.z - z0) / step);
                if (i < 0 || j < 0 || i >= N - 1 || j >= N - 1) continue;
                int k = j * N + i; Touch(k, v.y); Touch(k + 1, v.y); Touch(k + N, v.y); Touch(k + N + 1, v.y);
            }
        }
        // ground that gave way under me stays down: it doesn't spring back when I come off it for a moment
        if (p == this) for (int k = 0; k < N * N; k++) if (heights[k] > was[k] && under[k] - was[k] < 0.005f) heights[k] = was[k];
        foreach (var h in p.hulls)
        {
            if (h.y0 > top) continue;
            int ia = Mathf.Max(0, Mathf.CeilToInt((h.x0 - x0) / step)), ib = Mathf.Min(N - 1, Mathf.FloorToInt((h.x1 - x0) / step));
            int ja = Mathf.Max(0, Mathf.CeilToInt((h.z0 - z0) / step)), jb = Mathf.Min(N - 1, Mathf.FloorToInt((h.z1 - z0) / step));
            for (int j = ja; j <= jb; j++) for (int i = ia; i <= ib; i++)
            {
                float y = Bottom(h, x0 + i * step, z0 + j * step) + give; int k = j * N + i;
                if (heights[k] > y) heights[k] = y;
            }
            // between two samples the ground is a straight line and the underside bends down below it: there the samples round it go down
            foreach (var q in h.points)
            {
                var v = p.World(q); if (v.y > top) continue; float over = Ground(heights, v.x, v.z) - v.y - give;
                if (!(over > 0)) continue;
                int k = Mathf.FloorToInt((v.z - z0) / step) * N + Mathf.FloorToInt((v.x - x0) / step);
                heights[k] -= over; heights[k + 1] -= over; heights[k + N] -= over; heights[k + N + 1] -= over;
            }
        }
        if (p != this || yields <= 0) return;
        for (int i = 0; i < touches; i++)
        {
            float x = touch[i].x, z = touch[i].z, want = Ground(was, x, z) - yields, over = Ground(heights, x, z) - want;
            if (!(over > 0) || want < -1e6f || want > 1e6f) continue;
            int k = Mathf.FloorToInt((z - z0) / step) * N + Mathf.FloorToInt((x - x0) / step);
            heights[k] -= over; heights[k + 1] -= over; heights[k + N] -= over; heights[k + N + 1] -= over;
        }
    }
    void Touch(int k, float y) { if (y < under[k]) under[k] = y; }

    // The lowest point of a hull on the vertical line through (x, z); max value: the line misses it.
    static float Bottom(Hull h, float x, float z)
    {
        float lo = float.MinValue, hi = float.MaxValue;
        for (int i = 0; i < h.wn.Length; i++)
        {
            Vector3 n = h.wn[i]; float r = h.wd[i] - n.x * x - n.z * z;
            if (n.y < -1e-5f) { float y = r / n.y; if (y > lo) lo = y; }
            else if (n.y > 1e-5f) { float y = r / n.y; if (y < hi) hi = y; }
            else if (r < 0) return float.MaxValue;
        }
        return lo <= hi ? lo : float.MaxValue;
    }

    // How deep it is in these heights, at its corners and at the samples under it.
    Vector3 deepAt;
    float Into(float[] heights)
    {
        // (only how far it is in is wanted, or that it is well over it)
        float deep = float.MinValue, top = Top(heights);
        foreach (var h in hulls)
        {
            if (top - h.y0 < deep) continue;        // not even its lowest corner under the highest ground would be deeper
            foreach (var q in h.points) { var v = World(q); if (top - v.y < deep) continue; float g = Ground(heights, v.x, v.z) - v.y; if (g > deep) { deep = g; deepAt = v; } }
            int ia = Mathf.Max(0, Mathf.CeilToInt((h.x0 - x0) / step)), ib = Mathf.Min(N - 1, Mathf.FloorToInt((h.x1 - x0) / step));
            int ja = Mathf.Max(0, Mathf.CeilToInt((h.z0 - z0) / step)), jb = Mathf.Min(N - 1, Mathf.FloorToInt((h.z1 - z0) / step));
            for (int j = ja; j <= jb; j++) for (int i = ia; i <= ib; i++) { float y = Bottom(h, x0 + i * step, z0 + j * step); if (y < float.MaxValue && heights[j * N + i] - y > deep) { deep = heights[j * N + i] - y; deepAt = new Vector3(x0 + i * step, y, z0 + j * step); } }
        }
        return deep;
    }

    // The heightfield's triangles (their diagonal goes from (0, 0) to (1, 1)).
    float Ground(float[] h, float x, float z)
    {
        float fx = (x - x0) / step, fz = (z - z0) / step; int i = Mathf.FloorToInt(fx), j = Mathf.FloorToInt(fz);
        if (i < 0 || j < 0 || i >= N - 1 || j >= N - 1) return float.MinValue;
        float u = fx - i, v = fz - j; int k = j * N + i;
        return u > v ? h[k] + (h[k + 1] - h[k]) * u + (h[k + N + 1] - h[k + 1]) * v : h[k] + (h[k + N + 1] - h[k + N]) * u + (h[k + N] - h[k]) * v;
    }

    // A box is set down as a person would: its floor along the ground under it (the plane through it), and the bumps make room. On the highest three of them it would
    // stand up to 7 deg off, and tip over when someone pushes its lid. Only if it is put on the ground, not over it.
    void Bed(SoilWorld w)
    {
        if (!Floor(out var mine, out var soil, out float up, out var mid) || Mathf.Abs(up) > 0.03f) { float deep = Overlap(); if (deep > 0.001f) { Lift(deep); Heights(w, 0); } return; }
        var q = Quaternion.FromToRotation(mine, soil);
        if (Quaternion.Angle(q, Quaternion.identity) < 20)
        {
            void Turn(Rigidbody b) { if (b == null) return; b.position = mid + q * (b.position - mid); b.rotation = q * b.rotation; b.transform.SetPositionAndRotation(b.position, b.rotation); }
            Turn(body); foreach (var b in along) Turn(b);
            Pose(); Floor(out _, out _, out up, out _);
        }
        Lift(up); Heights(w, 0);
    }

    // The planes through its floor and through the soil under that (their normals), how far the soil is over the floor on average, and the middle of it.
    bool Floor(out Vector3 mine, out Vector3 soil, out float up, out Vector3 mid)
    {
        float low = float.MaxValue; at.Clear();
        foreach (var h in hulls) for (int i = 0; i < h.verts; i++) low = Mathf.Min(low, World(h.points[i]).y);
        foreach (var h in hulls) for (int j = 0; j < N; j++) for (int i = 0; i < N; i++)
        {
            float x = x0 + i * step, z = z0 + j * step, y = Bottom(h, x, z), g = raw[j * N + i];
            if (y < low + 0.02f && !float.IsNaN(g)) at.Add(new Vector4(x, z, y, g));
        }
        mine = soil = mid = Vector3.up; up = 0; if (at.Count < 6) return false;
        Vector4 m = Vector4.zero; foreach (var a in at) m += a / at.Count;
        float xx = 0, zz = 0, xz = 0, xy = 0, zy = 0, xg = 0, zg = 0;
        foreach (var a in at) { Vector4 d = a - m; xx += d.x * d.x; zz += d.y * d.y; xz += d.x * d.y; xy += d.x * d.z; zy += d.y * d.z; xg += d.x * d.w; zg += d.y * d.w; }
        float det = xx * zz - xz * xz; if (det < 1e-12f) return false;
        Vector3 Normal(float a, float b) => new Vector3(-(a * zz - b * xz) / det, 1, -(b * xx - a * xz) / det).normalized;
        mine = Normal(xy, zy); soil = Normal(xg, zg); up = m.w - m.z; mid = new Vector3(m.x, m.z, m.y);
        return true;
    }
    static readonly List<Vector4> at = new List<Vector4>();        // x, z, floor, soil

    // How deep it is in the soil's surface itself (the heights before its underside was taken out of them).
    float Overlap()
    {
        float deep = 0;
        foreach (var h in hulls) foreach (var q in h.points) { var v = World(q); float g = Ground(raw, v.x, v.z); if (g - v.y > deep) deep = g - v.y; }
        return deep;
    }

    bool Differs(float near, float far)
    {
        for (int k = 0; k < N * N; k++) { float d = Mathf.Abs(next[k] - now[k]); if (d > near && (d > far || under[k] < float.MaxValue) || float.IsNaN(next[k]) != float.IsNaN(now[k])) return true; }
        return false;
    }

    void Upload()
    {
        if (ground == null)
        {
            ground = new GameObject($"ground under {name} (visible surface)") { layer = GroundLayer };
            if (gameObject.scene.IsValid()) UnityEngine.SceneManagement.SceneManager.MoveGameObjectToScene(ground, gameObject.scene);
            ground.SetActive(false);
            data = new TerrainData { heightmapResolution = N };
            groundCol = ground.AddComponent<TerrainCollider>();
        }
        bool fresh = !ground.activeSelf; float lo = float.MaxValue, hi = float.MinValue;
        foreach (float h in next) if (!float.IsNaN(h)) { lo = Mathf.Min(lo, h); hi = Mathf.Max(hi, h); }
        if (lo > hi) return;
        if (fresh || lo < y0 + 0.02f || hi > y0 + Range - 0.02f) y0 = Mathf.Clamp((lo + hi) / 2 - Range / 2, hi - Range + 0.05f, lo - 0.05f);
        // PhysX keeps the contacts of a pair that hasn't moved against each other, also when the heights have: the thing would hang over ground that gave way.
        // So the heightfield stands a little higher or lower every time (its heights the other way).
        y0 += Updates % 2 == 0 ? Nudge : -Nudge;
        for (int j = 0; j < N; j++) for (int i = 0; i < N; i++) { float h = next[j * N + i]; up[j, i] = float.IsNaN(h) ? 0 : Mathf.Clamp01((h - y0) / Range); }
        if (fresh) data.size = new Vector3((N - 1) * step, Range, (N - 1) * step);
        data.SetHeights(0, 0, up);
        (now, next) = (next, now);
        ground.transform.SetPositionAndRotation(new Vector3(x0, y0, z0), Quaternion.identity);
        if (fresh)
        {
            groundCol.terrainData = data;
            groundCol.sharedMaterial = field.BaseAt(bp.x, bp.z) is SoilTerrain t && t.Collider != null ? t.Collider.sharedMaterial : null;
            ground.SetActive(true);
            foreach (var p in all) if (p != this) Apart(this, p);
        }
        Updates++;
    }
}
