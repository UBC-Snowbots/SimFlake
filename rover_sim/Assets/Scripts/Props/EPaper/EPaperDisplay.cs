using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// An e-paper display module, built in code when it wakes (no mesh or texture assets): driver board, glass, the e-ink film with a
/// real 400x300 pixel buffer, the driver IC under its silicone, the flex cable. Default = the **Waveshare 4.2inch e-Paper Module**
/// that shows the launch key in URC 2027 Autonomous Typing (rule 1.d.ii; geometry, optics and timings in <see cref="EPaperSpec"/>).
///
/// What it shows: the text typed on <see cref="keyboard"/> (the judges' computer reads the keyboard and draws on the display).
/// The judges' software, font and layout aren't published, so the layout fields here are guesses; the text is drawn 1-bit in the
/// sim's stroke font (<see cref="KeyLegends.RasterText"/>).
///
/// Refresh, like the real controller: the panel keeps its image with no power; an update takes time and the controller is busy
/// meanwhile (newer text waits and the latest wins). Typing = <see cref="typingRefresh"/> (partial by default: no flicker, leaves a
/// little ghosting); the judges' reset (<see cref="KeyboardProp.ClearTyped"/>, also /sim/keyboard/clear) = a full refresh that
/// flashes black and white and clears the ghosts. Pixels move toward each phase's target with the ink's response, so a camera
/// catches it mid-update.
///
/// "Please don't touch the screen" (Q&amp;A Equip Q2): any rigid body or articulation (rover, arm, a thrown object) touching the
/// module counts in <see cref="Touches"/> and fires <see cref="Touched"/>. It doesn't break (no glass fracture model).
///
/// Frame: faces local +y, image top toward local +z, x right (like <see cref="ArucoTag"/>). Origin = the mounting surface under the
/// board's centre (the board sits on <see cref="standoff"/> mm spacers).
/// </summary>
[DisallowMultipleComponent]
public class EPaperDisplay : MonoBehaviour
{
    public enum RefreshMode { Full, Fast, Partial }

    [Tooltip("Panel, board, optics and timings. Empty = Waveshare 4.2\" defaults (EPaperSpec's field defaults).")]
    public EPaperSpec spec;
    [Tooltip("The keyboard whose typed text this display shows (the judges' setup). Empty = only Show() / ResetDisplay().")]
    public KeyboardProp keyboard;

    [Header("Layout (ESTIMATES: the judges' software isn't published)")]
    [Tooltip("Height of a capital letter (pixels). 36 px = 7.6 mm on the 4.2\" panel.")]
    public float capHeightPx = 36f;
    [Tooltip("Margin from the active area's edges (pixels).")]
    public float marginPx = 14f;
    [Tooltip("Line pitch in cap heights.")]
    public float lineSpacing = 1.7f;
    [Tooltip("Optional first line in smaller letters, e.g. a prompt. Empty = only the typed text.")]
    public string header = "";

    [Header("Refresh policy (ESTIMATES: what the judges' code does)")]
    public RefreshMode typingRefresh = RefreshMode.Partial;
    [Tooltip("Force a full refresh after this many partial / fast ones (Waveshare and Good Display advise it). 0 = never.")]
    public int fullEvery = 0;

    [Header("Mounting")]
    [Tooltip("Spacers between the mounting surface and the board (mm). ESTIMATE.")]
    public float standoff = 5f;

    [Header("Material templates (optional; set by the setup so player builds keep their shader)")]
    public Material screenMaterial;
    public Material boardMaterial;
    public Material glassMaterial;

    /// <summary>Text on the panel now (after the last completed refresh).</summary>
    public string ShownText { get; private set; } = "";
    /// <summary>The controller is driving the panel (BUSY pin).</summary>
    public bool Busy => phases.Count > 0;
    public RefreshMode? Refreshing => Busy ? current : (RefreshMode?)null;
    public int Refreshes { get; private set; }
    public int Touches { get; private set; }
    public string LastToucher { get; private set; }
    public Texture2D Pixels => tex;
    /// <summary>Number of dark pixels in the controller's image (what the panel will show when idle).</summary>
    public int DarkPixels { get; private set; }

    /// <summary>(display, mode, text, seconds) when a refresh completes.</summary>
    public event Action<EPaperDisplay, RefreshMode, string, float> RefreshDone;
    /// <summary>(display, collider that touched it, impulse N s; often 0: with speculative / CCD contacts the touch is reported a step early).</summary>
    public event Action<EPaperDisplay, Collider, float> Touched;

    // pixel state
    int W, H;
    float[] ink;          // physical state per pixel: 0 = dark state, 1 = white state
    float[] from;         // state at the start of the current phase
    byte[] image, prev;   // controller RAM: new and previous image (1 = white)
    float[] cov;          // text coverage scratch
    Color32[] px;
    Texture2D tex;
    Color32[] lut;        // 0..255 state -> colour

    struct Phase { public float t0, t1; public int kind; }
    const int ToNew = 0, ToBlack = 1, ToWhite = 2, ToInvertedOld = 3;
    readonly List<Phase> phases = new List<Phase>();
    RefreshMode current;
    float refreshStart;
    string drawingText, wantText = "";
    bool wantFull, built;
    int sinceFull;
    float lastTouchLog = -10f;

    void Awake() => Build();

    void OnEnable() { if (keyboard != null) { keyboard.TypedChanged += OnTyped; keyboard.Cleared += OnCleared; } }
    void OnDisable() { if (keyboard != null) { keyboard.TypedChanged -= OnTyped; keyboard.Cleared -= OnCleared; } }
    void OnTyped(KeyboardProp _, string s) => Show(s);
    void OnCleared(KeyboardProp _) => ResetDisplay();

    /// <summary>Asks for this text on the panel (with <see cref="typingRefresh"/>; waits while the controller is busy).</summary>
    public void Show(string text) => wantText = text ?? "";

    /// <summary>The judges' reset: a full refresh to the empty screen (or to <paramref name="text"/>).</summary>
    public void ResetDisplay(string text = "") { wantText = text ?? ""; wantFull = true; }

    public void Build()
    {
        if (built) return;
        built = true;
        if (spec == null) { spec = ScriptableObject.CreateInstance<EPaperSpec>(); spec.name = "Waveshare 4.2 (defaults)"; }
        W = spec.resolution.x; H = spec.resolution.y;
        ink = new float[W * H]; from = new float[W * H]; image = new byte[W * H]; prev = new byte[W * H];
        cov = new float[W * H]; px = new Color32[W * H];
        for (int i = 0; i < ink.Length; i++) { ink[i] = 1; image[i] = prev[i] = 1; }
        lut = new Color32[256];
        float rw = spec.whiteReflectance, rd = spec.DarkReflectance;
        for (int i = 0; i < 256; i++)
        {
            float g = Mathf.LinearToGammaSpace(Mathf.Lerp(rd, rw, i / 255f));   // albedo is authored in sRGB
            byte b = (byte)Mathf.RoundToInt(Mathf.Clamp01(g) * 255f);
            lut[i] = new Color32(b, b, b, 255);
        }
        tex = new Texture2D(W, H, TextureFormat.RGB24, true) { name = $"{spec.displayName} pixels", wrapMode = TextureWrapMode.Clamp, filterMode = FilterMode.Trilinear, anisoLevel = 8 };
        Upload();

        const float mm = 0.001f;
        var s = spec;
        float y0 = standoff * mm, yBoard = y0 + s.boardThickness * mm, yGlass = yBoard + s.glassThickness * mm;
        Vector3 G(float x, float y) => new Vector3((s.glassOnBoard.x + x - s.glass.x * 0.5f) * mm, 0, (s.glassOnBoard.y + y - s.glass.y * 0.5f) * mm);   // glass mm -> local

        var board = Part("Driver board", new Vector3(0, y0 + s.boardThickness * 0.5f * mm, 0), new Vector3(s.board.x, s.boardThickness, s.board.y) * mm,
                         Mat(boardMaterial, s.boardColor, 0, 0.55f));
        // standoffs and screw heads at the corners (estimates)
        var brass = Mat(boardMaterial, new Color(0.72f, 0.6f, 0.32f), 0.9f, 0.55f);
        var screw = Mat(boardMaterial, new Color(0.7f, 0.7f, 0.72f), 0.9f, 0.5f);
        foreach (float sx in new[] { -1f, 1f })
            foreach (float sz in new[] { -1f, 1f })
            {
                var c = new Vector3(sx * (s.board.x * 0.5f - s.holeInset) * mm, 0, sz * (s.board.y * 0.5f - s.holeInset) * mm);
                Mesh(board.transform.parent, "Standoff", KeyboardMeshes.Tube(new[] { c, c + Vector3.up * y0 }, 2.2f * mm, 6), brass);
                Mesh(board.transform.parent, "Screw", KeyboardMeshes.Tube(new[] { c + Vector3.up * yBoard, c + Vector3.up * (yBoard + 1.6f * mm) }, 2.25f * mm, 10), screw);
            }

        // Everything on the board's face, in glass coordinates (mm). The layers are 0.03-0.3 mm apart, less than a depth buffer resolves
        // from a few metres (the film and the glass flickered through the pixels from 2 m on), so none lies over another: each is
        // cut out where the ones above it are, and stands on the board.
        Rect Centred(float x, float y, float w, float h) => new Rect(x - w * 0.5f, y - h * 0.5f, w, h);
        float midX = s.glass.x * 0.5f, icY = s.icStrip * 0.5f;
        Rect glass = new Rect(0, 0, s.glass.x, s.glass.y), film = s.film, active = s.activeArea;
        Rect ic = Centred(midX, icY, 18f, 1.4f), rtv = Centred(midX, icY, Mathf.Min(40f, s.glass.x - 10f), s.icStrip - 1.2f);
        Rect fpc = Centred(midX, 0.6f, s.fpcWidth, 1.2f);
        void Layer(string n, Rect r, float aboveGlass, Material m, params Rect[] above)
        {
            var pieces = new List<Rect> { r };
            foreach (var cut in above) pieces = Subtract(pieces, cut);
            float h = s.glassThickness + aboveGlass;   // mm, from the board up
            var parts = new CombineInstance[pieces.Count];
            for (int i = 0; i < parts.Length; i++)
            {
                var q = pieces[i];
                parts[i].mesh = KeyboardMeshes.Box(new Vector3(q.width, h, q.height) * mm, new Rect(0, 0, 1, 1), new Vector2(0.5f / W, 0.5f / H));
                parts[i].transform = Matrix4x4.Translate(G(q.center.x, q.center.y) + Vector3.up * (yBoard + h * 0.5f * mm));
            }
            var mesh = new Mesh { name = n };
            mesh.CombineMeshes(parts);
            foreach (var part in parts) Destroy(part.mesh);
            // the steps' side walls are lit like the faces: with their own normals they glint through the seams as bright specks
            var up = new Vector3[mesh.vertexCount];
            for (int i = 0; i < up.Length; i++) up[i] = Vector3.up;
            mesh.normals = up;
            Mesh(transform, n, mesh, m);
        }
        // glass (TFT backplane: the margin outside the film looks like grey glass over traces)
        Layer("Glass", glass, 0, Mat(glassMaterial, new Color(0.32f, 0.33f, 0.34f), 0.2f, 0.85f), film, rtv, fpc);
        // e-ink film outside the active area (the border: white state, not refreshed with the image)
        byte bw = lut[255].r;
        Layer("Film border", film, 0.04f, Mat(screenMaterial, new Color32((byte)(bw * 0.97f), (byte)(bw * 0.97f), (byte)(bw * 0.96f), 255), 0, s.smoothness), active);
        // the pixels
        var screen = Mat(screenMaterial, Color.white, 0, s.smoothness);
        screen.mainTexture = tex;
        Layer("Active area", active, 0.07f, screen);
        // driver IC (chip on glass) in translucent RTV silicone, in the IC strip
        Layer("Driver IC", ic, 0.3f, Mat(boardMaterial, new Color(0.04f, 0.04f, 0.05f), 0, 0.6f));
        Layer("RTV silicone", rtv, 0.175f, Mat(glassMaterial, new Color(0.78f, 0.78f, 0.74f), 0, 0.7f), ic);
        // flex cable: bonded on the IC strip, round the board's edge to the connector on the back
        var amber = Mat(boardMaterial, new Color(0.75f, 0.42f, 0.08f), 0, 0.65f);
        float edgeZ = Mathf.Min(G(0, 0).z, -s.board.y * 0.5f * mm);
        Layer("FPC (on glass)", fpc, 0.12f, amber, rtv);
        Part("FPC (bend)", new Vector3(G(s.glass.x * 0.5f, 0).x, (y0 + yGlass) * 0.5f, edgeZ - 0.6f * mm), new Vector3(s.fpcWidth * mm, yGlass - y0 + 0.4f * mm, 0.12f * mm), amber);

        // one box collider over the whole module, for touches (and so it is solid)
        var col = gameObject.AddComponent<BoxCollider>();
        col.center = new Vector3(0, yGlass * 0.5f, 0);
        col.size = new Vector3(s.board.x * mm, yGlass + 0.4f * mm, s.board.y * mm);
    }

    void Update()
    {
        if (!built) return;
        float now = Time.time;
        if (phases.Count > 0) Step(now);
        if (phases.Count == 0 && (wantFull || wantText != ShownText)) Begin(now);
    }

    void Begin(float now)
    {
        var mode = wantFull ? RefreshMode.Full : typingRefresh;
        if (mode == RefreshMode.Fast && !spec.hasFastRefresh) mode = RefreshMode.Full;
        if (mode != RefreshMode.Full && fullEvery > 0 && sinceFull >= fullEvery) mode = RefreshMode.Full;
        wantFull = false;
        drawingText = wantText;
        Array.Copy(image, prev, image.Length);
        Render(drawingText);
        current = mode;
        refreshStart = now;
        float dur = mode == RefreshMode.Full ? spec.fullRefresh : mode == RefreshMode.Fast ? spec.fastRefresh : spec.partialRefresh;
        var kinds = new List<int>();
        if (mode == RefreshMode.Full)
        {
            kinds.Add(ToInvertedOld);
            for (int f = 0; f < Mathf.Max(1, spec.fullFlashes); f++) { kinds.Add(ToBlack); kinds.Add(ToWhite); }
            kinds.Add(ToNew);
        }
        else if (mode == RefreshMode.Fast) { kinds.Add(ToInvertedOld); kinds.Add(ToNew); }
        else kinds.Add(ToNew);
        float step = dur / kinds.Count;
        for (int k = 0; k < kinds.Count; k++) phases.Add(new Phase { t0 = now + k * step, t1 = now + (k + 1) * step, kind = kinds[k] });
        Array.Copy(ink, from, ink.Length);
    }

    float Target(int i, int kind, out bool moves)
    {
        moves = true;
        switch (kind)
        {
            case ToBlack: return 0;
            case ToWhite: return 1;
            case ToInvertedOld: return 1 - prev[i];
            default:
                if (current == RefreshMode.Partial)
                {
                    if (image[i] == prev[i]) { moves = false; return ink[i]; }   // partial: only changed pixels are driven
                    return image[i] == 1 ? 1 - spec.ghost : spec.ghost;
                }
                return image[i];
        }
    }

    void Step(float now)
    {
        var p = phases[0];
        bool done = now >= p.t1;
        // the ink settles over a phase: exponential approach, 98 % by its end (snapped exactly at the end)
        float k = done ? 1f : 1f - Mathf.Exp(-4f * Mathf.Max(0, now - p.t0) / Mathf.Max(1e-3f, p.t1 - p.t0));
        for (int i = 0; i < ink.Length; i++)
        {
            float t = Target(i, p.kind, out bool moves);
            if (moves) ink[i] = from[i] + (t - from[i]) * k;
        }
        if (done)
        {
            phases.RemoveAt(0);
            Array.Copy(ink, from, ink.Length);
            if (phases.Count == 0)
            {
                ShownText = drawingText;
                Refreshes++;
                sinceFull = current == RefreshMode.Full ? 0 : sinceFull + 1;
                RefreshDone?.Invoke(this, current, ShownText, now - refreshStart);
            }
            else if (now > phases[0].t0) Step(now);   // a long frame: carry on into the next phase
        }
        Upload();
    }

    /// <summary>Draws the text layout into the controller image (1-bit).</summary>
    void Render(string text)
    {
        Array.Clear(cov, 0, cov.Length);
        float adv = capHeightPx * KeyLegends.AdvancePerCap, stroke = Mathf.Max(1.5f, capHeightPx * 0.13f);
        float top = H - marginPx;
        if (!string.IsNullOrEmpty(header))
        {
            float hc = capHeightPx * 0.5f;
            top -= hc;
            KeyLegends.RasterText(cov, W, H, header, new Vector2(marginPx, top), hc, Mathf.Max(1.2f, hc * 0.13f));
            top -= hc * 0.9f;
        }
        int perLine = Mathf.Max(1, Mathf.FloorToInt((W - 2 * marginPx + adv - capHeightPx * 0.67f) / adv));
        var lines = new List<string>();
        foreach (var raw in text.Replace("\t", "    ").Replace("\r", "").Split('\n'))
        {
            if (raw.Length == 0) { lines.Add(""); continue; }
            for (int i = 0; i < raw.Length; i += perLine) lines.Add(raw.Substring(i, Mathf.Min(perLine, raw.Length - i)));
        }
        float pitch = capHeightPx * lineSpacing;
        int fit = Mathf.Max(1, Mathf.FloorToInt((top - marginPx - capHeightPx * 0.34f) / pitch) + 1);
        int first = Mathf.Max(0, lines.Count - fit);   // overflow scrolls: the newest lines stay on screen
        for (int l = first; l < lines.Count; l++)
            KeyLegends.RasterText(cov, W, H, lines[l], new Vector2(marginPx, top - capHeightPx - (l - first) * pitch), capHeightPx, stroke);
        int dark = 0;
        for (int i = 0; i < image.Length; i++) { image[i] = (byte)(cov[i] >= 0.5f ? 0 : 1); if (image[i] == 0) dark++; }
        DarkPixels = dark;
    }

    void Upload()
    {
        for (int i = 0; i < ink.Length; i++) px[i] = lut[(int)(Mathf.Clamp01(ink[i]) * 255f + 0.5f)];
        tex.SetPixels32(px);
        tex.Apply(true);
    }

    /// <summary>Mean state of the active area (0 = all dark, 1 = all white): for tests.</summary>
    public float MeanState()
    {
        double s = 0;
        foreach (var v in ink) s += v;
        return (float)(s / ink.Length);
    }

    void OnCollisionEnter(Collision c)
    {
        if (c.rigidbody == null && c.articulationBody == null) return;
        Touches++;
        LastToucher = c.collider.name;
        float j = c.impulse.magnitude;
        Touched?.Invoke(this, c.collider, j);
        if (Time.time - lastTouchLog > 1f)
        {
            lastTouchLog = Time.time;
            Debug.LogWarning($"[EPaper] {name} touched by {c.collider.name}: the rules say never touch the screen");
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    /// <summary>What is left of the rectangles outside <paramref name="cut"/>, as rectangles that don't overlap.</summary>
    static List<Rect> Subtract(List<Rect> rects, Rect cut)
    {
        var left = new List<Rect>();
        foreach (var r in rects)
        {
            float x0 = Mathf.Max(r.xMin, cut.xMin), x1 = Mathf.Min(r.xMax, cut.xMax), y0 = Mathf.Max(r.yMin, cut.yMin), y1 = Mathf.Min(r.yMax, cut.yMax);
            if (x0 >= x1 || y0 >= y1) { left.Add(r); continue; }
            if (y0 > r.yMin) left.Add(Rect.MinMaxRect(r.xMin, r.yMin, r.xMax, y0));
            if (y1 < r.yMax) left.Add(Rect.MinMaxRect(r.xMin, y1, r.xMax, r.yMax));
            if (x0 > r.xMin) left.Add(Rect.MinMaxRect(r.xMin, y0, x0, y1));
            if (x1 < r.xMax) left.Add(Rect.MinMaxRect(x1, y0, r.xMax, y1));
        }
        return left;
    }

    GameObject Part(string n, Vector3 centre, Vector3 size, Material m, Rect topUv = default, Vector2 sideUv = default)
    {
        var go = Mesh(transform, n, KeyboardMeshes.Box(size, topUv, sideUv), m);
        go.transform.localPosition = centre;
        return go;
    }

    GameObject Mesh(Transform parent, string n, Mesh mesh, Material m)
    {
        var go = new GameObject(n);
        go.transform.SetParent(parent, false);
        go.layer = gameObject.layer;
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        go.AddComponent<MeshRenderer>().sharedMaterial = m;
        return go;
    }

    static Material Mat(Material template, Color srgb, float metallic, float smoothness)
    {
        var m = template != null ? new Material(template) : new Material(Shader.Find("Standard"));
        m.color = srgb;
        m.mainTexture = null;
        m.SetFloat("_Metallic", metallic);
        m.SetFloat("_Glossiness", smoothness);
        return m;
    }

    void OnDrawGizmos()
    {
        if (built) return;
        var s = spec;
        Vector2 b = s != null ? s.board : new Vector2(103f, 78.5f);
        Gizmos.matrix = transform.localToWorldMatrix;
        Gizmos.color = new Color(0.9f, 0.9f, 0.9f, 0.8f);
        Gizmos.DrawWireCube(new Vector3(0, standoff * 0.0005f + 0.0015f, 0), new Vector3(b.x, standoff + 3f, b.y) * 0.001f);
    }
}
