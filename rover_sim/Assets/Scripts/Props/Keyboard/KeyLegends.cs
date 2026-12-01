using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Keycap legends: a blocky stroke font (squared, chamfered corners, like the K552's "gaming" legends) drawn into a texture
/// atlas in code (no image assets). Two kinds of ink:
///   - lit: shine-through legends (translucent milky plastic in the albedo, white in the emission map = lit by the backlight);
///   - printed: the small white Fn legends (albedo only).
/// Each key gets a cell the size of its keycap's top (8 px per mm); the keycap mesh maps its top face onto its cell.
/// </summary>
public static class KeyLegends
{
    public const float PxPerMm = 8f;
    const int Pad = 3;

    // ---- the font: polylines on a 4 x 6 grid, y up; '|' separates strokes -------------------------------------------
    static readonly Dictionary<char, string> Glyphs = new Dictionary<char, string>
    {
        ['A'] = "0,0 0,5 1,6 3,6 4,5 4,0|0,3 4,3", ['B'] = "0,0 0,6 3,6 4,5 4,4 3,3 0,3|3,3 4,2 4,1 3,0 0,0",
        ['C'] = "4,6 1,6 0,5 0,1 1,0 4,0", ['D'] = "0,0 0,6 3,6 4,5 4,1 3,0 0,0", ['E'] = "4,6 0,6 0,0 4,0|0,3 3,3",
        ['F'] = "4,6 0,6 0,0|0,3 3,3", ['G'] = "4,6 1,6 0,5 0,1 1,0 4,0 4,3 2,3", ['H'] = "0,0 0,6|4,0 4,6|0,3 4,3",
        ['I'] = "1,6 3,6|2,6 2,0|1,0 3,0", ['J'] = "4,6 4,1 3,0 1,0 0,1", ['K'] = "0,0 0,6|4,6 1,3 0,3|1,3 4,0",
        ['L'] = "0,6 0,0 4,0", ['M'] = "0,0 0,6 2,3 4,6 4,0", ['N'] = "0,0 0,6 4,0 4,6",
        ['O'] = "1,0 0,1 0,5 1,6 3,6 4,5 4,1 3,0 1,0", ['P'] = "0,0 0,6 3,6 4,5 4,4 3,3 0,3",
        ['Q'] = "1,0 0,1 0,5 1,6 3,6 4,5 4,1 3,0 1,0|2,2 4,0", ['R'] = "0,0 0,6 3,6 4,5 4,4 3,3 0,3|2,3 4,0",
        ['S'] = "4,6 1,6 0,5 0,4 1,3 3,3 4,2 4,1 3,0 0,0", ['T'] = "0,6 4,6|2,6 2,0", ['U'] = "0,6 0,1 1,0 3,0 4,1 4,6",
        ['V'] = "0,6 2,0 4,6", ['W'] = "0,6 1,0 2,3 3,0 4,6", ['X'] = "0,6 4,0|0,0 4,6", ['Y'] = "0,6 2,3 4,6|2,3 2,0",
        ['Z'] = "0,6 4,6 0,0 4,0",
        ['0'] = "1,0 0,1 0,5 1,6 3,6 4,5 4,1 3,0 1,0|1,1.5 3,4.5", ['1'] = "1,5 2,6 2,0|1,0 3,0",
        ['2'] = "0,5 1,6 3,6 4,5 4,4 0,0 4,0", ['3'] = "0,6 4,6 2,3.5 3,3.5 4,2.5 4,1 3,0 0,0", ['4'] = "3,0 3,6 0,2 4,2",
        ['5'] = "4,6 0,6 0,3.5 3,3.5 4,2.5 4,1 3,0 0,0", ['6'] = "4,6 1,6 0,5 0,1 1,0 3,0 4,1 4,2 3,3 0,3",
        ['7'] = "0,6 4,6 1,0", ['8'] = "1,3 0,4 0,5 1,6 3,6 4,5 4,4 3,3 1,3 0,2 0,1 1,0 3,0 4,1 4,2 3,3",
        ['9'] = "4,3 1,3 0,4 0,5 1,6 3,6 4,5 4,1 3,0 0,0",
        ['`'] = "1.5,6 2.5,5", ['~'] = "0,3 1,4 3,3 4,4", ['!'] = "2,6 2,2|2,0.4 2,0", ['@'] = "3,2 3,4 1,4 1,2 4,2 4,5 3,6 1,6 0,5 0,1 1,0 4,0",
        ['#'] = "1,0 1,6|3,0 3,6|0,2 4,2|0,4 4,4", ['$'] = "4,5 0,5 0,3 4,3 4,1 0,1|2,6 2,0",
        ['%'] = "0,0 4,6|0,6 1,6 1,5 0,5 0,6|3,1 4,1 4,0 3,0 3,1", ['^'] = "0,4 2,6 4,4",
        ['&'] = "4,0 1,4.5 1,5.5 1.5,6 2.5,6 3,5.5 3,4.5 0,2 0,1 1,0 2,0 4,2", ['*'] = "2,5 2,1|0,4 4,2|0,2 4,4",
        ['('] = "3,6 1.5,4.5 1.5,1.5 3,0", [')'] = "1,6 2.5,4.5 2.5,1.5 1,0", ['-'] = "1,3 3,3", ['_'] = "0,0 4,0",
        ['='] = "0,2 4,2|0,4 4,4", ['+'] = "0,3 4,3|2,1 2,5", ['['] = "3,6 1,6 1,0 3,0", [']'] = "1,6 3,6 3,0 1,0",
        ['{'] = "3,6 2,6 1.5,5.5 1.5,3.5 0.5,3 1.5,2.5 1.5,0.5 2,0 3,0", ['}'] = "1,6 2,6 2.5,5.5 2.5,3.5 3.5,3 2.5,2.5 2.5,0.5 2,0 1,0",
        ['\\'] = "0,6 4,0", ['|'] = "2,6 2,0", [';'] = "2,4 2,3.6|2,1.2 1.4,0", [':'] = "2,4 2,3.6|2,1.2 2,0.8", ['\''] = "2,6 2,4.5",
        ['"'] = "1,6 1,4.5|3,6 3,4.5", [','] = "2,0.8 1.3,-0.6", ['<'] = "4,6 0,3 4,0", ['.'] = "2,0.4 2,0", ['>'] = "0,6 4,3 0,0",
        ['/'] = "0,0 4,6", ['?'] = "0,5 1,6 3,6 4,5 4,4 2,3 2,2|2,0.4 2,0",
        // lowercase (x-height 4, descenders to -2): only used case-sensitively (displays); keycap legends are upper case
        ['a'] = "4,4 4,0|4,3 3,4 1,4 0,3 0,1 1,0 3,0 4,1", ['b'] = "0,6 0,0|0,3 1,4 3,4 4,3 4,1 3,0 1,0 0,1",
        ['c'] = "4,4 1,4 0,3 0,1 1,0 4,0", ['d'] = "4,6 4,0|4,3 3,4 1,4 0,3 0,1 1,0 3,0 4,1",
        ['e'] = "0,2 4,2 4,3 3,4 1,4 0,3 0,1 1,0 4,0", ['f'] = "4,6 2,6 1,5 1,0|0,4 3,4",
        ['g'] = "4,4 4,-1 3,-2 0,-2|4,3 3,4 1,4 0,3 0,1 1,0 3,0 4,1", ['h'] = "0,6 0,0|0,3 1,4 3,4 4,3 4,0",
        ['i'] = "2,4 2,0|2,6 2,5.5", ['j'] = "3,4 3,-1 2,-2 0,-2|3,6 3,5.5", ['k'] = "0,6 0,0|4,4 1,2 0,2|1,2 4,0",
        ['l'] = "1,6 2,6 2,1 3,0", ['m'] = "0,4 0,0|0,3 1,4 2,3 2,0|2,3 3,4 4,3 4,0", ['n'] = "0,4 0,0|0,3 1,4 3,4 4,3 4,0",
        ['o'] = "1,0 0,1 0,3 1,4 3,4 4,3 4,1 3,0 1,0", ['p'] = "0,4 0,-2|0,3 1,4 3,4 4,3 4,1 3,0 1,0 0,1",
        ['q'] = "4,4 4,-2|4,3 3,4 1,4 0,3 0,1 1,0 3,0 4,1", ['r'] = "0,4 0,0|0,2 2,4 4,4",
        ['s'] = "4,4 1,4 0,3 1,2 3,2 4,1 3,0 0,0", ['t'] = "1,6 1,1 2,0 4,0|0,4 3,4", ['u'] = "0,4 0,1 1,0 3,0 4,1|4,4 4,0",
        ['v'] = "0,4 2,0 4,4", ['w'] = "0,4 1,0 2,2 3,0 4,4", ['x'] = "0,4 4,0|0,0 4,4", ['y'] = "0,4 2,0|4,4 1,-2",
        ['z'] = "0,4 4,4 0,0 4,0",
        [KeyboardLayout.Left] = "4,3 0,3|1.5,4.5 0,3 1.5,1.5", [KeyboardLayout.Right] = "0,3 4,3|2.5,4.5 4,3 2.5,1.5",
        [KeyboardLayout.Up] = "2,0 2,6|0.5,4.5 2,6 3.5,4.5", [KeyboardLayout.Down] = "2,6 2,0|0.5,1.5 2,0 3.5,1.5",
        [KeyboardLayout.IcoWin] = "0,0 1.7,0 1.7,2.7 0,2.7 0,0|2.3,0 4,0 4,2.7 2.3,2.7 2.3,0|0,3.3 1.7,3.3 1.7,6 0,6 0,3.3|2.3,3.3 4,3.3 4,6 2.3,6 2.3,3.3",
        [KeyboardLayout.IcoMenu] = "0,0 4,0 4,6 0,6 0,0|1,4.5 3,4.5|1,3 3,3|1,1.5 3,1.5",
        [KeyboardLayout.IcoPlay] = "1,1 1,5 4,3 1,1", [KeyboardLayout.IcoStop] = "1,1 1,5 4,5 4,1 1,1",
        [KeyboardLayout.IcoPrev] = "1,1 1,5|4,1 2,3 4,5", [KeyboardLayout.IcoNext] = "4,1 4,5|1,1 3,3 1,5",
        [KeyboardLayout.IcoVolDown] = "0,2 1,2 2.5,0.5 2.5,5.5 1,4 0,4 0,2|3.2,3 4.2,3",
        [KeyboardLayout.IcoVolUp] = "0,2 1,2 2.5,0.5 2.5,5.5 1,4 0,4 0,2|3.2,3 4.4,3|3.8,2.4 3.8,3.6",
        [KeyboardLayout.IcoMute] = "0,2 1,2 2.5,0.5 2.5,5.5 1,4 0,4 0,2|3,2 4.4,4|3,4 4.4,2",
        [KeyboardLayout.IcoHome] = "0,3 2,5.5 4,3|0.6,3.6 0.6,0 3.4,0 3.4,3.6", [KeyboardLayout.IcoMail] = "0,1 4,1 4,5 0,5 0,1|0,5 2,3 4,5",
        [KeyboardLayout.IcoCalc] = "0.5,0 3.5,0 3.5,6 0.5,6 0.5,0|1.2,4.5 2.8,4.5|1.2,3 1.4,3|2.6,3 2.8,3|1.2,1.5 1.4,1.5|2.6,1.5 2.8,1.5",
        [KeyboardLayout.IcoMedia] = "0,0 4,0 4,6 0,6 0,0|1.5,2 1.5,4 3,3 1.5,2", [KeyboardLayout.IcoSearch] = "0.5,3.5 1.5,4.5 2.5,4.5 3.5,3.5 3.5,2.5 2.5,1.5 1.5,1.5 0.5,2.5 0.5,3.5|3.2,1.8 4.2,0.6",
        [KeyboardLayout.IcoLock] = "0.5,0 3.5,0 3.5,3 0.5,3 0.5,0|1.2,3 1.2,4.6 2,5.4 2.8,4.6 2.8,3",
        [KeyboardLayout.IcoEnter] = "4,6 4,3 0,3|1.5,4.5 0,3 1.5,1.5", [KeyboardLayout.IcoBackspace] = "4.5,3 0,3|1.5,4.5 0,3 1.5,1.5",
        [KeyboardLayout.IcoCaps] = "0,0 4,0 4,6 0,6 0,0|1,1.2 1,3.8 2,4.8 3,3.8 3,1.2|1,2.6 3,2.6",
        [KeyboardLayout.IcoScroll] = "0,0 4,0 4,6 0,6 0,0|2,1 2,5|1,4 2,5 3,4|1,2 2,1 3,2",
    };

    internal struct Stroke { public Vector2 a, b; public float w; public bool lit; }

    /// <summary>A drawing for one cell: strokes in mm about the cell centre (x right, y toward the back of the key).</summary>
    public class Cell
    {
        public Vector2 sizeMm;
        readonly List<Stroke> strokes = new List<Stroke>();
        internal List<Stroke> Strokes => strokes;
        public Rect uv;   // filled by Build

        public void Line(Vector2 a, Vector2 b, float w, bool lit) => strokes.Add(new Stroke { a = a, b = b, w = w, lit = lit });

        /// <summary>Text centred at <paramref name="c"/>, <paramref name="h"/> mm tall, squeezed to fit <paramref name="maxW"/> mm.</summary>
        public void Text(string s, Vector2 c, float h, bool lit, float maxW = 1e9f)
        {
            if (string.IsNullOrEmpty(s)) return;
            float unit = h / 6f, adv = 5.5f;
            float wUnits = s.Length * adv - 1.5f;
            if (wUnits * unit > maxW) unit = maxW / wUnits;
            float sw = Mathf.Max(0.28f, 0.13f * unit * 6f);
            float x0 = c.x - wUnits * unit * 0.5f, y0 = c.y - 3f * unit;
            for (int i = 0; i < s.Length; i++)
            {
                if (!Glyphs.TryGetValue(char.ToUpperInvariant(s[i]), out var g)) continue;
                var o = new Vector2(x0 + i * adv * unit, y0);
                foreach (var (a, b) in Segments(g)) Line(o + a * unit, o + b * unit, sw, lit);
            }
        }

        public void Box(Vector2 c, Vector2 size, float w, bool lit)
        {
            Vector2 h = size * 0.5f;
            Line(c + new Vector2(-h.x, -h.y), c + new Vector2(h.x, -h.y), w, lit);
            Line(c + new Vector2(h.x, -h.y), c + new Vector2(h.x, h.y), w, lit);
            Line(c + new Vector2(h.x, h.y), c + new Vector2(-h.x, h.y), w, lit);
            Line(c + new Vector2(-h.x, h.y), c + new Vector2(-h.x, -h.y), w, lit);
        }
    }

    /// <summary>A glyph's strokes in font units (4 x 6 grid, y up); a single point is a zero-length segment (a dot).</summary>
    static IEnumerable<(Vector2 a, Vector2 b)> Segments(string glyph)
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        foreach (var poly in glyph.Split('|'))
        {
            var pts = poly.Split(' ');
            Vector2 prev = default;
            for (int j = 0; j < pts.Length; j++)
            {
                var xy = pts[j].Split(',');
                var p = new Vector2(float.Parse(xy[0], inv), float.Parse(xy[1], inv));
                if (j > 0) yield return (prev, p);
                else if (pts.Length == 1) yield return (p, p);
                prev = p;
            }
        }
    }

    /// <summary>Advance of one character in cap heights (the font is monospaced).</summary>
    public const float AdvancePerCap = 5.5f / 6f;

    /// <summary>
    /// Rasterises text in this stroke font into a coverage buffer (w x h, row 0 = bottom), case-sensitive (lowercase has
    /// its own glyphs; anything without a glyph is a blank of one advance). For displays. <paramref name="capPx"/> = height of
    /// a capital, <paramref name="strokePx"/> = line width.
    /// </summary>
    public static void RasterText(float[] cov, int w, int h, string s, Vector2 leftBaselinePx, float capPx, float strokePx)
    {
        float unit = capPx / 6f, adv = 5.5f;
        var clip = new RectInt(0, 0, w, h);
        for (int i = 0; i < s.Length; i++)
        {
            if (!Glyphs.TryGetValue(s[i], out var g) && !Glyphs.TryGetValue(char.ToUpperInvariant(s[i]), out g)) continue;
            var o = leftBaselinePx + new Vector2(i * adv * unit, 0);
            foreach (var (a, b) in Segments(g)) RasterPx(cov, w, clip, o + a * unit, o + b * unit, strokePx * 0.5f);
        }
    }

    /// <summary>Colours (sRGB) of the albedo map.</summary>
    public static Color Base = new Color(0.075f, 0.075f, 0.08f), LitInk = new Color(0.62f, 0.58f, 0.58f), PrintedInk = new Color(0.86f, 0.86f, 0.86f);

    /// <summary>Lays out the cells, draws them, returns albedo + emission textures. Cell 0 is reserved: plain keycap plastic
    /// (for the keycap walls). Each cell's <see cref="Cell.uv"/> is set.</summary>
    public static (Texture2D albedo, Texture2D emission, Rect plainUv) Build(List<Cell> cells, int atlasWidth = 2048)
    {
        // shelf packing
        int x = Pad + 8 + Pad, y = Pad, shelf = 8 + Pad;
        var place = new List<RectInt>();
        foreach (var c in cells)
        {
            int w = Mathf.CeilToInt(c.sizeMm.x * PxPerMm), h = Mathf.CeilToInt(c.sizeMm.y * PxPerMm);
            if (x + w + Pad > atlasWidth) { x = Pad; y += shelf + Pad; shelf = 0; }
            place.Add(new RectInt(x, y, w, h));
            x += w + Pad;
            shelf = Mathf.Max(shelf, h);
        }
        int height = Mathf.NextPowerOfTwo(y + shelf + Pad);
        var lit = new float[atlasWidth * height];
        var printed = new float[atlasWidth * height];
        for (int i = 0; i < cells.Count; i++)
        {
            var r = place[i];
            var c = cells[i];
            c.uv = new Rect((float)r.x / atlasWidth, (float)r.y / height, (float)r.width / atlasWidth, (float)r.height / height);
            Vector2 origin = new Vector2(r.x + r.width * 0.5f, r.y + r.height * 0.5f);
            foreach (var s in c.Strokes) Raster(s.lit ? lit : printed, atlasWidth, r, origin, s);
        }
        var albedo = new Texture2D(atlasWidth, height, TextureFormat.RGB24, true) { name = "Keycap legends (albedo)", wrapMode = TextureWrapMode.Clamp, anisoLevel = 4 };
        var emission = new Texture2D(atlasWidth, height, TextureFormat.RGB24, true) { name = "Keycap legends (backlight)", wrapMode = TextureWrapMode.Clamp, anisoLevel = 4 };
        var a = new Color32[atlasWidth * height];
        var e = new Color32[atlasWidth * height];
        Color32 base32 = Base;
        for (int i = 0; i < a.Length; i++)
        {
            float l = lit[i], p = printed[i];
            if (l <= 0 && p <= 0) { a[i] = base32; e[i] = new Color32(0, 0, 0, 255); continue; }
            Color col = Color.Lerp(Base, LitInk, l);
            col = Color.Lerp(col, PrintedInk, p);
            a[i] = col;
            byte eb = (byte)Mathf.RoundToInt(255 * l * (1 - p));
            e[i] = new Color32(eb, eb, eb, 255);
        }
        albedo.SetPixels32(a); albedo.Apply(true, true);
        emission.SetPixels32(e); emission.Apply(true, true);
        var plain = new Rect((Pad + 4f) / atlasWidth, (Pad + 4f) / height, 0, 0);
        return (albedo, emission, plain);
    }

    static void Raster(float[] buf, int stride, RectInt cell, Vector2 origin, Stroke s) =>
        RasterPx(buf, stride, cell, origin + s.a * PxPerMm, origin + s.b * PxPerMm, s.w * 0.5f * PxPerMm);

    /// <summary>Anti-aliased capsule from a to b (pixels, half width hw) into buf, max-blended, clipped to <paramref name="clip"/>.</summary>
    static void RasterPx(float[] buf, int stride, RectInt clip, Vector2 a, Vector2 b, float hw)
    {
        int x0 = Mathf.Max(clip.xMin, Mathf.FloorToInt(Mathf.Min(a.x, b.x) - hw - 1)), x1 = Mathf.Min(clip.xMax - 1, Mathf.CeilToInt(Mathf.Max(a.x, b.x) + hw + 1));
        int y0 = Mathf.Max(clip.yMin, Mathf.FloorToInt(Mathf.Min(a.y, b.y) - hw - 1)), y1 = Mathf.Min(clip.yMax - 1, Mathf.CeilToInt(Mathf.Max(a.y, b.y) + hw + 1));
        Vector2 ab = b - a;
        float len2 = Mathf.Max(ab.sqrMagnitude, 1e-6f);
        for (int py = y0; py <= y1; py++)
        for (int px = x0; px <= x1; px++)
        {
            var p = new Vector2(px + 0.5f, py + 0.5f);
            float t = Mathf.Clamp01(Vector2.Dot(p - a, ab) / len2);
            float d = (a + ab * t - p).magnitude;
            float cov = Mathf.Clamp01(hw - d + 0.5f);
            int i = py * stride + px;
            if (cov > buf[i]) buf[i] = cov;
        }
    }
}
