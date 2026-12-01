using UnityEngine;

/// <summary>
/// One e-paper display module: panel geometry, optics and refresh behaviour. Defaults = the **Waveshare 4.2inch e-Paper Module**
/// (400x300, black/white, SPI), the display URC 2027 links for Autonomous Typing (rule 1.d.ii, Amazon ASIN B074NR1SW2). A different
/// display (the Q&A says "4.3 inch"; the team is checking) is a new asset of this type, not new code.
///
/// Sources (read 2026-11-30):
///   - Waveshare "4.2inch e-Paper" specification PDF (rev. 2020): mechanical table, mechanical drawing p.5, optical table §9.
///   - Waveshare product page / wiki: driver board 103.0 x 78.5 mm, refresh times.
/// Geometry is in the landscape view (400 px across): x right, y up, mm from the glass's bottom-left corner. The driver IC strip
/// (where the flex cable leaves) is at the bottom; in the datasheet's portrait drawing it is the right-hand edge.
/// </summary>
[CreateAssetMenu(menuName = "SimFlake/E-Paper Spec", fileName = "EPaper")]
public class EPaperSpec : ScriptableObject
{
    public string displayName = "Waveshare 4.2inch e-Paper Module (V1)";

    [Header("Panel (spec: mechanical table and drawing)")]
    public Vector2Int resolution = new Vector2Int(400, 300);
    [Tooltip("Glass outline (mm): 91.0 x 77.0 x 1.18.")]
    public Vector2 glass = new Vector2(91f, 77f);
    public float glassThickness = 1.18f;
    [Tooltip("Active area (mm) from the glass's bottom-left: 84.8 x 63.6, 3.1 mm from the top, left and right edges, 10.3 mm from the IC edge.")]
    public Rect activeArea = new Rect(3.1f, 10.3f, 84.8f, 63.6f);
    [Tooltip("Front-plane laminate (the e-ink film, 'FPL') 86.8 x 69.0: 1 mm past the active area, 4.4 mm on the IC side. Its border shows the border colour.")]
    public Rect film = new Rect(2.1f, 5.9f, 86.8f, 69.0f);
    [Tooltip("Glass strip that carries the driver IC (chip on glass, under RTV silicone): from the glass edge to the protective sheet, 4.7 mm.")]
    public float icStrip = 4.7f;
    [Tooltip("Flex cable width (mm), leaving the middle of the IC edge (drawing: 37.5 mm either side of it on the 91 mm edge).")]
    public float fpcWidth = 16f;

    [Header("Driver board (Waveshare: 103.0 x 78.5 mm)")]
    public Vector2 board = new Vector2(103f, 78.5f);
    [Tooltip("ESTIMATE: 1.6 mm FR-4.")]
    public float boardThickness = 1.6f;
    [Tooltip("ESTIMATE: where the glass's centre sits on the board (mm from the board's centre). Not on the pages read; centred.")]
    public Vector2 glassOnBoard = Vector2.zero;
    [Tooltip("ESTIMATE: mounting holes, mm in from each corner (not on the pages read).")]
    public float holeInset = 3f;
    [Tooltip("ESTIMATE: board colour (sRGB). Not stated on the pages read.")]
    public Color boardColor = new Color(0.06f, 0.06f, 0.07f);

    [Header("Optics (spec §9: 45° illumination, measured straight on)")]
    [Tooltip("White-state reflectance: 35 % typical (30 % min).")]
    [Range(0, 1)] public float whiteReflectance = 0.35f;
    [Tooltip("Contrast ratio white / dark. The spec gives only a minimum (8, indoor). ESTIMATE: 10.")]
    public float contrastRatio = 10f;
    [Tooltip("Smoothness of the antiglare hard-coated front (Standard shader). ESTIMATE.")]
    [Range(0, 1)] public float smoothness = 0.3f;
    [Tooltip("Grey levels the panel can show (spec: 1-bit black/white; Waveshare's driver also does 4 greys). Text is drawn 1-bit.")]
    public int greyLevels = 2;

    [Header("Refresh (Waveshare product page / wiki, 25 °C)")]
    [Tooltip("Full refresh (flashes, clears ghosting): 5 s.")]
    public float fullRefresh = 5f;
    [Tooltip("Black/white flashes during a full refresh. ESTIMATE (the real waveform lives in the controller's OTP).")]
    public int fullFlashes = 2;
    [Tooltip("Fast refresh (flickers once): 1.5 s, V2 boards only.")]
    public float fastRefresh = 1.5f;
    public bool hasFastRefresh = false;
    [Tooltip("Partial refresh (no flicker, only changed pixels): 0.4 s on the product page (footnote: about 0.3 s).")]
    public float partialRefresh = 0.4f;
    [Tooltip("ESTIMATE: what a partial refresh leaves behind, as a fraction of the black-white range (ghosting; Waveshare: do a full refresh after several partial ones).")]
    [Range(0, 0.3f)] public float ghost = 0.05f;

    public float DarkReflectance => whiteReflectance / Mathf.Max(1f, contrastRatio);
    /// <summary>Size of one pixel (mm): 0.212 for this panel.</summary>
    public Vector2 PixelPitch => new Vector2(activeArea.width / resolution.x, activeArea.height / resolution.y);
}
