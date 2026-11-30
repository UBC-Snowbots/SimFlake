using UnityEngine;

/// <summary>
/// A mechanical keyboard switch: force curve, contact points, moving masses and how loud each mechanical event is.
/// <see cref="KeyboardKey"/> runs it on every key; <see cref="KeyboardSound"/> turns its events into sound.
///
/// Default values = **Outemu Blue** (clicky, click-jacket stem), the switch in the Redragon K552 that the URC 2027 rules link
/// ("Cherry MX Blue equivalent" in the Amazon listing's name). Force numbers are RTINGS' measured curve (initial 34 gf,
/// tactile peak 57 gf, actuation 39 gf at 1.9 mm, bottom-out 61 gf at 3.7 mm); the spec sheet says 50 gf / 4 mm.
/// Everything else (peak position, reset point, upstroke curve, masses, acoustics) is an **estimate**, marked in the tooltips.
///
/// How a click-jacket switch works (and what the model does):
///   - Down from the top, the jacket rides over a leaf: force climbs to the tactile peak (<see cref="peakTravel"/>), then
///     the jacket snaps down past it: force drops at once (the "snapped" curve) and the jacket hits the bottom housing
///     = the CLICK (energy = the leaf's stored energy).
///   - The electrical contact closes at <see cref="actuation"/> (key down) and opens again above <see cref="resetPoint"/>.
///   - At <see cref="totalTravel"/> the stem bottoms out (plastic on plastic); on the way back the stem hits the top housing.
///   - Going up, the jacket is dragged back over the leaf below <see cref="jacketReset"/>: a softer second click.
///   - Friction: the down curves include it, the up curves don't (up = down - 2 x friction).
/// </summary>
[CreateAssetMenu(menuName = "SimFlake/Key Switch Spec", fileName = "KeySwitch")]
public class KeySwitchSpec : ScriptableObject
{
    public enum Kind { Clicky, Tactile, Linear }

    [Header("Switch")]
    public string displayName = "Outemu Blue (clicky)";
    public Kind kind = Kind.Clicky;

    [Header("Travel (mm)")]
    [Tooltip("Stem travel to the bottom (mm). RTINGS measured 3.7 (spec sheet 4.0).")]
    public float totalTravel = 3.7f;
    [Tooltip("Electrical contact closes here going down (mm). RTINGS: 1.9.")]
    public float actuation = 1.9f;
    [Tooltip("Contact opens again above this going up (mm). Estimate (click-jacket switches reset ~0.4 mm above actuation).")]
    public float resetPoint = 1.5f;
    [Tooltip("Where the tactile peak / click is (mm). Estimate (just before actuation, as on MX-style blues).")]
    public float peakTravel = 1.45f;
    [Tooltip("Going up, the jacket is dragged back over the leaf here (mm): the soft upstroke click. Estimate.")]
    public float jacketReset = 1.1f;

    [Header("Force (gf) at travel points (mm), going down")]
    [Tooltip("Before the click: (mm, gf) pairs. RTINGS: 34 gf at the top, 57 gf peak.")]
    public Vector2[] downArmed = { new Vector2(0f, 34f), new Vector2(0.5f, 40f), new Vector2(1.0f, 48f), new Vector2(1.45f, 57f) };
    [Tooltip("After the click (jacket below the leaf): (mm, gf). RTINGS: 39 gf at actuation (1.9 mm), 61 gf at bottom-out.")]
    public Vector2[] downSnapped = { new Vector2(0f, 31f), new Vector2(1.45f, 36f), new Vector2(1.9f, 39f), new Vector2(3.0f, 47f), new Vector2(3.5f, 52f), new Vector2(3.7f, 61f) };
    [Tooltip("Sliding friction of the stem (gf). The up curves are the down curves minus twice this. Estimate.")]
    public float friction = 3f;

    [Header("Moving masses (estimates)")]
    [Tooltip("Stem + spring share (g).")]
    public float stemMass = 0.45f;
    [Tooltip("ABS OEM keycap, 1u (g). Wider caps scale with their width (mostly the extra top).")]
    public float keycapMass1u = 1.9f;
    [Tooltip("Stabiliser wire + inserts on 2u and wider keys (g).")]
    public float stabiliserMass = 1.2f;

    [Header("Acoustics: fraction of each event's energy that becomes sound (estimates, not measured)")]
    [Tooltip("Click: jacket snapping onto the bottom housing. Energy = the leaf's stored energy. Set so one click is ~63 dB peak at 1 m (clicky boards measure ~60-70 dB(A) while typing).")]
    public float clickEfficiency = 4e-5f;
    [Tooltip("The upstroke jacket click is this fraction of the downstroke one (blues are quieter going up).")]
    public float upClickFraction = 0.3f;
    [Tooltip("Bottom-out: stem hitting the bottom housing. Energy = 1/2 m v^2 of the key plus what pushed it (a fingertip or gripper, up to maxPusherMass).")]
    public float bottomOutEfficiency = 2e-5f;
    [Tooltip("Top-out: stem slapping the top housing when the spring returns it. Blues clack on the way up too. Raised with bottom-out 2026-11-30 (team: more clacky).")]
    public float topOutEfficiency = 2.5e-5f;
    [Tooltip("Most of a pushing body's mass that takes part in the bottom-out impact (kg): a fingertip pad ~0.01-0.02, a stiff gripper more. Caps arm links (kilograms) to what a contact patch couples. Estimate.")]
    public float maxPusherMass = 0.03f;
    [Tooltip("Spring ping (Outemu springs ring a little): share of bottom- and top-out energy into the spring's ring.")]
    public float springPing = 0.04f;
    [Tooltip("Stabiliser rattle on 2u+ keys: share of bottom- and top-out energy.")]
    public float stabiliserRattle = 0.35f;

    [Header("Resonances (Hz) and decays (ms). Estimates from published spectra of clicky boards")]
    [Tooltip("Click-jacket click: bright and short.")]
    public Vector3[] clickModes = { new Vector3(4200, 0.6f, 1f), new Vector3(7400, 0.35f, 0.6f), new Vector3(2300, 1.0f, 0.5f) };
    [Tooltip("Stem on housing (bottom-out / top-out). Lowered and lengthened 2026-11-30 (team: blues should be more clacky).")]
    public Vector3[] stemModes = { new Vector3(2400, 1.8f, 1f), new Vector3(4800, 0.9f, 0.55f) };
    [Tooltip("Spring ping.")]
    public Vector3 springMode = new Vector3(6300, 22f, 1f);

    public const float Gf = 0.00980665f;   // N per gram-force

    /// <summary>Switch force (N) pushing the stem up at <paramref name="xMm"/> of travel, without friction (the middle of the
    /// down and up curves), for the jacket state. Friction (<see cref="FrictionN"/>) is added by the key as Coulomb friction.</summary>
    public float SpringN(float xMm, bool snapped)
    {
        var curve = snapped || kind == Kind.Linear ? downSnapped : downArmed;
        return (Sample(curve, xMm) - friction) * Gf;
    }

    public float FrictionN => friction * Gf;

    /// <summary>Elastic energy (J) the click releases: the leaf's force over the travel to the peak, minus the snapped curve.</summary>
    public float ClickEnergy()
    {
        if (kind != Kind.Clicky) return 0;
        float e = 0; int n = 40;
        for (int i = 0; i < n; i++)
        {
            float x = (i + 0.5f) / n * peakTravel;
            e += Mathf.Max(0, Sample(downArmed, x) - Sample(downSnapped, x)) * Gf * (peakTravel / n) * 0.001f;
        }
        return e;
    }

    /// <summary>Piecewise-linear lookup, held flat past the ends.</summary>
    public static float Sample(Vector2[] c, float x)
    {
        if (c == null || c.Length == 0) return 0;
        if (x <= c[0].x) return c[0].y;
        for (int i = 1; i < c.Length; i++)
            if (x <= c[i].x) return Mathf.Lerp(c[i - 1].y, c[i].y, (x - c[i - 1].x) / Mathf.Max(c[i].x - c[i - 1].x, 1e-6f));
        return c[c.Length - 1].y;
    }

    /// <summary>Moving mass (kg) of a key <paramref name="widthU"/> units wide.</summary>
    public float KeyMassKg(float widthU)
    {
        float cap = keycapMass1u * (0.45f + 0.55f * widthU);   // walls fixed, top scales with width
        float stab = widthU >= 2f ? stabiliserMass : 0;
        return (stemMass + cap + stab) * 0.001f;
    }
}
