using UnityEngine;

/// <summary>
/// The shotguns' handling sounds, synthesised once into AudioClips (no audio files), played at a point like the shot
/// (<see cref="DamageEffects.Play"/>: master volume, 3D, silent in batchmode). Each is a few transients that ring the parts
/// they hit (sums of decaying sines = the parts' bending modes) plus band-limited noise for sliding (friction):
///   - barrels: a free-free steel tube's modes f_n = (beta_n L)^2 / (2 pi L^2) sqrt(E I / rho A), beta_n L = 4.73, 7.85, 11.0.
///     Double (sawn-off, 0.36 m, 22 / 18.5 mm): ~1.0, 2.75, 5.4 kHz. Mossberg (0.47 m, 21 / 18.5 mm): ~0.56, 1.55, 3.0 kHz.
///     Held in hands they ring briefly (tau ~40-60 ms: estimate);
///   - small steel parts (top lever, latch, shell stop, extractor): a few kHz, a few ms (estimates);
///   - plastic hulls sliding in steel: noise, a soft low-passed hiss; brass rims seating: a dull click.
/// Levels are relative (no measured sound powers): set so a reload is well under the shot.
/// </summary>
public static class GunSounds
{
    const int Rate = 48000;
    static AudioClip breakOpen, breakClose, ejectPop, shellIn, rackBack, rackFwd, tubeLoad, caseLand;
    static AudioClip pistolShot, slideBack, slideHome, slideLock, magOut, magIn, hammerCock, hammerDrop, safetyClick, brassLand, magLand;

    static AudioClip Make(string name, float seconds, System.Func<float, System.Random, float> f)
    {
        int n = Mathf.CeilToInt(seconds * Rate);
        var data = new float[n];
        var rng = new System.Random(name.GetHashCode());
        float peak = 1e-6f;
        for (int i = 0; i < n; i++) { data[i] = f(i / (float)Rate, rng); peak = Mathf.Max(peak, Mathf.Abs(data[i])); }
        for (int i = 0; i < n; i++) data[i] *= 0.95f / peak;
        // fade the last 5 ms (no click at the end)
        int fade = Mathf.Min(n, Rate / 200);
        for (int i = 0; i < fade; i++) data[n - 1 - i] *= i / (float)fade;
        var c = AudioClip.Create("gun " + name, n, 1, Rate, false);
        c.SetData(data, 0);
        return c;
    }

    static float N(System.Random r) => (float)(r.NextDouble() * 2 - 1);

    /// <summary>Modes rung by a hit at <paramref name="t0"/>: frequencies (Hz), amplitudes, decay times (s).</summary>
    static float Ring(float t, float t0, float[] hz, float[] amp, float[] tau)
    {
        float u = t - t0;
        if (u < 0) return 0;
        float s = 0;
        for (int i = 0; i < hz.Length; i++) s += amp[i] * Mathf.Sin(2 * Mathf.PI * hz[i] * u) * Mathf.Exp(-u / tau[i]);
        return s * Mathf.Min(1f, u / 0.0003f);     // 0.3 ms attack: a hit, not a step
    }

    /// <summary>The contact force of a hit (Hertz: a half-sine pulse lasting the contact time <paramref name="tc"/>; its spectrum
    /// rolls off above ~1 / tc: steel on steel ~0.1 ms is bright, plastic or a padded hand ~0.5 ms dull).</summary>
    static float Click(float t, float t0, float tc, System.Random r) { float u = t - t0; return u < 0 || u > tc ? 0 : Mathf.Sin(Mathf.PI * u / tc); }

    // barrel modes (see the summary): sawn-off double, then the Mossberg
    static readonly float[] DblHz = { 1000, 1030, 2750, 2810, 5400 }, DblAmp = { 1f, 0.8f, 0.55f, 0.45f, 0.25f }, DblTau = { 0.06f, 0.055f, 0.035f, 0.03f, 0.015f };
    static readonly float[] MbHz = { 560, 1550, 3000 }, MbAmp = { 0.7f, 0.6f, 0.3f }, MbTau = { 0.05f, 0.03f, 0.015f };
    // small steel parts: lever, latch, extractor, shell stop
    static readonly float[] SmallHz = { 3300, 5100, 7900 }, SmallAmp = { 1f, 0.6f, 0.35f }, SmallTau = { 0.008f, 0.006f, 0.004f };
    // aluminium receiver (the Mossberg's): a box of 3 mm walls, a few kHz
    static readonly float[] RecvHz = { 2200, 4100, 6300 }, RecvAmp = { 0.8f, 0.5f, 0.3f }, RecvTau = { 0.012f, 0.008f, 0.005f };

    /// <summary>Double: the top lever thrown (latch click), then the barrels swinging down onto their stop (barrels ring).</summary>
    static AudioClip BreakOpenClip => breakOpen != null ? breakOpen : breakOpen = Make("break open", 0.35f, (t, r) =>
        Ring(t, 0, SmallHz, SmallAmp, SmallTau) * 0.7f + Click(t, 0, 0.00012f, r) * 0.4f
        + Ring(t, 0.15f, DblHz, DblAmp, DblTau) * 0.9f + Click(t, 0.15f, 0.0002f, r) * 0.6f);

    /// <summary>Double: barrels slammed shut (breech face on the standing breech: barrels ring hard), the latch snapping home 12 ms later.</summary>
    static AudioClip BreakCloseClip => breakClose != null ? breakClose : breakClose = Make("break close", 0.35f, (t, r) =>
        Ring(t, 0, DblHz, DblAmp, DblTau) * 1.2f + Click(t, 0, 0.0002f, r) * 1.1f
        + Ring(t, 0.012f, SmallHz, SmallAmp, SmallTau) * 0.8f + Click(t, 0.012f, 0.0001f, r) * 0.5f);

    /// <summary>Ejectors flicking the fired cases out: plastic hulls rasping out of the chambers, a brass tick from each rim.</summary>
    static AudioClip EjectPopClip
    {
        get
        {
            if (ejectPop != null) return ejectPop;
            float lp = 0, lp2 = 0;
            return ejectPop = Make("eject", 0.12f, (t, r) =>
            {
                float n = N(r); lp += (n - lp) * 0.25f; lp2 += (lp - lp2) * 0.06f;     // band ~0.5 .. 2 kHz: hulls rasping out
                float rasp = t < 0.03f ? Mathf.Sin(t / 0.03f * Mathf.PI) : 0;
                return (lp - lp2) * rasp * 1.2f + Ring(t, 0.003f, SmallHz, SmallAmp, SmallTau) * 0.5f + Click(t, 0.003f, 0.0003f, r) * 0.5f;
            });
        }
    }

    /// <summary>A shell pushed into a chamber: hull sliding (soft low hiss), then the brass rim seating (dull click + barrel ring, quiet).</summary>
    static AudioClip ShellInClip
    {
        get
        {
            if (shellIn != null) return shellIn;
            float lp = 0;
            return shellIn = Make("shell in", 0.16f, (t, r) =>
            {
                float n = N(r); lp += (n - lp) * 0.12f;             // ~1 kHz low-pass: plastic on steel
                float slide = t < 0.06f ? Mathf.Sin(t / 0.06f * Mathf.PI * 0.5f) : Mathf.Exp(-(t - 0.06f) / 0.003f);
                float seat = Click(t, 0.06f, 0.0004f, r) * 0.9f + Ring(t, 0.06f, DblHz, DblAmp, DblTau) * 0.25f;
                return lp * slide * 0.9f + seat;
            });
        }
    }

    /// <summary>Mossberg: forend pulled back (action bars and bolt sliding: rising friction noise) to the stop at the rear.</summary>
    static AudioClip RackBackClip
    {
        get
        {
            if (rackBack != null) return rackBack;
            float lp = 0, lp2 = 0;
            const float stop = 0.17f;
            return rackBack = Make("rack back", 0.3f, (t, r) =>
            {
                float n = N(r); lp += (n - lp) * 0.45f; lp2 += (lp - lp2) * 0.08f;
                float slide = t < stop ? (0.25f + 0.75f * t / stop) : Mathf.Exp(-(t - stop) / 0.004f);
                return (lp - lp2) * slide * 0.5f                                        // band ~0.6 .. 4 kHz
                       + Ring(t, 0.004f, SmallHz, SmallAmp, SmallTau) * 0.35f              // the action unlocking
                       + Ring(t, stop, RecvHz, RecvAmp, RecvTau) * 0.8f + Ring(t, stop, MbHz, MbAmp, MbTau) * 0.6f + Click(t, stop, 0.00015f, r) * 0.7f;
            });
        }
    }

    /// <summary>Mossberg: forend shoved forward, the bolt locking into the barrel extension (the loudest part of a pump).</summary>
    static AudioClip RackForwardClip
    {
        get
        {
            if (rackFwd != null) return rackFwd;
            float lp = 0, lp2 = 0;
            const float stop = 0.21f;
            return rackFwd = Make("rack forward", 0.3f, (t, r) =>
            {
                float n = N(r); lp += (n - lp) * 0.45f; lp2 += (lp - lp2) * 0.08f;
                float slide = t < stop ? (0.3f + 0.7f * t / stop) : Mathf.Exp(-(t - stop) / 0.004f);
                return (lp - lp2) * slide * 0.45f
                       + Ring(t, stop, RecvHz, RecvAmp, RecvTau) * 1.0f + Ring(t, stop, MbHz, MbAmp, MbTau) * 0.9f + Click(t, stop, 0.00015f, r) * 1.0f
                       + Ring(t, stop + 0.008f, SmallHz, SmallAmp, SmallTau) * 0.5f;    // the slide lock / carrier dropping
            });
        }
    }

    /// <summary>Mossberg: a shell thumbed into the tube (past the shell stop: two ticks) against the follower spring (a short twang).</summary>
    static AudioClip TubeLoadClip
    {
        get
        {
            if (tubeLoad != null) return tubeLoad;
            float lp = 0;
            return tubeLoad = Make("tube load", 0.25f, (t, r) =>
            {
                float n = N(r); lp += (n - lp) * 0.15f;
                float slide = t < 0.12f ? Mathf.Sin(t / 0.12f * Mathf.PI) : 0;
                return lp * slide * 0.5f
                       + Ring(t, 0.01f, SmallHz, SmallAmp, SmallTau) * 0.5f            // carrier pushed up
                       + Ring(t, 0.12f, SmallHz, SmallAmp, SmallTau) * 0.8f + Click(t, 0.12f, 0.0001f, r) * 0.4f   // shell stop snaps behind the rim
                       + Mathf.Sin(2 * Mathf.PI * 380 * t) * Mathf.Exp(-t / 0.05f) * 0.15f * Mathf.Min(1, t / 0.02f);   // spring
            });
        }
    }

    /// <summary>A spent case landing: a plastic hull's thock (hollow, a couple of kHz) and the brass head's tick.</summary>
    static AudioClip CaseLandClip => caseLand != null ? caseLand : caseLand = Make("case land", 0.08f, (t, r) =>
        Ring(t, 0, new[] { 1700f, 3900f, 6200f }, new[] { 1f, 0.5f, 0.35f }, new[] { 0.006f, 0.004f, 0.003f }) + Click(t, 0, 0.0005f, r) * 0.6f);

    // ------------------------------------------------------------------ M1911A1 (PistolItem)
    // Slide: a steel box beam 0.19 m long, 23 x 26 mm with a 15 x 18 mm hollow: free-free bending (as for the barrels above)
    // ~4.4 and ~12 kHz. Frame (with the grip, heavier, clamped by the hand): ~2.6 / 6.8 kHz, damped fast (estimate). Barrel
    // (128 mm, 17.5 / 11.5 mm tube): ~5.7 kHz. Brass case: the wall's ring modes (thin cylinder, R 5.8 mm, wall ~0.4 mm,
    // n = 2, 3): ~5.6 and ~16 kHz. Magazine: a thin steel box, ~1.8 / 3.4 / 5.9 kHz (estimate).
    static readonly float[] SlideHz = { 4400, 4470, 12050 }, SlideAmp = { 1f, 0.7f, 0.35f }, SlideTau = { 0.018f, 0.015f, 0.006f };
    static readonly float[] FrameHz = { 2600, 6800 }, FrameAmp = { 0.8f, 0.4f }, FrameTau = { 0.008f, 0.004f };
    static readonly float[] PBarrelHz = { 5740 }, PBarrelAmp = { 0.5f }, PBarrelTau = { 0.012f };
    static readonly float[] BrassHz = { 5600, 5680, 15900 }, BrassAmp = { 1f, 0.6f, 0.4f }, BrassTau = { 0.03f, 0.025f, 0.01f };
    static readonly float[] MagHz = { 1800, 3400, 5900 }, MagAmp = { 1f, 0.6f, 0.35f }, MagTau = { 0.014f, 0.01f, 0.006f };

    /// <summary>Times in the shot clip of the slide hitting the frame and slamming home (PistolItem's slide model, at
    /// <see cref="PistolItem.SlideKick"/>: ~6 ms and ~21 ms; logged by --pistol-shots).</summary>
    public const float ShotSlideBackAt = 0.006f, ShotSlideHomeAt = 0.021f;

    /// <summary>.45 ACP from a 5" barrel: subsonic (no bullet crack), so the report is the muzzle blast: a ~1 ms N-wave, a
    /// short broadband roar, a low thump; the slide hitting the frame and slamming home right after; the slap back off the terrain.
    /// Snappier and less boomy than the 12 gauge (much less powder: ~0.3 g against ~2 g).</summary>
    static AudioClip PistolShotClip
    {
        get
        {
            if (pistolShot != null) return pistolShot;
            float lp1 = 0, lp2 = 0, lpEcho = 0;
            return pistolShot = Make("pistol shot", 1.3f, (t, r) =>
            {
                float crack = t < 0.0011f ? (t < 0.00055f ? 1f : -1f) * (1 - t / 0.0011f) : 0;
                float n = N(r);
                lp1 += (n - lp1) * 0.45f;                  // ~4 kHz
                lp2 += (n - lp2) * 0.05f;                  // ~400 Hz
                float roar = lp1 * Mathf.Exp(-t / 0.022f) * 0.9f + lp2 * Mathf.Exp(-t / 0.11f) * 1.5f;
                float thump = Mathf.Sin(2 * Mathf.PI * (115f - 35f * t) * t) * Mathf.Exp(-t / 0.06f) * 0.55f;
                float mech = Ring(t, ShotSlideBackAt, FrameHz, FrameAmp, FrameTau) * 0.12f + Ring(t, ShotSlideHomeAt, SlideHz, SlideAmp, SlideTau) * 0.1f;
                float te = t - 0.35f;
                lpEcho += (n - lpEcho) * 0.025f;
                float echo = te > 0 ? lpEcho * Mathf.Exp(-te / 0.22f) * 1.1f * Mathf.Min(1, te / 0.02f) : 0;
                return crack * 1.4f + roar + thump + mech + echo;
            });
        }
    }

    /// <summary>The slide pulled back by hand: rails rasping, the hammer pushed back over the sear (two ticks), the slide's
    /// stop on the recoil spring guide.</summary>
    static AudioClip SlideBackClip
    {
        get
        {
            if (slideBack != null) return slideBack;
            float lp = 0, lp2 = 0;
            const float stop = 0.09f;
            return slideBack = Make("slide back", 0.2f, (t, r) =>
            {
                float n = N(r); lp += (n - lp) * 0.5f; lp2 += (lp - lp2) * 0.1f;
                float slide = t < stop ? 0.3f + 0.7f * t / stop : Mathf.Exp(-(t - stop) / 0.003f);
                return (lp - lp2) * slide * 0.45f
                       + Ring(t, 0.002f, SmallHz, SmallAmp, SmallTau) * 0.35f                        // the barrel unlocking
                       + Ring(t, 0.03f, SmallHz, SmallAmp, SmallTau) * 0.4f + Click(t, 0.03f, 0.0001f, r) * 0.2f   // hammer over the sear
                       + Ring(t, stop, SlideHz, SlideAmp, SlideTau) * 0.5f + Ring(t, stop, FrameHz, FrameAmp, FrameTau) * 0.4f + Click(t, stop, 0.00015f, r) * 0.4f;
            });
        }
    }

    /// <summary>The slide slamming home: the barrel's lugs locking into the slide (slide, barrel and frame ring together), the
    /// disconnector ticking up a few ms later.</summary>
    static AudioClip SlideHomeClip => slideHome != null ? slideHome : slideHome = Make("slide home", 0.22f, (t, r) =>
        Ring(t, 0, SlideHz, SlideAmp, SlideTau) * 1.1f + Ring(t, 0, PBarrelHz, PBarrelAmp, PBarrelTau) * 0.6f
        + Ring(t, 0, FrameHz, FrameAmp, FrameTau) * 0.7f + Click(t, 0, 0.0001f, r) * 1.0f
        + Ring(t, 0.004f, SmallHz, SmallAmp, SmallTau) * 0.3f);

    /// <summary>The slide caught by the slide stop (locked open): a duller clack, the slide ringing.</summary>
    static AudioClip SlideLockClip => slideLock != null ? slideLock : slideLock = Make("slide lock", 0.2f, (t, r) =>
        Ring(t, 0, SlideHz, SlideAmp, SlideTau) * 0.8f + Ring(t, 0, SmallHz, SmallAmp, SmallTau) * 0.6f + Click(t, 0, 0.0002f, r) * 0.7f);

    /// <summary>Magazine catch pressed: its click, then the magazine scraping out of the well.</summary>
    static AudioClip MagOutClip
    {
        get
        {
            if (magOut != null) return magOut;
            float lp = 0;
            return magOut = Make("mag out", 0.16f, (t, r) =>
            {
                float n = N(r); lp += (n - lp) * 0.3f;
                float scrape = t > 0.008f && t < 0.06f ? Mathf.Sin((t - 0.008f) / 0.052f * Mathf.PI) : 0;
                return Ring(t, 0, SmallHz, SmallAmp, SmallTau) * 0.6f + Click(t, 0, 0.00012f, r) * 0.4f
                       + lp * scrape * 0.35f + Ring(t, 0.01f, MagHz, MagAmp, MagTau) * 0.25f;
            });
        }
    }

    /// <summary>A magazine pushed in: steel sliding in the well, the catch snapping into its notch, the palm seating it.</summary>
    static AudioClip MagInClip
    {
        get
        {
            if (magIn != null) return magIn;
            float lp = 0;
            const float snap = 0.07f;
            return magIn = Make("mag in", 0.22f, (t, r) =>
            {
                float n = N(r); lp += (n - lp) * 0.3f;
                float scrape = t < snap ? Mathf.Sin(t / snap * Mathf.PI * 0.5f) : Mathf.Exp(-(t - snap) / 0.002f);
                return lp * scrape * 0.3f + Ring(t, 0, MagHz, MagAmp, MagTau) * 0.2f
                       + Ring(t, snap, SmallHz, SmallAmp, SmallTau) * 0.9f + Click(t, snap, 0.0001f, r) * 0.6f
                       + Ring(t, snap, FrameHz, FrameAmp, FrameTau) * 0.4f + Click(t, snap + 0.004f, 0.001f, r) * 0.5f;   // the palm (soft)
            });
        }
    }

    /// <summary>Hammer thumbed back: past the half-cock notch, then into full cock (two sear clicks).</summary>
    static AudioClip HammerCockClip => hammerCock != null ? hammerCock : hammerCock = Make("hammer cock", 0.12f, (t, r) =>
        Ring(t, 0, SmallHz, SmallAmp, SmallTau) * 0.5f + Click(t, 0, 0.0001f, r) * 0.3f
        + Ring(t, 0.055f, SmallHz, SmallAmp, SmallTau) * 0.9f + Click(t, 0.055f, 0.0001f, r) * 0.5f);

    /// <summary>Hammer falling on an empty chamber: a sharp click through the slide.</summary>
    static AudioClip HammerDropClip => hammerDrop != null ? hammerDrop : hammerDrop = Make("hammer drop", 0.12f, (t, r) =>
        Ring(t, 0, SmallHz, SmallAmp, SmallTau) * 0.8f + Ring(t, 0, SlideHz, SlideAmp, SlideTau) * 0.35f + Click(t, 0, 0.00008f, r) * 0.7f);

    /// <summary>Thumb safety or slide stop flicked: one small detent click.</summary>
    static AudioClip SafetyClickClip => safetyClick != null ? safetyClick : safetyClick = Make("safety", 0.06f, (t, r) =>
        Ring(t, 0, SmallHz, SmallAmp, SmallTau) * 0.8f + Click(t, 0, 0.0001f, r) * 0.4f);

    /// <summary>A .45 case landing: the brass wall rings (high, bright, long).</summary>
    static AudioClip BrassLandClip => brassLand != null ? brassLand : brassLand = Make("brass land", 0.12f, (t, r) =>
        Ring(t, 0, BrassHz, BrassAmp, BrassTau) + Click(t, 0, 0.00015f, r) * 0.4f);

    /// <summary>A magazine landing: a dull knock and the thin steel box ringing.</summary>
    static AudioClip MagLandClip => magLand != null ? magLand : magLand = Make("mag land", 0.12f, (t, r) =>
        Ring(t, 0, MagHz, MagAmp, MagTau) * 0.7f + Click(t, 0, 0.0008f, r) * 0.8f);

    public static void PistolShot(Vector3 p) => DamageEffects.Play(PistolShotClip, p, 0.9f, Random.Range(0.97f, 1.03f), 3f);
    public static void SlideBack(Vector3 p) => DamageEffects.Play(SlideBackClip, p, 0.35f, Vary, 1f);
    /// <summary>Louder the faster it comes home (m/s: ~4 when let go from the back).</summary>
    public static void SlideHome(Vector3 p, float speed) => DamageEffects.Play(SlideHomeClip, p, Mathf.Clamp(speed / 4f, 0.15f, 1f) * 0.55f, Vary, 1f);
    public static void SlideLock(Vector3 p) => DamageEffects.Play(SlideLockClip, p, 0.45f, Vary, 1f);
    public static void MagOut(Vector3 p) => DamageEffects.Play(MagOutClip, p, 0.35f, Vary, 1f);
    public static void MagIn(Vector3 p) => DamageEffects.Play(MagInClip, p, 0.45f, Vary, 1f);
    public static void HammerCock(Vector3 p) => DamageEffects.Play(HammerCockClip, p, 0.3f, Vary, 1f);
    public static void HammerDrop(Vector3 p) => DamageEffects.Play(HammerDropClip, p, 0.3f, Vary, 1f);
    public static void SafetyClick(Vector3 p) => DamageEffects.Play(SafetyClickClip, p, 0.2f, Vary, 1f);

    /// <summary>Something spent landing: 0 = a shotgun hull, 1 = a .45 case (or round), 2 = a magazine.</summary>
    public static void Land(int kind, Vector3 p, float speed)
    {
        if (kind == 0) { CaseLand(p, speed); return; }
        if (speed < 0.3f) return;
        if (kind == 1) DamageEffects.Play(BrassLandClip, p, Mathf.Clamp01(speed / 4f) * 0.22f, Random.Range(0.9f, 1.15f), 0.6f);
        else DamageEffects.Play(MagLandClip, p, Mathf.Clamp01(speed / 4f) * 0.35f, Random.Range(0.9f, 1.1f), 0.8f);
    }

    static float Vary => Random.Range(0.95f, 1.05f);
    public static void BreakOpen(Vector3 p) => DamageEffects.Play(BreakOpenClip, p, 0.45f, Vary, 1f);
    public static void BreakClose(Vector3 p) => DamageEffects.Play(BreakCloseClip, p, 0.6f, Vary, 1f);
    public static void EjectPop(Vector3 p) => DamageEffects.Play(EjectPopClip, p, 0.3f, Vary, 1f);
    public static void ShellIn(Vector3 p) => DamageEffects.Play(ShellInClip, p, 0.3f, Vary, 1f);
    public static void RackBack(Vector3 p) => DamageEffects.Play(RackBackClip, p, 0.5f, Vary, 1f);
    public static void RackForward(Vector3 p) => DamageEffects.Play(RackForwardClip, p, 0.6f, Vary, 1f);
    public static void TubeLoad(Vector3 p) => DamageEffects.Play(TubeLoadClip, p, 0.3f, Vary, 1f);
    /// <summary>A case hitting the ground at <paramref name="speed"/> m/s (quiet; louder and brighter when faster).</summary>
    public static void CaseLand(Vector3 p, float speed)
    {
        if (speed < 0.4f) return;
        DamageEffects.Play(CaseLandClip, p, Mathf.Clamp01(speed / 4f) * 0.25f, Random.Range(0.85f, 1.2f), 0.6f);
    }

    /// <summary>Tests: write every clip as a 16-bit WAV into <paramref name="dir"/> (to look at the spectra, or listen).</summary>
    public static void WriteWavs(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        foreach (var c in new[] { BreakOpenClip, BreakCloseClip, EjectPopClip, ShellInClip, RackBackClip, RackForwardClip, TubeLoadClip, CaseLandClip,
                                  PistolShotClip, SlideBackClip, SlideHomeClip, SlideLockClip, MagOutClip, MagInClip, HammerCockClip, HammerDropClip, SafetyClickClip, BrassLandClip, MagLandClip })
        {
            var d = new float[c.samples];
            c.GetData(d, 0);
            using var w = new System.IO.BinaryWriter(System.IO.File.Create(System.IO.Path.Combine(dir, c.name.Replace(' ', '_') + ".wav")));
            w.Write(System.Text.Encoding.ASCII.GetBytes("RIFF")); w.Write(36 + d.Length * 2); w.Write(System.Text.Encoding.ASCII.GetBytes("WAVEfmt "));
            w.Write(16); w.Write((short)1); w.Write((short)1); w.Write(Rate); w.Write(Rate * 2); w.Write((short)2); w.Write((short)16);
            w.Write(System.Text.Encoding.ASCII.GetBytes("data")); w.Write(d.Length * 2);
            foreach (float x in d) w.Write((short)Mathf.Clamp(Mathf.RoundToInt(x * 32767f), -32768, 32767));
        }
    }
}
