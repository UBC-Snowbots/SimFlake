using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using static SimAudio;

/// <summary>
/// A <see cref="RockPickHammer"/> (part Props).
///   - Impacts: energy J² / 2 m_eff of the collision impulse. Which of the hammer's bending modes ring (<see cref="RockPickHammer.modes"/>, from
///     a beam FE of its shape) depends on where it was hit (each mode's motion there) and on how short the contact is: a contact of
///     duration Tc is a half-sine force pulse whose spectrum falls off above ~1/(2 Tc), so the Hertz contact time decides the sound.
///     Steel on concrete (~0.1 ms) clangs; steel on soil (~1 ms) or the rubber grip (~1.5 ms) only thuds. Small bars radiate low
///     frequencies poorly (radiation efficiency (ka)²/(1+(ka)²)). Plus the floor's or ground's own thud.
///   - Scraping: sliding friction power through the head's modes as grains at slide speed / 1 mm texture (steel), quieter and duller
///     for the grip.
/// Levels = energy x efficiency (fields on the hammer, estimates). The source sits at the hammer's centre of mass.
/// </summary>
public class HammerSound : SoundEmitter
{
    RockPickHammer hammer;
    readonly ProcSynth.Ring[,] hit = new ProcSynth.Ring[3, 2];   // [part, hard?1:0]
    readonly float[,] perJoule = new float[3, 2];                 // sound J per impact J for each ring
    ProcSynth.Ring scrapeSteel, scrapeGrip;

    // Hertz contact (estimates): effective modulus (Pa) and contact radius (m) per [part, soft 0 / hard 1]
    //   steel on concrete/rock E* ~ 27 GPa (concrete 30 GPa, steel 205 GPa), corners and edges hit: R ~ 3 mm
    //   steel on soil E* ~ 30 MPa (packed desert soil), the side lands: R ~ 10 mm
    //   grip: a 5-8 mm TPR layer over the steel tang behaves like E* ~ 20 MPa; R ~ 15 mm (the grip's curvature)
    static readonly float[,] EStar = { { 30e6f, 27e9f }, { 30e6f, 27e9f }, { 12e6f, 20e6f } };
    static readonly float[,] Radius = { { 0.01f, 0.003f }, { 0.01f, 0.004f }, { 0.015f, 0.015f } };
    const float NominalSpeed = 1.5f, NominalMass = 0.3f;

    // the floor's or ground's own thud (estimates): concrete slab / packed soil
    static readonly Vector2[] Thud = { new Vector2(120f, 12f), new Vector2(260f, 6f) };   // [hard?1:0] = Hz, decay ms

    /// <summary>Hertz contact time (s) of a sphere of radius R and effective mass m hitting a half-space at v.</summary>
    public static float HertzTime(float m, float R, float eStar, float v) => 2.87f * Mathf.Pow(m * m / (R * eStar * eStar * Mathf.Max(v, 0.05f)), 0.2f);

    /// <summary>Spectrum of a half-sine force pulse of duration tc at f, relative to f = 0: |cos(pi x / 2) / (1 - x²)|, x = 2 f tc
    /// (pi/4 at x = 1). From x = 2 on, the side lobes' envelope 1 / (x² - 1) (real contacts vary, the zeros smear out).</summary>
    public static float PulseSpectrum(float f, float tc)
    {
        float x = 2f * f * tc;
        if (Mathf.Abs(x - 1f) < 1e-3f) return Mathf.PI / 4f;
        if (x < 2f) return Mathf.Abs(Mathf.Cos(Mathf.PI * x * 0.5f) / (1f - x * x));
        return 1f / (x * x - 1f);
    }

    /// <summary>Radiation efficiency of a bar ~12 mm across at f.</summary>
    public static float Radiation(float f) { float ka = 2 * Mathf.PI * f / 343f * 0.012f; return ka * ka / (1 + ka * ka); }

    static float Shape(RockPickHammer.Mode m, int part) => part == 0 ? m.head : part == 1 ? m.shank : m.grip;

    public void Init(RockPickHammer h)
    {
        hammer = h;
        int pr = (int)Part.Props;
        var modes = h.modes != null && h.modes.Length > 0 ? h.modes : RockPickHammer.DefaultModes;
        for (int part = 0; part < 3; part++)
        {
            float all = modes.Sum(m => Shape(m, part) * Shape(m, part));
            for (int hard = 0; hard < 2; hard++)
            {
                float tc = HertzTime(NominalMass, Radius[part, hard], EStar[part, hard], NominalSpeed);
                // share of an ideal impulse's modal energy that this contact puts in each mode and that gets radiated
                var w = modes.Select(m => (m, w: Shape(m, part) * Shape(m, part) * Sq(PulseSpectrum(m.hz, tc)) * Radiation(m.hz) / Mathf.Max(all, 1e-6f)))
                             .OrderByDescending(q => q.w).Take(3).ToArray();
                var spec = new List<float>();
                float ring = 0;
                foreach (var (m, wm) in w)
                {
                    float tau = m.decayMs * 0.001f;
                    spec.AddRange(new[] { m.hz, tau, Mathf.Sqrt(h.ringEfficiency * wm / tau) });
                    ring += h.ringEfficiency * wm;
                }
                Vector2 th = Thud[hard];
                spec.AddRange(new[] { th.x, th.y * 0.001f, Mathf.Sqrt(h.thudEfficiency / (th.y * 0.001f)) });
                perJoule[part, hard] = ring + h.thudEfficiency;
                hit[part, hard] = synth.AddRing(pr, spec.ToArray());
                if (SimAudio.Offline && (hard == 1 || part == 0))   // test / recording runs: how each case rings
                    Debug.Log($"[HammerSound] {(RockPickHammer.Part)part} on {(hard == 1 ? "hard" : "soft")} ground: contact {tc * 1000:F2} ms, rings " +
                              string.Join(", ", w.Select(q => $"{q.m.hz:F0} Hz ({q.w * h.ringEfficiency:E1})")) + $", thud {Thud[hard].x:F0} Hz ({h.thudEfficiency:E1}) J/J");
            }
        }
        // scraping: asperities give very short contacts: the head's best radiating modes, plus the steel's hiss
        var head = modes.OrderByDescending(m => m.head * m.head * Radiation(m.hz)).Take(3).ToArray();
        var sp = new List<float>();
        foreach (var m in head) sp.AddRange(new[] { m.hz, m.decayMs * 0.001f, m.head * Mathf.Sqrt(Radiation(m.hz)) });
        sp.AddRange(new[] { 6500f, 0.0006f, 0.6f });
        scrapeSteel = synth.AddRing(pr, sp.ToArray());
        scrapeGrip = synth.AddRing(pr, 380f, 0.004f, 1f, 900f, 0.002f, 0.5f);
        transform.localPosition = h.ComputedCentreOfMass;
    }

    static float Sq(float x) => x * x;

    /// <summary>Sound J per impact J for this part on this surface (for the test's log).</summary>
    public float Efficiency(RockPickHammer.Part part, bool hard) => perJoule[(int)part, hard ? 1 : 0];

    public void Impact(RockPickHammer.Impact e)
    {
        int p = (int)e.part, hd = e.hard ? 1 : 0;
        float jitter = 0.75f + 0.5f * Random.value;   // where exactly it lands, which edge
        hit[p, hd].HitEnergy(Mathf.Min(e.joules * perJoule[p, hd] * jitter, 0.05f));
    }

    public void Step()
    {
        if (hammer == null) return;
        float v = hammer.SteelSlideSpeed;
        Grains(scrapeSteel, Mathf.Clamp(v / 0.001f, 30f, 4000f), hammer.SteelScrapeWatts * hammer.scrapeEfficiency);
        Grains(scrapeGrip, 60f, hammer.GripScrapeWatts * hammer.scrapeEfficiency * 0.1f);
    }
}
