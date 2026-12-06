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
        foreach (var c in new[] { BreakOpenClip, BreakCloseClip, EjectPopClip, ShellInClip, RackBackClip, RackForwardClip, TubeLoadClip, CaseLandClip })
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
