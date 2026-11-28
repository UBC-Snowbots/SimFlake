using UnityEngine;
using static SimAudio;

/// <summary>
/// An actor's footsteps (part Footsteps), from <see cref="Footprints"/> plant events. The source moves to each foot.
///   - heel strike: ½ m_foot v² of the foot coming down (walking ~0.4 m/s, a jump's landing speed); less on soft soil;
///   - the ground under the boot: work pressing the print (load x depth / (n + 1)) plus a little sole scuff, times the
///     ground's rollingNoise, over the ~80 ms of the step. Like under a tyre: grains pressed by the rubber sole are dull
///     clicks at the Hertz contact pitch, and many of them blur into a hush (sand is all hush); on gravel and talus
///     stones also knock each other.
/// </summary>
public class FootstepSound : SoundEmitter
{
    /// <summary>Fraction of the heel's impact energy that becomes sound (a padded boot sole: far less than a wheel hub).</summary>
    public const float HeelEfficiency = 1e-5f;
    /// <summary>A boot presses the ground slowly (~0.1 s) compared with tread lugs slapping it: this scales the ground's
    /// rollingNoise for the work under the boot. Set so steps come out at about 50-65 dB at 1 m (walking on sand to gravel).</summary>
    public const float PressScale = 0.1f;
    const float FootMass = 1.5f;   // kg: boot + foot + a share of the leg (estimate)
    ProcSynth.Ring heel, grains, stones;
    ProcSynth.Band hush;
    float lastD = -1, hushJ;
    const float HushTau = 0.05f;   // s, how fast the burst of a step dies away

    protected override void Awake()
    {
        base.Awake();
        int f = (int)Part.Footsteps;
        heel = synth.AddRing(f, 110, 0.03f, 1, 620, 0.012f, 0.5f, 2200, 0.004f, 0.3f);
        grains = synth.AddRing(f, 3000, 0.0004f, 1, 5500, 0.0002f, 0.6f, 1650, 0.0007f, 0.4f);
        stones = synth.AddRing(f, 3000, 0.0004f, 1, 5500, 0.0002f, 0.6f, 1650, 0.0007f, 0.4f);
        hush = synth.AddBand(f, 800, 0.6f);
    }

    /// <param name="heelSpeed">m/s the foot comes down at (walking ~0.4, landing a jump more)</param>
    public void Step(Vector3 point, float load, float depth, float heelSpeed)
    {
        transform.position = point;
        GroundSpec g = GroundAt(point);
        float d = g != null ? g.grainSize : 0.004f, eta = g != null ? g.rollingNoise : 5e-6f, n = g != null ? g.n : 1f;
        bool soft = g != null && g.deformable && depth > 0.002f;
        // grains under a rubber sole (Shore ~60) coming down at the heel speed: dull clicks, like under a tyre
        bool sand = d > 0 && d < 0.001f;
        float fClick = WheelSound.RubberClickHz(d > 0 ? d : 0.002f, 60f, Mathf.Clamp(heelSpeed, 0.1f, 5f) * 0.3f);
        if (d != lastD) { WheelSound.SetGrainModes(grains, fClick); WheelSound.SetGrainModes(stones, WheelSound.GrainHz(d > 0 ? d : 0.003f)); lastD = d; }
        float fh = sand ? 600f : fClick * 0.8f;
        hush.freq = fh; hush.lowpass = fh * 1.5f;

        float v = Mathf.Clamp(heelSpeed, 0.1f, 5f);
        heel.HitEnergy(0.5f * FootMass * v * v * HeelEfficiency * (soft ? 0.15f : 1f));

        // the work pressing the print (Bekker: load x depth / (n + 1)) + a sole scuff (~2 cm slide at friction 0.6)
        float work = load * Mathf.Max(depth, 0) / (n + 1f) + 0.6f * load * 0.02f;
        float e = work * eta * PressScale;
        float dd = d > 0 ? d : 0.002f;
        // grains under the sole (31 x 12 cm print), a twentieth of them click, over ~80 ms
        float count = 0.31f * 0.12f / (dd * dd) * 0.05f, rate = count / 0.08f;
        float knock = Mathf.Clamp01((dd - 0.004f) / 0.02f) * 0.5f, blur = sand ? 1 : WheelSound.Blur(rate);
        hushJ += e * (1 - knock) * blur;
        Clicks(grains, e * (1 - knock) * (1 - blur), count);
        Clicks(stones, e * knock, count * 0.5f);
    }

    static void Clicks(ProcSynth.Ring r, float joules, float count)
    {
        int n = Mathf.Clamp(Mathf.RoundToInt(count), 0, 60);
        if (n == 0 || joules <= 0) return;
        for (int i = 0; i < n; i++) r.HitEnergy(joules / n * (0.5f + Random.value), 0.08f * Random.value * Random.value);
    }

    void FixedUpdate()
    {
        // the hush of a step: power hushJ / tau decaying with tau (radiates hushJ in all)
        float dt = Time.fixedDeltaTime;
        hush.rms = hushJ > 1e-12f ? ProcSynth.NoiseRms(hushJ / HushTau) : 0;
        hushJ *= Mathf.Exp(-dt / HushTau);
    }

    static GroundSpec GroundAt(Vector3 p)
    {
        var w = SoilWorld.Instance;
        if (w != null && w.Active)
        {
            var b = w.FindBase(p.x, p.z);
            if (b != null) return b.SpecAt(p.x, p.z);
        }
        if (Physics.Raycast(p + Vector3.up * 0.3f, Vector3.down, out var hit, 1f, ~0, QueryTriggerInteraction.Ignore))
            return GroundSpecTable.Lookup(hit.collider.sharedMaterial);
        return null;
    }
}
