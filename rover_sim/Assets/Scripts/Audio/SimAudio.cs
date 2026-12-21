using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The sim's sound: every sound is synthesised from the physics state, there are no audio assets.
/// Sources (each a <see cref="SoundEmitter"/> with its own <see cref="ProcSynth"/>, 3D positioned, 1/r rolloff):
///   - <see cref="WheelSound"/> per <see cref="DriveWheel"/>: motor, PWM, gearhead, tyre on the ground, slip, wheel impacts;
///   - <see cref="StructureSound"/> per rover: body hits, suspension knocks, loose parts rattling;
///   - <see cref="ArmSound"/> per arm axis: stepper whine, gearbox, lost steps, breakage;
///   - <see cref="FootstepSound"/> per actor: heel strike and crunch from <see cref="Footprints"/> plant events.
/// Levels are physical: each mechanism's power loss (copper loss, friction, gear loss, rolling and slip power, impact
/// energy) times an acoustic efficiency from the spec assets gives sound power, which gives pressure at 1 m.
/// <see cref="FullScalePa"/> maps pressure to the digital level, the AUDIO tab's volumes scale each part.
///
/// Nothing to add to scenes: sources are created the first time a wheel, arm or foot reports in. Not in -batchmode
/// (benches unaffected) unless <see cref="AudioRecorder"/> renders offline (<c>--audio-record</c>).
/// </summary>
public static class SimAudio
{
    public enum Part { Motors, Gearboxes, Tyres, Slip, Impacts, Arm, Footsteps, Props }
    public const int PartCount = 8;
    public static readonly string[] PartNames = { "DRIVE MOTORS", "GEARHEADS", "TYRES ON GROUND", "SLIP AND SCRUB", "IMPACTS AND RATTLE", "ARM STEPPERS", "FOOTSTEPS", "PROPS" };
    public static readonly string[] PartHints =
    {
        "Magnetic whine from the motor current (six-step commutation or commutator ripple), PWM whine, bearings and brushes.",
        "Gear mesh whine per planetary stage (teeth x speed, louder under load), clunks when the torque reverses across the backlash.",
        "Rolling over the ground: gravel and crust crunch, sand hiss, tread lugs slapping rock. From the power lost rolling.",
        "Tyres sliding: skid-steer scrub, squeal on rock, soil shearing under spinning wheels. From the friction power.",
        "Wheels landing and hitting stones, the body hitting things, suspension at its stops, loose parts rattling over bumps.",
        "Each arm stepper sings at its step rate, gearbox whine, knocks when it loses steps, a crash when a link breaks; the gripper scraping and pressing through soil.",
        "The astronaut's boots: heel strike, crunch or hiss from the ground under them.",
        "Things in the world: keyboard switches clicking, bottoming out and springing back (from each key's physics); the rock pick hammer clanging, thudding and scraping.",
    };

    static readonly float[] volumes = { 1, 1, 1, 1, 1, 1, 1, 1 };
    public static float Master = 1f;
    public static bool Muted;
    /// <summary>Sound pressure (Pa) that is digital full scale. 0.4 Pa = 86 dB SPL: a 70 dB rover at 1 m is about -16 dBFS.</summary>
    public static float FullScalePa = 0.4f;

    public static float GetVolume(Part p) => volumes[(int)p];
    public static void SetVolume(Part p, float v) => volumes[(int)p] = Mathf.Max(0, v);
    /// <summary>Gain of a part including master and mute. Any thread.</summary>
    public static float Volume(int part) => Muted ? 0 : Master * volumes[part];
    public static void ResetVolumes() { for (int i = 0; i < volumes.Length; i++) volumes[i] = 1; Master = 1; Muted = false; }

    /// <summary>Unity audio is used (not -batchmode).</summary>
    public static bool Live { get; private set; }
    /// <summary>Offline rendering for <c>--audio-record</c>: sources exist, but no AudioSource.</summary>
    public static bool Offline { get; set; }
    public static bool Enabled => Live || Offline;
    public static int SampleRate { get; private set; } = 48000;

    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static bool HasArg(string n) => Array.IndexOf(Environment.GetCommandLineArgs(), n) >= 0;

    static readonly Dictionary<DriveWheel, WheelSound> wheels = new Dictionary<DriveWheel, WheelSound>();
    static readonly Dictionary<ArticulationBody, StructureSound> structures = new Dictionary<ArticulationBody, StructureSound>();
    static readonly Dictionary<ArmController, ArmSound> arms = new Dictionary<ArmController, ArmSound>();
    static readonly Dictionary<Footprints, FootstepSound> feet = new Dictionary<Footprints, FootstepSound>();
    static readonly Dictionary<KeyboardProp, KeyboardSound> keyboards = new Dictionary<KeyboardProp, KeyboardSound>();
    static readonly Dictionary<RockPickHammer, HammerSound> hammers = new Dictionary<RockPickHammer, HammerSound>();
    static bool hooked;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void Boot()
    {
        Offline = Arg("--audio-record") != null || Arg("--keyboard-test") != null || Arg("--hammer-test") != null;
        Live = !Application.isBatchMode && !HasArg("--no-audio") && AudioSettings.outputSampleRate > 0;
        if (Offline) Live = false;   // the recorder owns the synths
        SampleRate = Live ? AudioSettings.outputSampleRate : 48000;
        if (!Enabled || hooked) return;
        hooked = true;
        DriveWheel.Stepped += OnWheel;
        ArmController.Stepped += OnArm;
        Footprints.Planted += OnFoot;
        KeyboardKey.Events += OnKeySwitch;
        // a multiplayer client hears the host's keyboard, hammer, rover and arm sounds (NetSound), not its own copies
        RockPickHammer.Impacts += (h, e) => { if (!SimFlake.Net.NetSession.IsClient) HammerSoundFor(h).Impact(e); };
        RockPickHammer.Stepped += h => { if (!SimFlake.Net.NetSession.IsClient) HammerSoundFor(h).Step(); };
        ArmBreakage.Broke += (b, l) => { var a = b.GetComponent<ArmController>(); if (a != null && arms.TryGetValue(a, out var s) && s != null) s.Broke(l); };
        var go = new GameObject("SimFlake Audio");
        UnityEngine.Object.DontDestroyOnLoad(go);
        go.AddComponent<SimAudioDriver>();
    }

    static void OnWheel(DriveWheel w)
    {
        if (SimFlake.Net.NetSession.IsClient) return;
        if (!wheels.TryGetValue(w, out var s) || s == null)
        {
            s = SoundEmitter.Create<WheelSound>(w.transform, w.HubWorld, "Sound (wheel)");
            s.Init(w);
            wheels[w] = s;
            var root = RootOf(w.Body);
            if (root != null && (!structures.TryGetValue(root, out var st) || st == null))
            {
                st = SoundEmitter.Create<StructureSound>(root.transform, root.worldCenterOfMass, "Sound (structure)");
                st.Init(root);
                structures[root] = st;
            }
        }
        s.Step(w, Time.fixedDeltaTime);
    }

    static void OnArm(ArmController a)
    {
        if (SimFlake.Net.NetSession.IsClient) return;
        if (!arms.TryGetValue(a, out var s) || s == null)
        {
            s = a.gameObject.AddComponent<ArmSound>();
            s.Init(a);
            arms[a] = s;
        }
        s.Step(Time.fixedDeltaTime);
    }

    static void OnFoot(Footprints f, Vector3 point, float load, float depth, float heelSpeed)
    {
        if (!feet.TryGetValue(f, out var s) || s == null)
        {
            s = SoundEmitter.Create<FootstepSound>(f.transform, point, "Sound (footsteps)");
            feet[f] = s;
        }
        s.Step(point, load, depth, heelSpeed);
    }

    static void OnKeySwitch(KeyboardKey k, KeyboardKey.SwitchEvent e, float joules)
    {
        if (SimFlake.Net.NetSession.IsClient) return;
        var b = k.Board;
        if (b == null) return;
        if (!keyboards.TryGetValue(b, out var s) || s == null)
        {
            s = SoundEmitter.Create<KeyboardSound>(b.transform, b.transform.position, "Sound (keyboard)");
            keyboards[b] = s;
        }
        s.Switch(k, e, joules);
    }

    static HammerSound HammerSoundFor(RockPickHammer h)
    {
        if (!hammers.TryGetValue(h, out var s) || s == null)
        {
            s = SoundEmitter.Create<HammerSound>(h.transform, h.transform.position, "Sound (hammer)");
            s.Init(h);
            hammers[h] = s;
        }
        return s;
    }

    /// <summary>The sound source of a hammer (created on first use), e.g. for a test's log.</summary>
    public static HammerSound SoundOf(RockPickHammer h) => Enabled ? HammerSoundFor(h) : null;

    public static ArticulationBody RootOf(ArticulationBody b)
    {
        while (b != null && !b.isRoot) b = b.transform.parent != null ? b.transform.parent.GetComponentInParent<ArticulationBody>() : null;
        return b;
    }

    /// <summary>Forget sources whose objects are gone (scene change, rover swap).</summary>
    internal static void Sweep()
    {
        Prune(wheels); Prune(structures); Prune(arms); Prune(feet); Prune(keyboards); Prune(hammers);
    }

    static readonly List<object> dead = new List<object>();
    static void Prune<K, V>(Dictionary<K, V> d) where K : UnityEngine.Object where V : UnityEngine.Object
    {
        dead.Clear();
        foreach (var kv in d) if (kv.Key == null || kv.Value == null) dead.Add(kv.Key);
        foreach (var k in dead) d.Remove((K)k);
    }

    // ---- helpers shared by the *Sound classes ----

    /// <summary>Planetary gearhead: mesh whine partials. Fills <paramref name="t"/> (6 tones per stage, the last stage last).</summary>
    public static void GearTones(ProcSynth.Tone[] t, float motorRad, float ratio, int stages, int sunTeeth, int planets, float soundWatts)
    {
        int S = stages > 0 ? stages : GearStages(ratio);
        float iS = Mathf.Pow(Mathf.Max(ratio, 1.01f), 1f / S);
        float wIn = Mathf.Abs(motorRad);
        float perStage = soundWatts / S;
        for (int s = 0; s < t.Length / 6; s++)
        {
            int k = s * 6;
            if (s >= S) { for (int j = 0; j < 6; j++) t[k + j].amp = 0; continue; }
            float fMesh = sunTeeth * wIn * (1f - 1f / iS) / (2 * Mathf.PI);
            float fMod = planets * wIn / iS / (2 * Mathf.PI);
            Set(t[k], fMesh, perStage * 0.45f);
            Set(t[k + 1], 2 * fMesh, perStage * 0.2f);
            Set(t[k + 2], 3 * fMesh, perStage * 0.08f);
            Set(t[k + 3], fMesh - fMod, perStage * 0.09f);
            Set(t[k + 4], fMesh + fMod, perStage * 0.09f);
            Set(t[k + 5], 2 * fMesh + fMod, perStage * 0.04f);
            wIn /= iS;
        }
    }

    public static int GearStages(float ratio) => Mathf.Clamp(Mathf.CeilToInt(Mathf.Log(Mathf.Max(ratio, 1.01f)) / Mathf.Log(6f) - 0.05f), 1, 5);

    public static void Set(ProcSynth.Tone t, float hz, float watts) { t.freq = hz; t.amp = hz > 15f ? ProcSynth.ToneAmp(watts) : 0; }
    public static void Set(ProcSynth.Band b, float hz, float watts) { b.freq = hz; b.rms = ProcSynth.NoiseRms(watts); }
    /// <summary>Regular hits on a ring carrying <paramref name="watts"/> in all.</summary>
    public static void Pulse(ProcSynth.Ring r, float hz, float watts) { r.pulseHz = hz; r.pulseAmp = hz > 1f && watts > 0 ? r.AmpForEnergy(watts / hz) : 0; }
    /// <summary>Random hits on a ring, <paramref name="rate"/> per second, carrying <paramref name="watts"/> in all. At least
    /// 30 a second: a parked wheel still settles a little (some loss, almost no grains crossed), and that power must not
    /// come out as a few huge clicks.</summary>
    public static void Grains(ProcSynth.Ring r, float rate, float watts)
    {
        if (watts <= 0 || rate <= 0) { r.rate = 0; r.grainAmp = 0; return; }
        rate = Mathf.Max(rate, 30f);
        r.rate = rate; r.grainAmp = r.AmpForEnergy(watts / rate);
    }
    public static float Finite(float v) => float.IsNaN(v) || float.IsInfinity(v) ? 0 : v;
}

/// <summary>Per frame: pitch follows the simulation speed, make sure there is a listener (with the limiter), forget dead sources.</summary>
public class SimAudioDriver : MonoBehaviour
{
    float pitch = 1, sweepT;

    void Update()
    {
        if (!SimAudio.Offline)
        {
            // slow motion (time scale, or a sim that can't keep up) lowers the pitch like a slowed-down recording
            float r = Time.unscaledDeltaTime > 1e-5f ? Time.deltaTime / Time.unscaledDeltaTime : Time.timeScale;
            pitch = Mathf.Lerp(pitch, Mathf.Clamp(r, 0, 4), 0.2f);
            ProcSynth.PitchScale = Time.timeScale <= 0 ? 0 : pitch;
        }
        else ProcSynth.PitchScale = 1;
        if (Time.unscaledTime > sweepT)
        {
            sweepT = Time.unscaledTime + 2f;
            SimAudio.Sweep();
            if (SimAudio.Live)
            {
                var l = FindObjectOfType<AudioListener>();
                if (l == null)
                {
                    var cam = Camera.main;
                    if (cam != null) { l = cam.gameObject.AddComponent<AudioListener>(); Debug.Log($"[SimAudio] no AudioListener in the scene: added one to {cam.name}"); }
                }
                if (l != null) SimAudioLimiter.Ensure(l.gameObject);
            }
        }
    }
}
