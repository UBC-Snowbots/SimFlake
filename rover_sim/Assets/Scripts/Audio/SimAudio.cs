using System;
using System.Collections.Generic;
using SimFlake.Audio;
using UnityEngine;

/// <summary>
/// The sim's sound: every sound is synthesised from the physics state, there are no audio assets.
/// Sources (each a <see cref="SoundEmitter"/> with its own <see cref="ProcSynth"/>, 3D positioned, 1/r rolloff):
///   - <see cref="WheelSound"/> per <see cref="DriveWheel"/>: motor, PWM, gearhead, tyre on the ground, slip, wheel impacts;
///   - <see cref="StructureSound"/> per rover: body hits, suspension knocks, loose parts rattling;
///   - <see cref="ArmSound"/> per arm axis: stepper whine, gearbox, lost steps, breakage;
///   - <see cref="FootstepSound"/> per actor: heel, roll and toe-off of each boot from <see cref="Footprints"/> plant events;
///   - <see cref="AstronautSound"/> per actor: breath, suit, things in the hand, falling; <see cref="GunSounds"/>; <see cref="WindSound"/>.
/// Levels are physical: each mechanism's power loss (copper loss, friction, gear loss, rolling and slip power, impact
/// energy) times an acoustic efficiency from the spec assets gives sound power, which gives pressure at 1 m.
/// <see cref="FullScalePa"/> maps pressure to the digital level, the AUDIO tab's volumes scale each part.
///
/// Nothing to add to scenes: sources are created the first time a wheel, arm or foot reports in. Not in -batchmode
/// (benches unaffected) unless <see cref="AudioRecorder"/> renders offline (<c>--audio-record</c>).
/// </summary>
public static class SimAudio
{
    public enum Part { Motors, Gearboxes, Tyres, Slip, Impacts, Arm, Footsteps, Props, Astronaut, Guns, Wind }
    public const int PartCount = 11;
    public static readonly string[] PartNames = { "DRIVE MOTORS", "GEARHEADS", "TYRES ON GROUND", "SLIP AND SCRUB", "IMPACTS AND RATTLE", "ARM STEPPERS", "FOOTSTEPS", "PROPS", "ASTRONAUT", "GUNS", "WIND" };
    public static readonly string[] PartHints =
    {
        "Magnetic whine from the motor current (six-step commutation or commutator ripple), PWM whine, bearings and brushes.",
        "Gear mesh whine per planetary stage (teeth x speed, louder under load), clunks when the torque reverses across the backlash.",
        "Rolling over the ground: gravel and crust crunch, sand hiss, tread lugs slapping rock. From the power lost rolling.",
        "Tyres sliding: skid-steer scrub, squeal on rock, soil shearing under spinning wheels. From the friction power.",
        "Wheels landing and hitting stones, the body hitting things, suspension at its stops, loose parts rattling over bumps.",
        "Each arm stepper sings at its step rate, gearbox whine, knocks when it loses steps, a crash when a link breaks; the gripper scraping and pressing through soil.",
        "Boots on the ground: heel, roll and toe-off of every step. Sand hushes, gravel shifts, slabs knock; from the load, speed and depth of the print.",
        "Things in the world: keyboard switches clicking, bottoming out and springing back (from each key's physics); the rock pick hammer clanging, thudding and scraping.",
        "Breathing in the helmet (first person; harder after running), the suit and pack rubbing as the limbs move, hands on things, the command device, falling over.",
        "Shots with the echo of the land or the hall, actions and reloads, cases landing, pellets hitting. A real shot is 70 dB over anything here: its peak is pressed down, its length and tail kept.",
        "A light desert wind in your ears, in gusts; more when you move, none indoors.",
    };

    static readonly float[] volumes = { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 };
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

    /// <summary>Every <see cref="SoundSource"/>, for the listener's ears (or the recorder's microphone).</summary>
    public static readonly Mixer Mixer = new Mixer();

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
        Offline = Arg("--audio-record") != null || Arg("--keyboard-test") != null || Arg("--hammer-test") != null || Arg("--astro-audio") != null;
        Live = (!Application.isBatchMode || HasArg("--astro-live")) && !HasArg("--no-audio") && AudioSettings.outputSampleRate > 0;
        if (Offline) Live = false;   // the recorder owns the synths
        SampleRate = Live ? AudioSettings.outputSampleRate : 48000;
        if (!Enabled || hooked) return;
        hooked = true;
        Synth.Volume = Volume;
        AstronautSound.BreathSource = a => (a.BreathPhase, a.Exertion);      // the breath you hear is the one that moves the chest
        DriveWheel.Stepped += OnWheel;
        ArmController.Stepped += OnArm;
        Footprints.Planted += OnFoot;
        KeyboardKey.Events += OnKeySwitch;
        // a multiplayer client hears the host's keyboard, hammer, rover and arm sounds (NetSound), not its own copies
        RockPickHammer.Impacts += (h, e) => { if (!SimFlake.Net.NetSession.IsClient) HammerSoundFor(h).Impact(e); };
        RockPickHammer.Stepped += h => { if (!SimFlake.Net.NetSession.IsClient) HammerSoundFor(h).Step(); };
        ChassisBreakage.Broke += (b, j) => { if (!SimFlake.Net.NetSession.IsClient) StructureSound.Broke(b, j); };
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
            s = SoundSource.Create<WheelSound>(w.transform, w.HubWorld, "Sound (wheel)");
            s.Init(w);
            wheels[w] = s;
            var root = RootOf(w.Body);
            if (root != null)
            {
                if (!structures.TryGetValue(root, out var st) || st == null)
                {
                    st = SoundSource.Create<StructureSound>(root.transform, root.worldCenterOfMass, "Sound (structure)");
                    st.Init(root);
                    structures[root] = st;
                }
                st.Mount(s);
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
            s = SoundSource.Create<FootstepSound>(null, point, "Sound (footsteps)"); s.owner = f;
            feet[f] = s;
        }
        s.Step(point, load, depth, heelSpeed);
    }

    static void OnKeySwitch(KeyboardKey k, KeyboardKey.SwitchEvent e, float joules)
    {
        if (SimFlake.Net.NetSession.IsClient || Time.unscaledTime - clientAt < 1) return;     // (its frozen keys all let go at once when it leaves: 121 dB)
        var b = k.Board;
        if (b == null) return;
        if (!keyboards.TryGetValue(b, out var s) || s == null)
        {
            s = SoundSource.Create<KeyboardSound>(b.transform, b.transform.position, "Sound (keyboard)");
            keyboards[b] = s;
        }
        s.Switch(k, e, joules);
    }

    static HammerSound HammerSoundFor(RockPickHammer h)
    {
        if (!hammers.TryGetValue(h, out var s) || s == null)
        {
            s = SoundSource.Create<HammerSound>(h.transform, h.transform.position, "Sound (hammer)");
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
        Prune(wheels); Prune(structures); Prune(arms); Prune(feet); Prune(keyboards); Prune(hammers); Prune(astronauts);
    }

    static readonly List<object> dead = new List<object>();
    static void Prune<K, V>(Dictionary<K, V> d) where K : UnityEngine.Object where V : UnityEngine.Object
    {
        dead.Clear();
        foreach (var kv in d) if (kv.Key == null || kv.Value == null) dead.Add(kv.Key);
        foreach (var k in dead) d.Remove((K)k);
    }

    // ---- one-shots ----

    static readonly Dictionary<string, SoundSource[]> pools = new Dictionary<string, SoundSource[]>();
    static readonly Dictionary<string, int> poolNext = new Dictionary<string, int>();

    /// <summary>A source for a sound that happens once at a point (a shot, a case landing): the voices of its <paramref name="kind"/>
    /// are built once (<paramref name="build"/>), then at most <paramref name="copies"/> of them take turns, so nothing is allocated per
    /// sound. Post events on the returned source's voices (same order as built). Null when there is no sound.</summary>
    public static Synth OneShot(string kind, Vector3 at, Action<Synth> build, int copies = 4)
    {
        if (!Enabled) return null;
        if (!pools.TryGetValue(kind, out var p)) { pools[kind] = p = new SoundSource[copies]; poolNext[kind] = 0; }
        int i = poolNext[kind]; poolNext[kind] = (i + 1) % p.Length;
        if (p[i] == null)
        {
            p[i] = SoundSource.Create<OneShotSource>(null, at, "Sound (" + kind + ")");
            UnityEngine.Object.DontDestroyOnLoad(p[i].gameObject);
            build(p[i].Synth);
        }
        var e = p[i].Emitter;
        p[i].transform.position = at; e.pos = at; e.Snap(); e.groundY = GroundY(at);
        return p[i].Synth;
    }

    static readonly Dictionary<Synth, object> recipes = new Dictionary<Synth, object>();
    /// <summary>The same for a recipe: an object that builds its voices in its constructor and has a method per sound.</summary>
    public static T OneShot<T>(string kind, Vector3 at, Func<Synth, T> make, int copies = 4) where T : class
    {
        var s = OneShot(kind, at, y => { recipes[y] = make(y); }, copies);
        return s != null ? (T)recipes[s] : null;
    }

    static readonly Dictionary<Footprints, AstronautSound> astronauts = new Dictionary<Footprints, AstronautSound>();
    static WindSound wind;
    /// <summary>Every couple of seconds: sounds that belong to people and the air, not to an event.</summary>
    internal static void Surroundings(bool withWind)
    {
        foreach (var f in UnityEngine.Object.FindObjectsOfType<Footprints>())
            if (!astronauts.TryGetValue(f, out var s) || s == null) astronauts[f] = AstronautSound.For(f);
        if (withWind && wind == null) { var go = new GameObject("Sound (wind)"); UnityEngine.Object.DontDestroyOnLoad(go); wind = go.AddComponent<WindSound>(); }
    }

    // ---- surroundings ----

    static readonly RaycastHit[] rays = new RaycastHit[12];
    /// <summary>Height of the ground (anything that doesn't move) under a point, NaN if none within 6 m.</summary>
    public static float GroundY(Vector3 p)
    {
        int n = Physics.RaycastNonAlloc(p + Vector3.up * 0.3f, Vector3.down, rays, 6.3f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
        float best = float.NaN;
        for (int i = 0; i < n; i++)
            if (Still(rays[i].collider) && !(rays[i].point.y < best)) best = rays[i].point.y;
        return best;
    }
    internal static bool Still(Collider c) => c.attachedRigidbody == null && c.attachedArticulationBody == null && !(c is CharacterController);

    /// <summary>The ground's spec under a point (soil terrain, else the collider's material), or null.</summary>
    public static GroundSpec GroundAt(Vector3 p)
    {
        var w = SoilWorld.Instance;
        if (w != null && w.Active) { var b = w.FindBase(p.x, p.z); if (b != null) return b.SpecAt(p.x, p.z); }
        if (Physics.Raycast(p + Vector3.up * 0.3f, Vector3.down, out var hit, 6f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
            return GroundSpecTable.Lookup(hit.collider.sharedMaterial);
        return null;
    }

    /// <summary>How well a ground reflects sound (flow resistivity: rock and slabs hard, loose sand soaks it up; estimates).</summary>
    public static float Hardness(GroundSpec g) => g == null ? 0.9f : g.grainSize <= 0 ? 1f : !g.deformable ? 0.8f : g.crustStrength > 0 ? 0.7f : g.grainSize < 0.001f ? 0.15f : 0.4f;

    /// <summary>Main thread, every frame (live) or recorder step: tell the mixer where the sources are; ground heights take turns.</summary>
    internal static void Sync(int groundRays = 3)
    {
        if (SimFlake.Net.NetSession.IsClient) clientAt = Time.unscaledTime;
        var all = SoundSource.All;
        for (int i = 0; i < all.Count; i++) all[i].Sync();
        for (int k = 0; k < groundRays && all.Count > 0; k++)
        {
            groundTurn = (groundTurn + 1) % all.Count; var s = all[groundTurn];
            if (!s.Emitter.inside) s.Emitter.groundY = GroundY(s.transform.position);
        }
    }
    static int groundTurn; static float roomT = -1, clientAt = -9;

    /// <summary>Main thread, every frame: the listener's head is at <paramref name="t"/>; twice a second also the room and ground it is in.</summary>
    internal static void HearFrom(Transform t, float helmet)
    {
        var e = Mixer.ear; e.pos = t.position; e.right = t.right; e.helmet = helmet;
        if (Time.unscaledTime > roomT || roomT > Time.unscaledTime + 1) { roomT = Time.unscaledTime + 0.5f; SenseRoom(t.position); e.hard = Hardness(GroundAt(t.position)); }
        Mixer.ear = e;
    }

    static readonly Vector3[] roomDirs =
    {
        new Vector3(0, 1, 0), new Vector3(1, 1, 0), new Vector3(-1, 1, 0), new Vector3(0, 1, 1), new Vector3(0, 1, -1),
        new Vector3(1, 0.1f, 0), new Vector3(-1, 0.1f, 0), new Vector3(0, 0.1f, 1), new Vector3(0, 0.1f, -1),
    };
    /// <summary>Is the listener indoors? Rays up and round; the room's volume and Sabine's formula give its reverb.</summary>
    internal static void SenseRoom(Vector3 p)
    {
        int up = 0, side = 0; float h = 0, w = 0;
        for (int i = 0; i < roomDirs.Length; i++)
        {
            if (!Physics.Raycast(p, roomDirs[i].normalized, out var hit, 60f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore) || !Still(hit.collider)) continue;
            if (i < 5) { up++; if (i == 0) h = hit.distance; } else { side++; w += hit.distance; }
        }
        if (up < 4 || side < 3) { Mixer.roomRt60 = 0; return; }
        float H = Mathf.Max(h, 2f) + 1.6f, W = 2f * w / side, V = W * W * H, A = 0.14f * (2 * W * W + 4 * W * H);   // hall with some clutter: mean absorption 0.14 (estimate)
        Mixer.roomAbsorption = A; Mixer.roomRt60 = Mathf.Clamp(0.161f * V / A, 0.2f, 3f); Mixer.roomSize = Mathf.Clamp(W, 3f, 25f);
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
[DefaultExecutionOrder(-1000)]
public class SimAudioDriver : MonoBehaviour
{
    float pitch = 1, sweepT;
    AudioListener ears;
    int stepFrame = -1; float stepT0;

    // several physics steps run back to back in one frame: their hits are heard at their own times
    void FixedUpdate()
    {
        if (SimAudio.Offline) { Synth.StepDelay = 0; return; }
        if (Time.frameCount != stepFrame) { stepFrame = Time.frameCount; stepT0 = Time.fixedTime; }
        Synth.StepDelay = Mathf.Min(0.1f, (Time.fixedTime - stepT0) / Mathf.Max(Time.timeScale, 0.05f));
    }

    void LateUpdate()
    {
        if (SimAudio.Offline || !SimAudio.Live) return;
        SimAudio.Sync();
        if (ears == null || !ears.isActiveAndEnabled) return;
        var a = Actor.Current as AstronautController;
        SimAudio.HearFrom(ears.transform, a != null && a.view == AstronautController.ViewMode.FirstPerson && a.TryGetComponent(out CharacterLook look) && look.fishbowlHelmet ? 0.6f : 0);
    }

    void Update()
    {
        if (!SimAudio.Offline)
        {
            // slow motion (time scale, or a sim that can't keep up) lowers the pitch like a slowed-down recording
            float r = Time.unscaledDeltaTime > 1e-5f ? Time.deltaTime / Time.unscaledDeltaTime : Time.timeScale;
            if (Time.timeScale > 0) pitch = Mathf.Lerp(pitch, Mathf.Clamp(r, 0, 4), 0.2f);
            // stopped: the mixer fades out and stands still (at pitch 0 a noise would turn into a rumble and a ringing body would click)
            SimAudio.Mixer.paused = Time.timeScale <= 0 || SimAudio.Muted;
            if (Time.timeScale > 0) Synth.PitchScale = Mathf.Max(pitch, 0.03f);
            ProcSynth.PitchScale = Time.timeScale <= 0 ? 0 : pitch;
            Synth.StepDelay = 0;
        }
        else ProcSynth.PitchScale = Synth.PitchScale = 1;
        if (Time.unscaledTime > sweepT)
        {
            sweepT = Time.unscaledTime + 2f;
            SimAudio.Sweep();
            SimAudio.Surroundings(SimAudio.Live);
            if (SimAudio.Live)
            {
                var l = FindObjectOfType<AudioListener>();
                if (l == null)
                {
                    var cam = Camera.main;
                    if (cam != null) { l = cam.gameObject.AddComponent<AudioListener>(); Debug.Log($"[SimAudio] no AudioListener in the scene: added one to {cam.name}"); }
                }
                ears = l;
                if (l != null) SimAudioOutput.Ensure(l.gameObject);
            }
        }
    }
}
