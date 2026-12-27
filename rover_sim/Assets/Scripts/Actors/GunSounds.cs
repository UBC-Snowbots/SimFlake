using System;
using System.Collections.Generic;
using SimFlake.Audio;
using UnityEngine;

/// <summary>
/// The guns' sounds (part Guns): shots with the land's or the hall's answer, every action and reload part, cases and magazines landing,
/// pellets hitting. Each is an event on a one-shot source at that point (<see cref="SimAudio.OneShot{T}"/>), rendered live; what they are made of and how
/// 155 dB are fitted into a game: <see cref="ShotRecipe"/>, <see cref="GunRecipe"/>, <see cref="DropRecipe"/>, <see cref="ImpactRecipe"/>.
/// </summary>
public static class GunSounds
{
    const int P = (int)SimAudio.Part.Guns;
    /// <summary>Times in the shot of the slide hitting the frame and slamming home (PistolItem's slide model, at
    /// <see cref="PistolItem.SlideKick"/>: ~6 ms and ~21 ms; logged by --pistol-shots).</summary>
    public const float ShotSlideBackAt = 0.006f, ShotSlideHomeAt = 0.021f;

    static float FromEar(Vector3 p) => (p - SimAudio.Mixer.ear.pos).magnitude;

    // ---------------------------------------------------------------- shots

    static int shotFrame = -1; static Vector3 shotFrom; static int pelletN;
    /// <summary>Something hit in this frame was hit by a shot (not a hammer).</summary>
    public static bool Shooting => Time.frameCount == shotFrame;

    public static void ShotgunShot(Vector3 p) => Shot(p, 1f, (s, r) => s.Shotgun(r));
    public static void PistolShot(Vector3 p) => Shot(p, 0.55f, (s, r) => s.Pistol(r, ShotSlideBackAt, ShotSlideHomeAt));

    static void Shot(Vector3 p, float strength, Action<ShotRecipe, float> fire)
    {
        shotFrame = Time.frameCount; shotFrom = p; pelletN = 0;
        float r = FromEar(p);
        var shot = SimAudio.OneShot("shot", p, s => new ShotRecipe(s, P), 4);
        if (shot == null) return;
        fire(shot, r);
        Answer(p, r, strength);
    }

    static readonly List<RaycastHit> walls = new List<RaycastHit>(); static readonly RaycastHit[] buf = new RaycastHit[16];

    /// <summary>What the surroundings send back: indoors the hall, outdoors the slopes and walls that rays from the listener find within 330 m (the four
    /// nearest, each from its own direction after its own time), and the land's low roll.</summary>
    static void Answer(Vector3 gun, float r, float strength)
    {
        Vector3 ear = SimAudio.Mixer.ear.pos;
        Puff Src(Vector3 at) => SimAudio.OneShot("shot echo", at, s => s.AddPuff(P, 0.4f), 10);
        if (SimAudio.Mixer.roomRt60 > 0.05f) { ShotRecipe.Hall(Src(gun + Vector3.up * 4f), strength, Mathf.Max(4f, r)); return; }
        walls.Clear();
        float turn = UnityEngine.Random.value * 30f;
        for (int i = 0; i < 12; i++)
        {
            var dir = Quaternion.Euler(-3f, turn + 30f * i, 0) * Vector3.forward; int n = Physics.RaycastNonAlloc(ear + Vector3.up * 0.5f, dir, buf, 330f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
            RaycastHit best = default; best.distance = 1e9f;
            for (int k = 0; k < n; k++) if (buf[k].distance < best.distance && buf[k].distance > 9f && SimAudio.Still(buf[k].collider)) best = buf[k];
            if (best.distance > 1e8f) continue;
            bool same = false; foreach (var w in walls) if ((w.point - best.point).sqrMagnitude < 0.2f * best.distance * best.distance) same = true;       // the same slope again
            if (!same) walls.Add(best);
        }
        walls.Sort((a, b) => a.distance.CompareTo(b.distance));
        for (int i = 0; i < walls.Count && i < 4; i++)
        {
            Vector3 d = walls[i].point - ear; float dist = d.magnitude, go = Vector3.Distance(gun, walls[i].point) / 343f;
            Vector3 at = ear + d * Mathf.Min(1f, 200f / dist); go += Mathf.Max(0, dist - 200f) / 343f;                        // (a source's own delay reaches 230 m)
            // a slope facing us answers, one we look along hardly
            float face = Mathf.Clamp01(-Vector3.Dot(walls[i].normal, d / dist)), hard = SimAudio.Hardness(GroundSpecTable.Lookup(walls[i].collider.sharedMaterial)) * (0.25f + 0.75f * face);
            ShotRecipe.Echo(Src(at), strength, r, Mathf.Min(dist, 200f), hard, go);
        }
        // the roll comes from everywhere: 60 m off, to a random side
        ShotRecipe.Roll(Src(ear + Quaternion.Euler(0, UnityEngine.Random.value * 360f, 0) * Vector3.forward * 60f + Vector3.up * 5f), strength, r, 60f);
    }

    // ---------------------------------------------------------------- hits

    /// <summary>A pellet or bullet meets metal, rock, soil or a suit: heard after it has flown there. At most a dozen of a shot (the rest is lost in them).</summary>
    public static void PelletHit(Vector3 p, ImpactRecipe.On on)
    {
        if (++pelletN > 12) return;
        float late = Vector3.Distance(p, shotFrom) / 390f;
        SimAudio.OneShot("pellet", p, s => new ImpactRecipe(s, P), 12)?.Hit(on, on == ImpactRecipe.On.Metal ? 73f : on == ImpactRecipe.On.Suit ? 66f : 69f, late);
    }

    /// <summary>What the ground at a point is, for a hit.</summary>
    public static ImpactRecipe.On GroundOf(Vector3 p) { var g = SimAudio.GroundAt(p + Vector3.up * 0.2f); return g != null && g.grainSize <= 0 ? ImpactRecipe.On.Rock : ImpactRecipe.On.Soil; }

    /// <summary>A tool or a part of something knocking on metal.</summary>
    public static void Tink(Vector3 p) => SimAudio.OneShot("tink", p, s => new ImpactRecipe(s, (int)SimAudio.Part.Impacts), 6)?.Hit(ImpactRecipe.On.Metal, 64f, 0);
    /// <summary>A part dying: a short's bang and arcs.</summary>
    public static void Pop(Vector3 p) => SimAudio.OneShot("pop", p, s => new PopRecipe(s, (int)SimAudio.Part.Impacts), 4)?.Pop(1f);

    // ---------------------------------------------------------------- actions

    static GunRecipe Double(Vector3 p) => SimAudio.OneShot("double", p, s => new GunRecipe(s, P, GunRecipe.Gun.Double), 4);
    static GunRecipe Pump(Vector3 p) => SimAudio.OneShot("pump", p, s => new GunRecipe(s, P, GunRecipe.Gun.Pump), 4);
    static GunRecipe Pistol(Vector3 p) => SimAudio.OneShot("pistol", p, s => new GunRecipe(s, P, GunRecipe.Gun.Pistol), 4);

    /// <summary>Double: the top lever thrown, the barrels swinging down onto their stop (0.15 s later).</summary>
    public static void BreakOpen(Vector3 p) => Double(p)?.BreakOpen();
    /// <summary>Double: barrels slammed shut, the bolt snapping home.</summary>
    public static void BreakClose(Vector3 p) => Double(p)?.BreakClose();
    /// <summary>Ejectors flicking the fired cases out.</summary>
    public static void EjectPop(Vector3 p) => Double(p)?.EjectPop();
    /// <summary>A shell pushed into a chamber, its rim seating 60 ms later.</summary>
    public static void ShellIn(Vector3 p) => Double(p)?.ShellIn();
    /// <summary>Mossberg: forend pulled back, the stop at 0.17 s.</summary>
    public static void RackBack(Vector3 p) => Pump(p)?.RackBack();
    /// <summary>Mossberg: forend shoved forward, the bolt locks at 0.21 s.</summary>
    public static void RackForward(Vector3 p) => Pump(p)?.RackForward();
    /// <summary>Mossberg: a shell thumbed into the tube, the shell stop snapping behind it at 0.12 s.</summary>
    public static void TubeLoad(Vector3 p) => Pump(p)?.TubeLoad();
    /// <summary>Hammer falling on an empty chamber (the shotguns).</summary>
    public static void DryFire(Vector3 p) => Pump(p)?.HammerDrop();

    /// <summary>The slide pulled back by hand: its stop at 0.09 s.</summary>
    public static void SlideBack(Vector3 p) => Pistol(p)?.SlideBack();
    /// <summary>The slide slamming home, louder the faster it comes (m/s: ~4 when let go from the back).</summary>
    public static void SlideHome(Vector3 p, float speed) => Pistol(p)?.SlideHome(Mathf.Clamp(speed / 4f, 0.15f, 1f));
    /// <summary>The slide caught by the slide stop.</summary>
    public static void SlideLock(Vector3 p) => Pistol(p)?.SlideLock();
    public static void MagOut(Vector3 p) => Pistol(p)?.MagOut();
    /// <summary>A magazine pushed in, the catch and the palm at 0.07 s.</summary>
    public static void MagIn(Vector3 p) => Pistol(p)?.MagIn();
    public static void HammerCock(Vector3 p) => Pistol(p)?.HammerCock();
    public static void HammerDrop(Vector3 p) => Pistol(p)?.HammerDrop();
    public static void SafetyClick(Vector3 p) => Pistol(p)?.Click();

    static readonly string[] landNames = { "hull lands", "brass lands", "magazine lands" };
    /// <summary>Something spent landing at <paramref name="speed"/> m/s: 0 = a shotgun hull, 1 = a .45 case (or round), 2 = a magazine. What it lands on
    /// decides: concrete and rock ring it, sand swallows it.</summary>
    public static void Land(int kind, Vector3 p, float speed)
    {
        if (speed < 0.3f || kind < 0 || kind > 2) return;
        SimAudio.OneShot(landNames[kind], p, s => new DropRecipe(s, P, kind), 5)?.Land(speed, SimAudio.Hardness(SimAudio.GroundAt(p)));
    }
    /// <summary>A shotgun hull hitting the ground.</summary>
    public static void CaseLand(Vector3 p, float speed) => Land(0, p, speed);

    // ---------------------------------------------------------------- tests

    /// <summary>Every gun sound on its own (at 1 m, no room), 16-bit WAVs into <paramref name="dir"/>: to look at the spectra, or listen.</summary>
    public static void WriteWavs(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        void Wav<T>(string name, float seconds, Func<Synth, T> make, Action<T> play)
        {
            var s = new Synth(name.Length * 7 + name[0]); play(make(s));
            int n = (int)(seconds * 48000); var o = new List<float>(n); var b = new float[Synth.Block]; var keep = Synth.Volume; Synth.Volume = _ => 1;
            while (o.Count < n) { s.Render(b, b.Length, 48000); o.AddRange(b); }
            Synth.Volume = keep; AudioRecorder.WriteWav(System.IO.Path.Combine(dir, "gun_" + name + ".wav"), o, null, 1f / SimAudio.FullScalePa);
        }
        GunRecipe D(Synth s) => new GunRecipe(s, P, GunRecipe.Gun.Double); GunRecipe M(Synth s) => new GunRecipe(s, P, GunRecipe.Gun.Pump); GunRecipe C(Synth s) => new GunRecipe(s, P, GunRecipe.Gun.Pistol);
        Wav("break_open", 0.4f, D, g => g.BreakOpen()); Wav("break_close", 0.3f, D, g => g.BreakClose()); Wav("eject", 0.2f, D, g => g.EjectPop()); Wav("shell_in", 0.25f, D, g => g.ShellIn());
        Wav("rack_back", 0.4f, M, g => g.RackBack()); Wav("rack_forward", 0.4f, M, g => g.RackForward()); Wav("tube_load", 0.3f, M, g => g.TubeLoad());
        Wav("slide_back", 0.25f, C, g => g.SlideBack()); Wav("slide_home", 0.2f, C, g => g.SlideHome(1)); Wav("slide_lock", 0.2f, C, g => g.SlideLock()); Wav("mag_out", 0.2f, C, g => g.MagOut()); Wav("mag_in", 0.25f, C, g => g.MagIn());
        Wav("hammer_cock", 0.2f, C, g => g.HammerCock()); Wav("hammer_drop", 0.15f, C, g => g.HammerDrop()); Wav("safety", 0.1f, C, g => g.Click());
        Wav("shotgun_shot", 0.8f, s => new ShotRecipe(s, P), g => g.Shotgun(1)); Wav("pistol_shot", 0.5f, s => new ShotRecipe(s, P), g => g.Pistol(1, ShotSlideBackAt, ShotSlideHomeAt));
        for (int k = 0; k < 3; k++) { int kind = k; foreach (var (on, h) in new[] { ("rock", 1f), ("hardpack", 0.7f), ("sand", 0.15f) }) Wav(landNames[k].Replace(' ', '_') + "_" + on, 0.3f, s => new DropRecipe(s, P, kind), g => g.Land(3.5f, h)); }
        foreach (ImpactRecipe.On on in Enum.GetValues(typeof(ImpactRecipe.On))) Wav("hit_" + on.ToString().ToLowerInvariant(), 0.4f, s => new ImpactRecipe(s, P), g => g.Hit(on, 72, 0));
    }
}
