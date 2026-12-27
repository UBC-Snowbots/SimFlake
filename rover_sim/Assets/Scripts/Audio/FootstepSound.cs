using SimFlake.Audio;
using UnityEngine;

/// <summary>
/// An actor's footsteps (part Footsteps), one source per boot, from <see cref="Footprints"/> plant events: made on every machine from its
/// own events (other players' prints arrive as events too). What a step is made of: <see cref="BootRecipe"/>. How it is walked comes from the
/// steps themselves (distance and time since the last one), so it is the same for our astronaut and for a puppet of someone else's:
/// slow and soft crouching, a heavier and shorter contact running, both feet at once landing a jump.
/// </summary>
public class FootstepSound : SoundSource
{
    public override bool Local => true;
    BootRecipe boot; FootstepSound other; internal Footprints owner;
    Vector3 lastAt; float lastT = -10f, pace = 0.9f; bool next;
    /// <summary>For tests: what the last step was.</summary>
    public BootRecipe.Kind LastKind { get; private set; } public float LastSpeed { get; private set; } public float LastStance { get; private set; }

    protected override void Awake()
    {
        base.Awake();
        boot = new BootRecipe(synth, (int)SimAudio.Part.Footsteps, 0.97f + 0.06f * Random.value);
    }

    // not a child of the actor (a puppet's scripts get frozen with it): goes when the actor does
    void LateUpdate() { if (owner == null) Destroy(gameObject); }

    /// <summary>What the ground does under a boot.</summary>
    public static BootRecipe.Kind KindOf(GroundSpec g) =>
        g == null ? BootRecipe.Kind.Crust : g.grainSize <= 0 ? BootRecipe.Kind.Rock : g.grainSize < 0.001f ? BootRecipe.Kind.Sand
        : g.grainSize < 0.0025f ? BootRecipe.Kind.Clay : g.grainSize < 0.006f ? BootRecipe.Kind.Crust : BootRecipe.Kind.Gravel;

    /// <summary>A foot came down. The two boots take turns.</summary>
    /// <param name="heelSpeed">m/s: a few tenths walking, a jump's landing speed</param>
    public void Step(Vector3 point, float load, float depth, float heelSpeed)
    {
        if (other == null) { other = Create<FootstepSound>(null, point, "Sound (other boot)"); other.owner = owner; }
        float now = Time.time, dt = now - lastT, dist = Vector3.Distance(point, lastAt);
        bool landing = heelSpeed > 1.2f;
        // the first step from standing: an easy one. Turning on the spot or shuffling: small and slow
        // (half of it the pace so far: the quick shuffle that starts a walk is no run, and two feet down within a quarter second say nothing)
        pace = dt > 1.3f ? 0.9f : dt > 0.26f ? 0.5f * (pace + Mathf.Clamp(dist / dt, 0.3f, 6f)) : pace; float run = Mathf.InverseLerp(1.7f, 3f, pace);
        float v = landing ? heelSpeed : Mathf.Lerp(Mathf.Min(heelSpeed, 1.1f), Mathf.Lerp(0.2f, 1.15f, Mathf.InverseLerp(0.4f, 3.6f, pace)), 0.75f);
        float stance = landing ? 0.5f : Mathf.Clamp(Mathf.Lerp(1.2f, 0.72f, run) * Mathf.Clamp(dt, 0.25f, 0.9f), 0.2f, 1f);
        if (dt < 1.3f && !landing) load *= Mathf.Lerp(1f, 1.5f, run * Mathf.InverseLerp(2100f, 1100f, load));                   // running on a walker's load
        lastAt = point; lastT = now; next = !next;
        // landing, both feet report at once; no one lands on both at the same instant (two equal hits would add up to one twice as loud)
        float keep = Synth.StepDelay; if (landing && dt < 0.02f) Synth.StepDelay += 0.014f + 0.03f * Random.value;
        (next ? this : other).Plant(point, load, depth, v, stance, landing);
        Synth.StepDelay = keep;
    }

    void Plant(Vector3 point, float load, float depth, float v, float stance, bool landing)
    {
        transform.position = point; Emitter.pos = point + Vector3.up * 0.03f; Emitter.groundY = point.y;
        GroundSpec g = SimAudio.GroundAt(point);
        LastKind = KindOf(g); LastSpeed = v; LastStance = stance;
        boot.Step(LastKind, g != null ? g.grainSize : 0.003f, depth, load, v, stance, landing);
    }
}
