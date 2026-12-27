using System;
using SimFlake.Audio;
using UnityEngine;

/// <summary>
/// An astronaut's own sounds (part Astronaut): breathing in the helmet when you are in their head (first person), and round them the suit's
/// cloth rubbing as fast as the limbs turn, the pack thumping with the steps, a pat when they take or change an item, the command device's
/// keys and buzzer, the sign's pole, the body falling (every ragdoll part by the energy its impact takes out). Recipes:
/// <see cref="BreathRecipe"/>, <see cref="SuitRecipe"/>, <see cref="DeviceRecipe"/>.
/// One per actor with <see cref="Footprints"/> (made by <see cref="SimAudio.Surroundings"/>); a network puppet has only bones and steps, and gets
/// the cloth and the pack from those. Follows the actor from outside its hierarchy, so freezing or rebuilding a puppet doesn't touch it.
/// </summary>
[DefaultExecutionOrder(200)]    // after the body is posed
public class AstronautSound : MonoBehaviour
{
    /// <summary>Where the breath comes from: phase 0..1 (in: 0..0.45, out: the rest) and exertion 0..1, so sound and chest move together.
    /// Not set: the small model below (from the walking speed).</summary>
    public static Func<AstronautController, (float phase, float exertion)> BreathSource;

    Footprints prints; AstronautController body; CharacterLook look; ActorHotbar hotbar; ActorHealth health;
    SoundSource suitSrc, headSrc, deviceSrc; SuitRecipe suit; BreathRecipe breath; DeviceRecipe device;
    Transform chest, head, handR; readonly Transform[] limbs = new Transform[8]; readonly Quaternion[] was = new Quaternion[8]; bool wasSet; Transform skeleton;
    float phase, exertion, sentAt = -10, move; int command = -1; bool grounded = true, raised, falling;
    CommandDeviceItem dev;
    static readonly string[] LimbNames = { "UpperArm.L", "UpperArm.R", "LowerArm.L", "LowerArm.R", "UpperLeg.L", "UpperLeg.R", "LowerLeg.L", "LowerLeg.R" };

    public float Exertion => exertion; public float Phase => phase;
    /// <summary>How fast the limbs turn (rad/s, as the cloth hears it).</summary>
    public float LimbSpeed => move;
    public int Falls { get; private set; }

    public static AstronautSound For(Footprints f)
    {
        var go = new GameObject("Sound (astronaut)"); var s = go.AddComponent<AstronautSound>(); s.Init(f); return s;
    }

    void Init(Footprints f)
    {
        prints = f; body = f.GetComponent<AstronautController>(); look = f.GetComponent<CharacterLook>(); hotbar = f.GetComponent<ActorHotbar>(); health = f.GetComponent<ActorHealth>();
        int part = (int)SimAudio.Part.Astronaut; Vector3 p = f.transform.position + Vector3.up;
        suitSrc = SoundSource.Create<OneShotSource>(transform, p, "Sound (suit)"); suit = new SuitRecipe(suitSrc.Synth, part);
        if (body != null)
        {
            headSrc = SoundSource.Create<OneShotSource>(transform, p, "Sound (breath)"); headSrc.Emitter.inside = true; breath = new BreathRecipe(headSrc.Synth, part);
            body.Landed += OnLanded; CommandDeviceItem.Sent += OnSent;
        }
        Footprints.Planted += OnPlanted; phase = UnityEngine.Random.value;
    }
    void OnDestroy() { Footprints.Planted -= OnPlanted; CommandDeviceItem.Sent -= OnSent; if (body != null) body.Landed -= OnLanded; }

    float Cloth => look == null || look.fishbowlHelmet ? 1f : 0.6f;      // a pressure suit rustles more than overalls

    void OnPlanted(Footprints f, Vector3 at, float load, float depth, float heel) { if (f == prints) suit.Jolt(heel > 1.2f ? heel * 0.7f : Mathf.Lerp(heel, 0.35f + 0.7f * exertRun, 0.6f), Cloth); }
    float exertRun;
    void OnLanded(float v) { if (v > 1.5f) breath?.Effort(Mathf.Min(v / 4f, 1.2f), HeadGain); }
    void OnSent(AstronautController a, string c) { if (a == body) { sentAt = Time.time; Device()?.Key(); } }

    DeviceRecipe Device()
    {
        if (deviceSrc == null && handR != null) { deviceSrc = SoundSource.Create<OneShotSource>(transform, handR.position, "Sound (command device)"); device = new DeviceRecipe(deviceSrc.Synth, (int)SimAudio.Part.Astronaut); }
        return device;
    }

    float headGain; float HeadGain => headGain;

    void FindBones()
    {
        var root = look != null && look.skeleton != null ? look.skeleton : prints.transform;
        if (skeleton == root && chest != null) return;
        skeleton = root; wasSet = false; chest = head = handR = null; Array.Clear(limbs, 0, limbs.Length);
        foreach (var t in root.GetComponentsInChildren<Transform>(true))
        {
            int i = Array.IndexOf(LimbNames, t.name);
            if (i >= 0 && limbs[i] == null) limbs[i] = t; else if (t.name == "Chest" && chest == null) chest = t; else if (t.name == "Head" && head == null) head = t; else if (t.name == "Wrist.R" && handR == null) handR = t;
        }
    }

    void LateUpdate()
    {
        if (prints == null) { Destroy(gameObject); return; }
        float dt = Time.deltaTime; if (dt <= 0) return;
        FindBones();
        Vector3 at = chest != null ? chest.position : prints.transform.position + Vector3.up; suitSrc.transform.position = at;
        if (headSrc != null && head != null) headSrc.transform.position = head.position;
        bool dead = body != null && body.Dead, near = (at - SimAudio.Mixer.ear.pos).sqrMagnitude < 25f * 25f;

        // cloth: how fast each limb turns against the chest
        float turn = 0;
        if (near && chest != null)
        {
            var inv = Quaternion.Inverse(chest.rotation);
            for (int i = 0; i < limbs.Length; i++)
            {
                if (limbs[i] == null) continue;
                var q = inv * limbs[i].rotation; if (wasSet) turn += Mathf.Min(Quaternion.Angle(was[i], q) * Mathf.Deg2Rad / dt, 25f) * (i < 4 ? 0.3f : 0.22f); was[i] = q;
            }
            wasSet = true;
        }
        else wasSet = false;
        move = Mathf.Lerp(move, Mathf.Min(turn, 16f), 1 - Mathf.Exp(-dt / 0.05f));
        suit.Move(move, Cloth);

        if (body == null) return;                      // a puppet: the rest is not known here
        Breath(dt, dead);
        Hands();
        WatchFall();
    }

    void Breath(float dt, bool dead)
    {
        float speed = body.Velocity.magnitude; exertRun = Mathf.Clamp01(speed / Mathf.Max(body.runSpeed, 1f));
        if (BreathSource != null) (phase, exertion) = BreathSource(body);
        else
        {
            // walking is easy; running at 3.2 m/s in a suit winds one in a quarter of a minute, half a minute to recover (estimates)
            float work = Mathf.Clamp01(Mathf.InverseLerp(1.2f, body.runSpeed, speed)) * 0.95f + (speed > 0.3f ? 0.06f : 0);
            exertion = Mathf.Lerp(exertion, work, 1 - Mathf.Exp(-dt / (work > exertion ? 13f : 17f)));
            phase = Mathf.Repeat(phase + dt * Mathf.Lerp(13.5f, 40f, exertion) / 60f, 1f);
        }
        // in their head: the view in their eyes
        bool inHead = !dead && Actor.Current == body && body.view == AstronautController.ViewMode.FirstPerson && body.Look != null && (body.Look.position - SimAudio.Mixer.ear.pos).sqrMagnitude < 0.8f * 0.8f;
        bool bowl = look == null || look.fishbowlHelmet;
        headGain = inHead ? bowl ? 1f : 0.45f : 0;
        if (inHead) breath.Breathe(phase, exertion, headGain, bowl); else breath.Quiet();
        suit.Breathe(phase, exertion, inHead || dead ? 0 : bowl ? 0.5f : 1f);

        bool g = body.Grounded || body.IsLimp;
        if (!g && grounded && body.Velocity.y > 1.2f) { breath.Effort(inHead ? 1f : 0, headGain); suit.Pat(1.5f); }        // jumping off
        grounded = g;
    }

    // the moment the hand has it, or lets go of it (it may hang on the body, lie on the ground)
    void OnEnable() => AstronautController.ItemHandled += Handled;
    void OnDisable() => AstronautController.ItemHandled -= Handled;
    void Handled(AstronautController a, ActorItem item, bool taken) { if (a == body && a != null && suit != null) suit.Pat(taken ? 1.4f : 1f); }

    void Hands()
    {
        if (hotbar != null)
        {
            var it = hotbar.Current;
            if (it is SignItem s) { if (s.raised != raised) { raised = s.raised; suit.Pat(1.3f); suit.Knock(raised ? 1f : 0.6f, raised ? 0.3f : 0.22f); } } else raised = false;
            var d = it as CommandDeviceItem;
            if (d != null && d == dev && d.command != command) Device()?.Key();
            dev = d; if (d != null) command = d.command;
        }
        if (device == null) return;
        if (handR != null) deviceSrc.transform.position = handR.position;
        // "sent": two notes up
        float u = Time.time - sentAt - 0.05f; device.Tone(u < 0 || u > 0.21f ? 0 : u < 0.07f ? 2350 : u < 0.095f ? 0 : 2790, 38f);
    }

    void WatchFall()
    {
        var rb = health != null ? health.RagdollBodies : null; bool now = rb != null && rb.Count > 0;
        if (now && !falling)
            foreach (var b in rb) if (b != null) { if (!b.TryGetComponent(out BodyFallRelay r)) r = b.gameObject.AddComponent<BodyFallRelay>(); r.sound = this; }
        falling = now;
    }

    /// <summary>A part of the limp body hit something, losing <paramref name="joules"/>.</summary>
    internal void Fall(float joules, Vector3 at) { Falls++; suit.Fall(joules, SimAudio.Hardness(SimAudio.GroundAt(at)) < 0.6f); }
}

/// <summary>On each body of a ragdoll: tells <see cref="AstronautSound"/> how hard it lands.</summary>
public class BodyFallRelay : MonoBehaviour
{
    internal AstronautSound sound; float last = -1;
    void OnCollisionEnter(Collision c)
    {
        if (sound == null || Time.time - last < 0.07f || c.contactCount == 0) return;
        var rb = GetComponent<Rigidbody>(); if (rb == null) return;
        // the part's motion into what it hits (the solver's impulse in the first step says little: joints hold the rest back)
        var p = c.GetContact(0); float v = Mathf.Abs(Vector3.Dot(c.relativeVelocity, p.normal)), e = 0.5f * rb.mass * v * v; if (e < 0.25f) return;
        last = Time.time; sound.Fall(e, p.point);
    }
}
