using System.Collections.Generic;
using SimFlake.Audio;
using UnityEngine;
using static SimAudio;

/// <summary>What a collider is made of, for the ear: by its PhysicMaterial's name, else soil or floor (<see cref="SimAudio.GroundAt"/>), else metal if it moves.</summary>
public static class Surfaces
{
    static readonly Dictionary<PhysicMaterial, Stuff?> known = new Dictionary<PhysicMaterial, Stuff?>();
    // first match wins
    static readonly (string part, Stuff stuff)[] Names =
    {
        ("handle (rubber)", Stuff.Rubber), ("hammer steel", Stuff.Steel), ("hammer grip", Stuff.Rubber), ("gripper", Stuff.Rubber), ("pad", Stuff.Rubber), ("tread", Stuff.Rubber),
        ("wheel", Stuff.Rubber), ("gasket", Stuff.Rubber), ("key brass", Stuff.Brass), ("lock face", Stuff.Brass), ("cache", Stuff.Aluminium), ("drawer", Stuff.Sheet), ("panel", Stuff.Sheet),
        ("latch", Stuff.Steel), ("tube cap", Stuff.Plastic), ("glass", Stuff.Glass), ("hose", Stuff.Fabric), ("wing", Stuff.Plastic), ("polyprop", Stuff.Plastic), ("button", Stuff.Plastic),
        ("control", Stuff.Plastic), ("switch cover", Stuff.Plastic), ("switch", Stuff.Steel), ("wood", Stuff.Wood), ("asphalt", Stuff.Concrete), ("concrete", Stuff.Concrete), ("rock", Stuff.Rock),
    };

    public static Stuff Of(Collider c, Vector3 at, out float grain)
    {
        grain = 0;
        if (c == null) return Stuff.Concrete;
        var pm = c.sharedMaterial; Stuff? s = null;
        if (pm != null && !known.TryGetValue(pm, out s))
        {
            string n = pm.name.ToLowerInvariant();
            foreach (var q in Names) if (n.Contains(q.part)) { s = q.stuff; break; }
            known[pm] = s;
        }
        if (s != null) return s.Value;
        if (c.attachedRigidbody != null || c.attachedArticulationBody != null) return Stuff.Aluminium;
        return Ground(at, out grain);
    }

    public static Stuff Ground(Vector3 at, out float grain)
    {
        var g = GroundAt(at); grain = g != null ? g.grainSize : 0;
        if (g == null || !g.deformable) return grain >= 0.006f ? Stuff.Gravel : g != null && grain <= 0 ? Stuff.Rock : Stuff.Concrete;
        return grain >= 0.006f ? Stuff.Gravel : grain < 0.001f && g.crustStrength <= 0 ? Stuff.Sand : Stuff.Dirt;
    }
}

/// <summary>
/// The knocks and scrapes of a loose thing (part Props): put on its Rigidbody with <see cref="Add"/> and a <see cref="Things"/> (how it rings). An impact is
/// a contact whose impulse jumps to more than three times what carries the weight and twice the step before (speculative contacts "enter" a step early, and a
/// second corner landing is the same pair as the first). Its energy: what the impulse takes out of the motion, never more than the thing had.
/// The source is made at the first sound; asleep, there are no callbacks and nothing runs. A multiplayer client hears the host's.
/// </summary>
public class ImpactSound : MonoBehaviour
{
    Things thing; Rigidbody body; ImpactSource source; bool pooled; float size = 1;
    readonly Collider[] who = new Collider[8]; readonly float[] last = new float[8]; int turn;
    float keBefore, quiet, slideW, slideV; Vector3 slip; Stuff slideMine, slideOn;

    public static void Add(Rigidbody b, Things t)
    {
        if (!Enabled || b == null || b.TryGetComponent(out ImpactSound _)) return;
        var s = b.gameObject.AddComponent<ImpactSound>(); s.thing = t; s.body = b;
    }

    /// <summary>A stone that was knocked loose: stones share a few sources (there can be hundreds), their pitch follows their size.</summary>
    public static void Stone(Rigidbody b)
    {
        if (!Enabled || b == null || b.TryGetComponent(out ImpactSound _)) return;
        var s = b.gameObject.AddComponent<ImpactSound>(); s.thing = Things.Stone; s.body = b; s.pooled = true;
        s.size = Mathf.Clamp(Mathf.Pow(Mathf.Max(b.mass, 0.01f) / 1.4f, -1f / 3f), 0.3f, 4f);       // 1.4 kg = 10 cm across
    }

    float Weight => body.mass * 9.81f * Time.fixedDeltaTime;

    void OnCollisionEnter(Collision c) => Touch(c, true);
    void OnCollisionStay(Collision c) => Touch(c, false);
    void OnCollisionExit(Collision c) { for (int i = 0; i < who.Length; i++) if (ReferenceEquals(who[i], c.collider)) { who[i] = null; last[i] = 0; } }

    void Touch(Collision c, bool enter)
    {
        if (body == null || c.contactCount == 0 || SimFlake.Net.NetSession.IsClient) return;
        int k = -1; for (int i = 0; i < who.Length; i++) if (ReferenceEquals(who[i], c.collider)) { k = i; break; }
        if (k < 0) { k = turn; turn = (turn + 1) % who.Length; who[k] = c.collider; last[k] = 0; }
        float J = c.impulse.magnitude, prev = last[k]; last[k] = J;
        if (J < 1e-7f) return;
        var cp = c.GetContact(0);
        Vector3 p = cp.point, n = cp.normal, v = body.GetPointVelocity(p) - VelocityOf(c.collider, p);
        if (J > 3 * Weight && J > 2 * prev)
        {
            float Jn = Mathf.Abs(Vector3.Dot(c.impulse, n)), m = EffectiveMass(p, n);
            var ob = c.rigidbody; if (ob != null && !ob.isKinematic) m = 1f / (1f / m + 1f / Mathf.Max(ob.mass, 1e-3f));
            float speed = Jn / m, joules = Mathf.Min(0.5f * m * speed * speed, Mathf.Max(keBefore, 0.5f * body.mass * c.relativeVelocity.sqrMagnitude));
            joules = Mathf.Min(joules, 32 * body.mass);      // over 8 m/s it is a glitch or a test, not something to hear
            if (joules < 3e-6f) return;
            var mine = Mine(cp.thisCollider, p); var on = Surfaces.Of(c.collider, p, out float grain);
            if (pooled) { StoneHit(p, joules, m, speed, on, grain); return; }
            Voices().Hit(0, joules, m, speed, mine, on, grain);
            return;
        }
        // sliding: friction power (friction 0.4, taken from the push rather than looked up)
        // (over 50 ms: held in a gripper the contact shivers at a few cm/s without going anywhere)
        Vector3 t = v - Vector3.Dot(v, n) * n; slip += (t - slip) * Mathf.Clamp01(Time.fixedDeltaTime / 0.05f); float vt = Mathf.Min(t.magnitude, slip.magnitude);
        if (vt < 0.015f || pooled) return;
        slideW += 0.4f * Mathf.Abs(Vector3.Dot(c.impulse, n)) / Time.fixedDeltaTime * vt; slideV = Mathf.Max(slideV, vt);
        slideMine = Mine(cp.thisCollider, p); slideOn = Surfaces.Of(c.collider, p, out _);
    }

    Stuff Mine(Collider c, Vector3 p) => c != null && c.sharedMaterial != null ? Surfaces.Of(c, p, out _) : thing.stuff;

    static Vector3 VelocityOf(Collider c, Vector3 p) => c == null ? Vector3.zero : c.attachedRigidbody != null ? c.attachedRigidbody.GetPointVelocity(p)
        : c.attachedArticulationBody != null ? c.attachedArticulationBody.GetPointVelocity(p) : Vector3.zero;

    float EffectiveMass(Vector3 p, Vector3 n)
    {
        Vector3 rn = Vector3.Cross(p - body.worldCenterOfMass, n), l = Quaternion.Inverse(body.rotation * body.inertiaTensorRotation) * rn, I = body.inertiaTensor;
        return 1f / (1f / body.mass + l.x * l.x / Mathf.Max(I.x, 1e-9f) + l.y * l.y / Mathf.Max(I.y, 1e-9f) + l.z * l.z / Mathf.Max(I.z, 1e-9f));
    }

    ImpactVoices Voices()
    {
        if (source == null) { source = SoundSource.Create<ImpactSource>(transform, body.worldCenterOfMass, "Sound (" + thing.name + ")"); source.Init(thing); }
        return source.voices;
    }

    void FixedUpdate()
    {
        if (body == null) { Destroy(this); return; }
        if (body.IsSleeping()) { if (slideV > 0 || quiet > 0) { quiet = slideV = slideW = 0; source?.voices.Slide(0, 0, 0, thing.stuff, slideOn); } return; }
        Vector3 w = Quaternion.Inverse(body.rotation * body.inertiaTensorRotation) * body.angularVelocity, I = body.inertiaTensor;
        keBefore = 0.5f * body.mass * body.velocity.sqrMagnitude + 0.5f * (I.x * w.x * w.x + I.y * w.y * w.y + I.z * w.z * w.z);
        // the contacts of the step before (callbacks come after this)
        if (slideW > 2e-4f) { Voices().Slide(0, Mathf.Min(slideW, 50), slideV, slideMine, slideOn); quiet = 1; }
        else if (quiet > 0) { quiet = 0; Voices().Slide(0, 0, 0, thing.stuff, slideOn); }
        slideW = slideV = 0;
    }

    static readonly System.Action<Synth> buildStone = s => { var v = new ImpactVoices(s, (int)Part.Props, Things.Stone.eff, Things.Stone.modes) { radius = Things.Stone.radius }; stones[s] = v; };
    static readonly Dictionary<Synth, ImpactVoices> stones = new Dictionary<Synth, ImpactVoices>();
    void StoneHit(Vector3 at, float joules, float m, float speed, Stuff on, float grain)
    {
        if (joules < 2e-4f) return;
        var s = OneShot("stone knock", at, buildStone, 5);
        if (s == null || !stones.TryGetValue(s, out var v)) return;
        v.Own(0).p[Body.Scale] = size;
        v.Hit(0, joules, m, speed, Stuff.Rock, on, grain);
    }
}

/// <summary>Where an <see cref="ImpactSound"/>'s voices are heard from.</summary>
public class ImpactSource : SoundSource
{
    public ImpactVoices voices;
    public void Init(Things t)
    {
        voices = new ImpactVoices(synth, (int)Part.Props, t.eff, t.modes) { radius = t.radius };
        if (t.clutter > 0) voices.Clutter(t.clutter, 2.5f, t.eff * 0.2f);
    }
}
