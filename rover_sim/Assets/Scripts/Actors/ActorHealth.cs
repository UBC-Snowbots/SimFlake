using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// A person's health (see <c>claude/actors.md</c>, "Health, damage and death"): hidden (no bar), 100 points, back to full
/// from nothing in <see cref="RegenSeconds"/>. Weapons hit body parts (capsules between the skeleton's bones, tested by ray
/// maths: no colliders, so lidar, footing and pointing rays are unaffected) and each pellet does that part's damage
/// (<see cref="Parts"/>): one in the head kills, a shotgun blast to the chest kills, arms and legs take a lot more. At 0
/// the person dies: the controller stops (<see cref="AstronautController.Die"/>), the body becomes a ragdoll
/// (<see cref="Ragdoll"/>) and stays where it falls. There is no respawn: it's a simulator.
/// Only the machine that simulates a person decides (single player, or the multiplayer host for everyone): on a network
/// client <see cref="Authoritative"/> is false and hits only stop pellets (effects), the host's word comes as messages.
/// On every astronaut (AstronautController adds it) and every network puppet.
/// </summary>
public class ActorHealth : MonoBehaviour
{
    public const float Max = 100f;
    public const float RegenSeconds = 60f;
    public static readonly List<ActorHealth> All = new List<ActorHealth>();

    /// <summary>Someone was hurt (health, damage done): hit feedback, the host telling a player.</summary>
    public static event Action<ActorHealth, float> Hurt;
    /// <summary>Someone died (health, what killed them): the host telling everyone, a puppet becoming a body.</summary>
    public static event Action<ActorHealth, string> Died;
    /// <summary>On this person only, before the ragdoll is made: stop animating / controlling.</summary>
    public event Action Dying;

    public float Health { get; private set; } = Max;
    public bool Dead { get; private set; }
    public string Name;
    /// <summary>Whatever owns this (a NetActorPuppet on the host: which player it is).</summary>
    public object Tag;
    public static bool Authoritative => !SimFlake.Net.NetSession.IsClient;

    /// <summary>A body part: a capsule from bone A to bone B (or A's length again past A when B is missing), its radius
    /// (suit included) and what one pellet does there (before range fall-off).</summary>
    public struct Part
    {
        public string name, a, b; public float radius, pellet;
        public Part(string name, string a, string b, float radius, float pellet) { this.name = name; this.a = a; this.b = b; this.radius = radius; this.pellet = pellet; }
    }

    /// <summary>Pellet damage per part (00 buckshot at full power: 9 pellets in the chest are 360, one in the head 100).</summary>
    public static readonly Part[] Parts =
    {
        new Part("head", "Head", "Head_end", 0.15f, 100f),     // helmet included
        new Part("neck", "Neck", "Head", 0.07f, 100f),
        new Part("chest", "Chest", "Neck", 0.19f, 40f),
        new Part("chest", "Torso", "Chest", 0.18f, 40f),
        new Part("belly", "Abdomen", "Torso", 0.17f, 25f),
        new Part("hips", "Hips", "Abdomen", 0.17f, 20f),
        new Part("upper arm", "UpperArm.L", "LowerArm.L", 0.065f, 10f),
        new Part("upper arm", "UpperArm.R", "LowerArm.R", 0.065f, 10f),
        new Part("forearm", "LowerArm.L", "Wrist.L", 0.055f, 7f),
        new Part("forearm", "LowerArm.R", "Wrist.R", 0.055f, 7f),
        new Part("hand", "Wrist.L", "Middle2.L", 0.05f, 5f),
        new Part("hand", "Wrist.R", "Middle2.R", 0.05f, 5f),
        new Part("thigh", "UpperLeg.L", "LowerLeg.L", 0.085f, 14f),
        new Part("thigh", "UpperLeg.R", "LowerLeg.R", 0.085f, 14f),
        new Part("shin", "LowerLeg.L", "Foot.L", 0.065f, 9f),
        new Part("shin", "LowerLeg.R", "Foot.R", 0.065f, 9f),
        new Part("foot", "Foot.L", "Foot.L_end", 0.055f, 5f),
        new Part("foot", "Foot.R", "Foot.R_end", 0.055f, 5f),
    };

    Transform[] pa = new Transform[0], pb = new Transform[0];
    Transform mappedFor;
    /// <summary>Pushes from the shots that killed (applied to the ragdoll).</summary>
    readonly List<(Vector3 point, Vector3 impulse)> pushes = new List<(Vector3, Vector3)>();
    float lastHitAt = -100;
    public string Cause { get; private set; }
    /// <summary>The ragdoll's bodies: once dead, or while limp (K, <c>AstronautLimp.cs</c>); empty otherwise.</summary>
    public List<Rigidbody> RagdollBodies { get; private set; } = new List<Rigidbody>();
    /// <summary>The body is a ragdoll now (dead or limp).</summary>
    public bool Ragdolled => RagdollBodies.Count > 0;
    Transform hipsBone;

    void OnEnable() { if (!All.Contains(this)) All.Add(this); }
    void OnDisable() { All.Remove(this); }

    /// <summary>The skeleton the parts hang from: the CharacterLook's (it swaps per body type), else everything under us.</summary>
    Transform Skeleton => TryGetComponent(out CharacterLook l) && l.skeleton != null ? l.skeleton : transform;

    void Map()
    {
        var skel = Skeleton;
        if (skel == mappedFor && pa.Length == Parts.Length) return;
        mappedFor = skel;
        var byName = new Dictionary<string, Transform>();
        foreach (var t in skel.GetComponentsInChildren<Transform>(true)) if (!byName.ContainsKey(t.name)) byName[t.name] = t;
        byName.TryGetValue("Hips", out hipsBone);
        pa = new Transform[Parts.Length]; pb = new Transform[Parts.Length];
        for (int i = 0; i < Parts.Length; i++)
        {
            byName.TryGetValue(Parts[i].a, out pa[i]);
            byName.TryGetValue(Parts[i].b, out pb[i]);
        }
    }

    /// <summary>The first body part the ray meets within <paramref name="maxDist"/>: its index in <see cref="Parts"/> and the
    /// distance; -1 if none. A dead body's parts are its ragdoll's colliders instead (ordinary physics rays).</summary>
    public int Raycast(Ray ray, float maxDist, out float dist)
    {
        dist = maxDist;
        if (Dead) return -1;
        Map();
        // cheap reject: a 1.3 m sphere round the body's middle (the hips: a limp body lies away from its root)
        Vector3 mid = hipsBone != null ? hipsBone.position : transform.position + transform.up * 0.95f;
        Vector3 toMid = mid - ray.origin;
        float along = Vector3.Dot(toMid, ray.direction);
        if (along < -1.5f || along > maxDist + 1.5f || (toMid - ray.direction * along).sqrMagnitude > 1.3f * 1.3f) return -1;
        int best = -1;
        for (int i = 0; i < Parts.Length; i++)
        {
            if (pa[i] == null) continue;
            Vector3 a = pa[i].position, b = pb[i] != null ? pb[i].position : a + (a - (pa[i].parent != null ? pa[i].parent.position : a)) * 0.5f;
            float t = Capsule(ray.origin, ray.direction, a, b, Parts[i].radius);
            if (t >= 0 && t < dist) { dist = t; best = i; }
        }
        return best;
    }

    /// <summary>Ray (unit direction) against the capsule a-b of radius r: distance to the entry, or -1 (after Inigo Quilez).</summary>
    public static float Capsule(Vector3 ro, Vector3 rd, Vector3 a, Vector3 b, float r)
    {
        Vector3 ba = b - a, oa = ro - a;
        float baba = Vector3.Dot(ba, ba), bard = Vector3.Dot(ba, rd), baoa = Vector3.Dot(ba, oa), rdoa = Vector3.Dot(rd, oa), oaoa = Vector3.Dot(oa, oa);
        float k = baba - bard * bard;
        if (baba > 1e-8f && k > 1e-9f)
        {
            float bb = baba * rdoa - baoa * bard, c = baba * oaoa - baoa * baoa - r * r * baba;
            float h = bb * bb - k * c;
            if (h < 0) return -1;
            float t = (-bb - Mathf.Sqrt(h)) / k;
            float y = baoa + t * bard;
            if (y > 0 && y < baba) return t >= 0 ? t : -1;
            Vector3 oc = y <= 0 ? oa : ro - b;                   // a cap
            float b2 = Vector3.Dot(rd, oc), c2 = Vector3.Dot(oc, oc) - r * r, h2 = b2 * b2 - c2;
            if (h2 > 0) { float t2 = -b2 - Mathf.Sqrt(h2); return t2 >= 0 ? t2 : -1; }
            return -1;
        }
        // degenerate (a point, or the ray along the axis): the nearer cap sphere
        Vector3 o2 = Vector3.Dot(oa, oa) < Vector3.Dot(ro - b, ro - b) ? oa : ro - b;
        float b3 = Vector3.Dot(rd, o2), c3 = Vector3.Dot(o2, o2) - r * r, h3 = b3 * b3 - c3;
        if (h3 < 0) return -1;
        float t3 = -b3 - Mathf.Sqrt(h3);
        return t3 >= 0 ? t3 : -1;
    }

    /// <summary>A hit on part <paramref name="part"/>: its pellet damage times <paramref name="scale"/> (range fall-off), and
    /// the push for the ragdoll if it kills. Only where <see cref="Authoritative"/>.</summary>
    public void Damage(int part, float scale, Vector3 point, Vector3 impulse, string by)
    {
        if (Dead || !Authoritative || part < 0 || part >= Parts.Length) return;
        float dmg = Parts[part].pellet * Mathf.Max(0, scale);
        Health -= dmg;
        lastHitAt = Time.time;
        if (Ragdolled) Ragdoll.Push(RagdollBodies, point, impulse);       // limp: the shot moves the body now
        else { pushes.Add((point, impulse)); if (pushes.Count > 32) pushes.RemoveAt(0); }
        Hurt?.Invoke(this, dmg);
        if (Health <= 0) Die(string.IsNullOrEmpty(by) ? Parts[part].name : $"shot by {by} ({Parts[part].name})");
    }

    /// <summary>Die now (also from a message: the host said so).</summary>
    public void Die(string cause)
    {
        if (Dead) return;
        Dead = true; Health = 0; Cause = cause;
        Debug.Log($"[Health] {Name ?? name} died: {cause}");
        Dying?.Invoke();
        if (!Ragdolled) RagdollBodies = Ragdoll.Make(Skeleton, Velocity(), pushes);    // already limp: that ragdoll falls on
        pushes.Clear();
        Died?.Invoke(this, cause);
    }

    /// <summary>Go limp while alive (only where <see cref="Authoritative"/>: physics is the host's): the skeleton becomes a
    /// ragdoll moving at <paramref name="velocity"/>. The caller has stopped its Animator and controller.</summary>
    public void MakeRagdoll(Vector3 velocity)
    {
        if (Ragdolled || Dead) return;
        RagdollBodies = Ragdoll.Make(Skeleton, velocity, pushes);
        pushes.Clear();
    }

    /// <summary>Getting up: the ragdoll comes apart, the bones stay where they lie (the animation takes them from there).</summary>
    public void RemoveRagdoll()
    {
        if (Dead || !Ragdolled) return;
        Ragdoll.Remove(RagdollBodies);
    }

    Vector3 Velocity() => TryGetComponent(out AstronautController a) ? a.Velocity : Vector3.zero;

    void Update()
    {
        if (Dead || !Authoritative || Health >= Max) { if (Time.time - lastHitAt > 1f) pushes.Clear(); return; }
        Health = Mathf.Min(Max, Health + Max / RegenSeconds * Time.deltaTime);
        if (Time.time - lastHitAt > 1f) pushes.Clear();
    }
}
