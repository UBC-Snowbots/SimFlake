using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// One part of a robot that can be shot (the astronaut's <see cref="ShotgunItem"/>): a camera, the IMU, GPS, lidar, a
/// drive motor, an arm link, the electronics bay. Each has health; hits take some off (and always throw sparks and leave
/// a pellet mark), below half it smokes a little, at zero it is destroyed: what it does stops (<see cref="Broken"/>, set
/// up by <see cref="RobotDamage"/>: a sensor's scripts are disabled so its topic goes silent, a motor coasts, an arm link
/// comes off), and it smokes and sparks until repaired.
///
/// Hit test: a part is hit either through its own colliders (pellet ray hits a collider whose nearest Damageable parent
/// is this one) or, for parts without colliders (chassis_2024's lidar, the IMU inside the body), through
/// <see cref="box"/>, a box in this transform's space tested against the ray (<see cref="RayBox"/>). Nothing here adds
/// colliders to the robot, so physics, the lidar and the arm's overlap rules are unchanged.
/// </summary>
public class Damageable : MonoBehaviour
{
    /// <summary>Structure = a wheel's mount on its motor, a bogie, a rocker, the camera mast (<see cref="ChassisBreakage"/>): at zero it comes off.</summary>
    public enum Kind { Camera, Imu, Gps, Lidar, DriveMotor, ArmLink, Electronics, Structure }

    public Kind kind;
    public string label = "PART";
    public float maxHealth = 100f;
    public float health = 100f;
    [Tooltip("Hit box in local space for parts without colliders of their own (size 0 = colliders only).")]
    public Bounds box;
    [Tooltip("Only hits on colliders of this body count (the electronics bay: the chassis body, not the rockers).")]
    public ArticulationBody onlyBody;

    public bool Destroyed { get; private set; }
    public float Fraction => maxHealth > 0 ? Mathf.Clamp01(health / maxHealth) : 0;
    /// <summary>The robot this part belongs to.</summary>
    public RobotDamage Owner { get; internal set; }

    /// <summary>Called when the part is destroyed / repaired (filled in by <see cref="RobotDamage"/>).</summary>
    public Action Broken, Repaired;
    /// <summary>Called on every hit with the health left (arm links weaken as they are hit).</summary>
    public Action<float> Damaged;

    public static readonly List<Damageable> All = new List<Damageable>();
    /// <summary>How a part that comes off came off, for the log and the toast: "shot off" (the shotgun); the rock pick hammer
    /// sets "knocked off" around its blows.</summary>
    public static string Cause = "shot off";
    /// <summary>Any part destroyed: (part).</summary>
    public static event Action<Damageable> PartDestroyed;

    readonly List<GameObject> effects = new List<GameObject>();
    GameObject lightSmoke;

    void OnEnable() { if (!All.Contains(this)) All.Add(this); }
    void OnDisable() { All.Remove(this); }
    void OnDestroy() { ClearEffects(); }

    /// <summary>Ray against <see cref="box"/>; distance along the ray or +inf.</summary>
    public float RayBox(Ray worldRay, float maxDist)
    {
        if (box.size.sqrMagnitude <= 0) return float.PositiveInfinity;
        var t = transform;
        var local = new Ray(t.InverseTransformPoint(worldRay.origin), t.InverseTransformVector(worldRay.direction));
        if (box.Contains(local.origin) || !box.IntersectRay(local, out float dist)) return float.PositiveInfinity;
        float world = Vector3.Distance(worldRay.origin, t.TransformPoint(local.GetPoint(dist)));
        return world <= maxDist ? world : float.PositiveInfinity;
    }

    /// <summary>Take a hit: <paramref name="damage"/> health points at <paramref name="point"/>, travelling along
    /// <paramref name="dir"/>. <paramref name="surface"/> = the transform the mark sticks to. <paramref name="showEffects"/> false:
    /// no sparks or mark (a second part hit by the same pellet: a wheel's motor and its mount).</summary>
    public void Hit(float damage, Vector3 point, Vector3 dir, Vector3 normal, Transform surface, bool showEffects = true)
    {
        if (showEffects)
        {
            DamageEffects.Sparks(point, Vector3.Reflect(dir, normal), Destroyed ? 6 : 14);
            DamageEffects.Mark(point, normal, surface != null ? surface : transform);
        }
        if (Destroyed) return;
        health = Mathf.Max(0, health - damage);
        Damaged?.Invoke(health);
        if (health <= 0) Break();
        else if (Fraction < 0.5f && lightSmoke == null && kind != Kind.Structure)
        {
            lightSmoke = DamageEffects.Smoke(transform, LocalCentre, 0.35f * Size);
            effects.Add(lightSmoke);
        }
    }

    Vector3 LocalCentre => box.size.sqrMagnitude > 0 ? box.center : Vector3.zero;
    float Size => box.size.sqrMagnitude > 0 ? Mathf.Clamp(Vector3.Scale(box.size, transform.lossyScale).magnitude, 0.08f, 1f) : 0.2f;

    /// <summary>Destroy the part now (also from code / tests).</summary>
    public void Break()
    {
        if (Destroyed) return;
        Destroyed = true;
        health = 0;
        Vector3 c = transform.TransformPoint(LocalCentre);
        DamageEffects.Burst(c, Size);
        float s = Size;
        if (kind == Kind.Structure)
        {
            // it comes off (Broken -> ChassisBreakage): the burst where it gave way, no smoke or fire after
            Debug.Log($"[Damage] {Owner?.name ?? transform.root.name}: {label} {Cause}");
            Broken?.Invoke();
            PartDestroyed?.Invoke(this);
            return;
        }
        bool big = kind == Kind.Electronics || kind == Kind.DriveMotor;
        effects.Add(DamageEffects.Smoke(transform, LocalCentre, big ? 1.4f * Mathf.Max(s, 0.3f) : Mathf.Max(s, 0.12f) * 1.6f, dark: true));
        effects.Add(DamageEffects.SparkFountain(transform, LocalCentre, kind == Kind.Electronics ? 2f : 1f));
        if (kind == Kind.Electronics) effects.Add(DamageEffects.Fire(transform, LocalCentre, 0.25f));
        Debug.Log($"[Damage] {Owner?.name ?? transform.root.name}: {label} destroyed");
        Broken?.Invoke();
        PartDestroyed?.Invoke(this);
    }

    /// <summary>Back to full health, working again, effects gone.</summary>
    public void Repair()
    {
        bool was = Destroyed;
        Destroyed = false;
        health = maxHealth;
        ClearEffects();
        if (was) Repaired?.Invoke();
        Damaged?.Invoke(health);
    }

    void ClearEffects()
    {
        foreach (var e in effects) if (e != null) Destroy(e);
        effects.Clear();
        lightSmoke = null;
        DamageEffects.ClearMarks(transform);
    }
}
