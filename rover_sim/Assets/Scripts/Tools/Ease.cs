using System;
using UnityEngine;

/// <summary>
/// Motion for everything on screen that isn't physics (cameras, the menus, the title scene). Two tools:
/// curves over a fixed time (menus: <see cref="Out"/>, <see cref="InOut"/>, <see cref="MinJerk"/>), and critically damped springs
/// for anything that can be interrupted or chases a moving target (cameras, hover): they keep their velocity when the target
/// changes, never overshoot from rest, and are solved exactly, so the motion is the same at 30 and 300 fps.
/// </summary>
public static class Ease
{
    /// <summary>Seconds this frame took on the wall clock (menus and cameras move while the simulation is paused or slowed), a frame
    /// that hung counts as 50 ms (a flight started by a hitch isn't over before it is seen). Recording at a fixed frame time: that.</summary>
    public static float Dt => Time.captureDeltaTime > 0 ? Time.captureDeltaTime : Mathf.Clamp(Time.unscaledDeltaTime, 1e-5f, 0.05f);

    public static float Out(float t) { t = 1 - Mathf.Clamp01(t); return 1 - t * t * t; }
    public static float InOut(float t) { t = Mathf.Clamp01(t); return t * t * (3 - 2 * t); }
    /// <summary>Minimum-jerk move (what a steady hand or a camera crane does): velocity and acceleration are zero at both ends.</summary>
    public static float MinJerk(float t) { t = Mathf.Clamp01(t); return t * t * t * (10 + t * (6 * t - 15)); }

    /// <summary>One step of a critically damped spring towards <paramref name="target"/> (exact solution). <paramref name="omega"/>:
    /// natural frequency, 1/s; 90 % of the way after ~3.9 / omega.</summary>
    public static float Spring(ref float x, ref float v, float target, float omega, float dt)
    {
        float d = x - target, e = Mathf.Exp(-omega * dt), b = v + omega * d;
        x = target + (d + b * dt) * e;
        v = (v - omega * b * dt) * e;
        return x;
    }

    public static Vector3 Spring(ref Vector3 x, ref Vector3 v, Vector3 target, float omega, float dt)
    {
        float e = Mathf.Exp(-omega * dt);
        Vector3 d = x - target, b = v + omega * d;
        x = target + (d + b * dt) * e;
        v = (v - omega * dt * b) * e;
        return x;
    }

    /// <summary>The same for an angle in degrees (the short way round).</summary>
    public static float SpringAngle(ref float x, ref float v, float target, float omega, float dt)
    {
        float t = x + Mathf.DeltaAngle(x, target);
        return Spring(ref x, ref v, t, omega, dt);
    }

    /// <summary>A value that starts, stops and turns round gently: a spring chasing a spring (acceleration has no steps either).
    /// For moves between two states that a click can reverse at any moment.</summary>
    [Serializable]
    public struct Glide
    {
        public float x, v; float m, mv;
        /// <summary>The first spring: where <see cref="x"/> will be a moment later.</summary>
        public float Lead => m;
        public Glide(float at) { x = m = at; v = mv = 0; }
        public float Step(float target, float omega, float dt)
        {
            Spring(ref m, ref mv, target, omega, dt);
            Spring(ref x, ref v, m, omega, dt);
            if (Mathf.Abs(x - target) < 1e-4f && Mathf.Abs(v) < 1e-3f && Mathf.Abs(m - target) < 1e-4f) { x = m = target; v = mv = 0; }
            return x;
        }
        public void Set(float at) { x = m = at; v = mv = 0; }
    }

    /// <summary>Quintic that takes an offset <paramref name="d0"/> moving at <paramref name="v0"/> to rest at zero after <paramref name="T"/> seconds
    /// (velocity and acceleration zero there): lays a cut's jump over the new motion and lets it fade.</summary>
    public static Vector3 Decay(Vector3 d0, Vector3 v0, float t, float T)
    {
        if (t >= T) return Vector3.zero;
        float s = t / T, s3 = s * s * s, s4 = s3 * s, s5 = s4 * s;
        return d0 * (1 - 10 * s3 + 15 * s4 - 6 * s5) + v0 * (T * (s - 6 * s3 + 8 * s4 - 3 * s5));
    }

    public static float Decay(float d0, float v0, float t, float T)
    {
        if (t >= T) return 0;
        float s = t / T, s3 = s * s * s, s4 = s3 * s, s5 = s4 * s;
        return d0 * (1 - 10 * s3 + 15 * s4 - 6 * s5) + v0 * (T * (s - 6 * s3 + 8 * s4 - 3 * s5));
    }
}
