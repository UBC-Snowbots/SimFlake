using UnityEngine;

/// <summary>
/// The motion of a gun in the hands, shared by <see cref="ShotgunItem"/> and <see cref="PistolItem"/>: springs and time laws that
/// behave like arms with a weight in them, so nothing starts or stops dead and an act that is interrupted flows into the next.
///  - <see cref="Spring1"/>, <see cref="Spring3"/>: spring-dampers (recoil, being worked, lag behind the look);
///  - <see cref="Blend"/>: how far the gun is into a pose (at the eye, lowered to load, ...): a minimum-jerk ramp that a spring
///    follows, so it speeds up, slows down, runs a little past and settles, whenever it is reversed;
///  - <see cref="HandPath"/>: a hand's way through several places (quintic between them: velocity and acceleration are continuous,
///    a place it passes through isn't a stop);
///  - <see cref="HandTrack"/>: when a hand's job changes under way, the gap to the new target dies out over a set time from the
///    place and speed the hand had (inertialisation), instead of a jump.
/// How the body stands behind the gun (the torso turned side-on, the head on the stock): <see cref="BodyHold"/>, applied by
/// <c>AstronautCarry.cs</c>.
/// </summary>
public interface IHeldGun
{
    /// <summary>The gun animates being drawn itself: the hands don't drop and come up as when switching other items.</summary>
    bool OwnsDraw { get; }
    /// <summary>How the body should stand now.</summary>
    BodyHold Hold { get; }
}

/// <summary>The body behind a gun (angles in deg, lengths in m). These arms are short (0.42 m, shoulder to wrist): square to
/// the target the support hand is 19-29 cm short of a shotgun's forend. Turned side-on, as people stand behind a long gun, the
/// support shoulder is ahead and it gets there.</summary>
public struct BodyHold
{
    /// <summary>The upper body turned to the right (support shoulder ahead); the head keeps looking ahead.</summary>
    public float blade;
    /// <summary>The upper body bent forward (negative: back), the head kept level.</summary>
    public float lean;
    /// <summary>The head tipped to the right onto the stock, and the eye moved right over it (m).</summary>
    public float headTilt, eyeRight;
    /// <summary>Shoulder blades: the support shoulder reached forward, the gun side drawn back and up.</summary>
    public float reachLeft, tuckRight;
    /// <summary>How far the gun is pushing into the body now (m, recoil): the chest gives a few ms later.</summary>
    public float push;
}

/// <summary>x'' = w^2 (target - x) - 2 z w x', in steps well under 1/w.</summary>
public struct Spring1
{
    public float x, v;
    public float Step(float target, float w, float z, float dt)
    {
        int n = Mathf.Clamp(Mathf.CeilToInt(dt * w * 8f), 1, 24); float h = dt / n;
        for (int i = 0; i < n; i++) { v += (w * w * (target - x) - 2 * z * w * v) * h; x += v * h; }
        return x;
    }
}

public struct Spring3
{
    public Vector3 x, v;
    public Vector3 Step(Vector3 target, float w, float z, float dt)
    {
        int n = Mathf.Clamp(Mathf.CeilToInt(dt * w * 8f), 1, 24); float h = dt / n;
        for (int i = 0; i < n; i++) { v += (w * w * (target - x) - 2 * z * w * v) * h; x += v * h; }
        return x;
    }
}

/// <summary>0 .. 1 into a pose: a minimum-jerk ramp of <c>time</c> seconds, followed by a spring (it lags ~2z/w, runs ~2-4 %
/// past and settles).</summary>
public struct Blend
{
    float lin; Spring1 s;
    public float Value => s.x;
    /// <summary>The same within 0 .. 1 (no overshoot): for things that must not go past.</summary>
    public float Clamped => Mathf.Clamp01(s.x);
    public float Speed => s.v;
    public float Step(bool on, float time, float dt, float w = 34f, float z = 0.72f)
    {
        lin = Mathf.MoveTowards(lin, on ? 1f : 0f, dt / Mathf.Max(0.01f, time));
        s.Step(GunMath.MinJerk(lin), w, z, dt);
        if ((lin <= 0 || lin >= 1) && Mathf.Abs(s.x - lin) < 1e-4f && Mathf.Abs(s.v) < 1e-3f) { s.x = lin; s.v = 0; }
        return s.x;
    }
    public void Snap(float to) { lin = to; s.x = to; s.v = 0; }
}

public static class GunMath
{
    /// <summary>The guns draw and stow themselves (from the hip, <see cref="GunStow"/>). Off: the hands bring them (then they only hold).</summary>
    public static bool OwnDraw = false;
    /// <summary>10x^3 - 15x^4 + 6x^5: how a hand goes from rest to rest (Flash and Hogan's minimum-jerk reach).</summary>
    public static float MinJerk(float x) { x = Mathf.Clamp01(x); return x * x * x * (10f + x * (6f * x - 15f)); }
    public static float Seg(float t, float a, float b) => Mathf.Clamp01((t - a) / (b - a));
    /// <summary>0 at both ends of a pose change, 1 in the middle: for the arc the gun takes on the way.</summary>
    public static float Hump(float w) => 4f * Mathf.Clamp01(w) * (1f - Mathf.Clamp01(w));

    /// <summary>An elbow's direction as a pole for the arm's IK: out, down and back from the shoulder, never along the arm
    /// wherever the hand is in front of the body (then the elbow would flip).</summary>
    public static Vector3 Elbow(AstronautController body, bool right, float outward, float down, float back)
    {
        body.ArmReach(right, out var sh);
        Quaternion B = body.transform.rotation;
        return sh + B * (new Vector3(right ? outward : -outward, -down, -back) * 0.5f);
    }

    /// <summary>A hand's place on something: where its wrist goes, and how it is turned (+z fingers, +y thumb).</summary>
    public struct Pose
    {
        public Vector3 p; public Quaternion q;
        public Pose(Vector3 p, Vector3 fingers, Vector3 thumb) { this.p = p; q = Quaternion.LookRotation(fingers, thumb); }
        public Pose(Vector3 p, Quaternion q) { this.p = p; this.q = q; }
        public void To(ref ActorItem.HandTarget h) { h.position = p; h.fingers = q * Vector3.forward; h.thumb = q * Vector3.up; }
        public static Pose Of(in ActorItem.HandTarget h) => new Pose(h.position, h.fingers, h.thumb);
    }
}

/// <summary>A hand's way through places given now (they may move: on the gun, on the belt). Fill with <see cref="Add"/> every
/// frame, then <see cref="At"/>.</summary>
public class HandPath
{
    struct Key { public float t; public Vector3 p; public Quaternion q; public float grip; public bool stop; }
    readonly Key[] k = new Key[8]; int n;
    public void Clear() => n = 0;
    /// <summary><paramref name="stop"/>: the hand comes to rest there (it holds or works something); else it passes through.</summary>
    public void Add(float t, GunMath.Pose at, float grip, bool stop)
    {
        var q = at.q;
        if (n > 0 && Quaternion.Dot(q, k[n - 1].q) < 0) q = new Quaternion(-q.x, -q.y, -q.z, -q.w);
        k[n++] = new Key { t = t, p = at.p, q = q, grip = grip, stop = stop };
    }
    Vector3 V(int i) => k[i].stop || i == 0 || i == n - 1 ? Vector3.zero : (k[i + 1].p - k[i - 1].p) / (k[i + 1].t - k[i - 1].t);
    Vector4 W(int i) => k[i].stop || i == 0 || i == n - 1 ? Vector4.zero : (V4(k[i + 1].q) - V4(k[i - 1].q)) / (k[i + 1].t - k[i - 1].t);
    static Vector4 V4(Quaternion q) => new Vector4(q.x, q.y, q.z, q.w);

    /// <summary>Quintic Hermite between the keys (no acceleration at them): place, turn and grip at time t.</summary>
    public GunMath.Pose At(float t, out float grip)
    {
        if (t <= k[0].t || n == 1) { grip = k[0].grip; return new GunMath.Pose(k[0].p, k[0].q); }
        if (t >= k[n - 1].t) { grip = k[n - 1].grip; return new GunMath.Pose(k[n - 1].p, k[n - 1].q); }
        int i = 0; while (i < n - 2 && t >= k[i + 1].t) i++;
        float T = k[i + 1].t - k[i].t, s = (t - k[i].t) / T, s3 = s * s * s, s4 = s3 * s, s5 = s4 * s;
        float a = 10 * s3 - 15 * s4 + 6 * s5, b = (s - 6 * s3 + 8 * s4 - 3 * s5) * T, c = (-4 * s3 + 7 * s4 - 3 * s5) * T;
        grip = Mathf.Lerp(k[i].grip, k[i + 1].grip, a);
        Vector3 p = Vector3.LerpUnclamped(k[i].p, k[i + 1].p, a) + V(i) * b + V(i + 1) * c;
        Vector4 q = Vector4.LerpUnclamped(V4(k[i].q), V4(k[i + 1].q), a) + W(i) * b + W(i + 1) * c;
        q.Normalize();
        return new GunMath.Pose(p, new Quaternion(q.x, q.y, q.z, q.w));
    }
}

/// <summary>What a hand did last frame (in the body's frame), and the offset still dying out since its job changed.</summary>
public class HandTrack
{
    Vector3 p, v, x0, v0; Quaternion q = Quaternion.identity, r0 = Quaternion.identity; float grip, t = 1, T = 1, pending; bool has;
    int frame = -10;

    /// <summary>The hand is there now (body frame): it starts from it.</summary>
    public void StartFrom(Transform body, Vector3 wrist, Vector3 fingers, Vector3 thumb, float grip)
    {
        p = body.InverseTransformPoint(wrist); q = Quaternion.Inverse(body.rotation) * Quaternion.LookRotation(fingers, thumb);
        v = Vector3.zero; this.grip = grip; has = true; frame = Time.frameCount; t = T;
    }
    /// <summary>The same, where the body's hand (its bones) is now.</summary>
    public bool StartFrom(AstronautController body, bool right, float grip)
    {
        foreach (var b in body.HandBones(right))
        {
            body.HandFrame(right, out _, out var h);
            StartFrom(body.transform, b.position, h * Vector3.forward, h * Vector3.up, grip);
            return true;
        }
        return false;
    }
    public void Forget() { has = false; t = T; pending = 0; }
    /// <summary>The next target is another one: get there over <paramref name="time"/> seconds from where the hand is.</summary>
    public void Change(float time) => pending = time;

    public void Apply(Transform body, ref ActorItem.HandTarget h, float dt)
    {
        Vector3 np = body.InverseTransformPoint(h.position);
        Quaternion nq = Quaternion.Inverse(body.rotation) * Quaternion.LookRotation(h.fingers, h.thumb);
        if (!has || Time.frameCount - frame > 2) { p = np; q = nq; v = Vector3.zero; grip = h.grip; has = true; t = T; pending = 0; }
        else if (pending > 0)
        {
            T = pending; t = 0; pending = 0;
            x0 = p - np; v0 = Vector3.ClampMagnitude(v, 4f) * T; r0 = q * Quaternion.Inverse(nq);
        }
        Vector3 op = np; Quaternion oq = nq;
        if (t < T)
        {
            t = Mathf.Min(T, t + dt);
            float s = t / T, s3 = s * s * s, s4 = s3 * s, s5 = s4 * s;
            float a = 1 - 10 * s3 + 15 * s4 - 6 * s5, b = s - 6 * s3 + 8 * s4 - 3 * s5;
            op = np + x0 * a + v0 * b;
            oq = Quaternion.Slerp(Quaternion.identity, r0, a) * nq;
        }
        if (dt > 1e-5f && frame != Time.frameCount) v = (op - p) / dt;
        grip = Mathf.Lerp(grip, h.grip, 1f - Mathf.Exp(-dt / 0.03f));       // fingers close in ~0.1 s
        p = op; q = oq; frame = Time.frameCount;
        h.position = body.TransformPoint(op);
        Quaternion w = body.rotation * oq;
        h.fingers = w * Vector3.forward; h.thumb = w * Vector3.up; h.grip = grip;
    }
}

/// <summary>
/// What moves a held gun besides the pose it is in, as springs about the hold: a shot's recoil and the jolts of working it
/// (velocities added by <see cref="Jolt"/>), its lag behind a turning look, breathing and slow drift, and the view's own kick.
/// Gun frame: +z muzzle, +y up; angles in rad: pitch + = muzzle up, yaw + = right, roll + = top to the left.
/// </summary>
public class GunSprings
{
    public Spring3 pos, rot;       // m back/up/right; (pitch up, yaw, roll) rad
    Spring1 view;                  // deg up
    Spring3 lag;                   // yaw, pitch (deg), unused
    float breath, exert;
    public Vector3 Offset => pos.x;
    /// <summary>Deg the first-person view is kicked up now.</summary>
    public float ViewKick => view.x;
    /// <summary>m the gun is pushed back into the body.</summary>
    public float Push => Mathf.Max(0, -pos.x.z);
    public Vector2 Lag => new Vector2(lag.x.x, lag.x.y);

    /// <summary>A push: velocity (m/s, gun frame) and turn (rad/s: pitch up, yaw right, roll left).</summary>
    public void Jolt(Vector3 dv, Vector3 dw) { pos.v += dv; rot.v += dw; }
    /// <summary>Kick the view up to about <paramref name="deg"/> (0.55 of v / w at this damping).</summary>
    public void KickView(float deg) => view.v += deg * ViewW / 0.55f;
    const float ViewW = 15f;

    public void Step(AstronautController body, float dt, float w, float z, float wr, float zr, float lagGain, float lagW, float lagMax)
    {
        if (dt <= 0) return;
        pos.Step(Vector3.zero, w, z, dt); rot.Step(Vector3.zero, wr, zr, dt); view.Step(0, ViewW, 0.55f, dt);
        if (body == null) return;
        // the muzzle trails a turning look (an offset proportional to how fast it turns) and swings past a little as it stops
        Vector2 md = body.MouseDelta;
        Vector2 want = Vector2.ClampMagnitude(new Vector2(-md.x, md.y) / Mathf.Max(dt, 1e-3f) * lagGain, lagMax);
        lag.Step(want, lagW, 0.5f, dt);
        // breathing: ~14 a minute at rest, faster and deeper after running (a few s up, ~10 s down: estimates)
        float run = Mathf.Clamp01(new Vector2(body.Velocity.x, body.Velocity.z).magnitude / 3.2f - 0.4f);
        exert = Mathf.MoveTowards(exert, run > 0.1f ? 1f : 0f, dt / (run > 0.1f ? 6f : 12f));
        breath = Mathf.Repeat(breath + dt * Mathf.Lerp(0.23f, 0.55f, exert), 1f);
    }

    /// <summary>The chest's rise 0..1: in for 40 % of the breath, out over the rest.</summary>
    public float Breath => breath < 0.4f ? Mathf.SmoothStep(0, 1, breath / 0.4f) : Mathf.SmoothStep(1, 0, (breath - 0.4f) / 0.5f);
    public float Exertion => exert;

    /// <summary>Breathing and drift for an amount (1 = held free of the shoulder): m up, and deg (pitch up, yaw, roll).</summary>
    public void Sway(float amount, out Vector3 move, out Vector3 turn)
    {
        float t = Time.time, b = Breath - 0.4f, e = 1f + 1.6f * exert;
        float n(float speed, float seed) => Mathf.PerlinNoise(t * speed, seed) * 2f - 1f;
        move = new Vector3(0.0035f * n(0.21f, 1.7f), 0.0045f * b * e + 0.0025f * n(0.27f, 4.1f), 0.002f * b * e) * amount;
        turn = new Vector3(-0.55f * b * e + 0.7f * n(0.31f, 9.3f) + 0.12f * n(1.9f, 2.2f), 0.8f * n(0.24f, 6.6f) + 0.12f * n(2.1f, 7.7f), 0.7f * n(0.18f, 3.3f)) * amount;
    }

    public void Clear() { pos = rot = default; view = default; lag = default; }
}
