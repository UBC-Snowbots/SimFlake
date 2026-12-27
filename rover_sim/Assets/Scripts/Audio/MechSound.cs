using System;
using SimFlake.Audio;
using UnityEngine;
using static SimAudio;

/// <summary>
/// The sound of a prop with a mechanism (part Props): the mock lander's buttons, switches, knobs, valve, locks, drawer and latched panel, the cache's lid and lock, the
/// hose dragging. Watches the part the prop moves (its public angle or travel) after the prop's own step and turns it into <see cref="MechVoices"/>: running into a stop
/// = the energy it lost there, a contact or detent snapping = its spring's, turning and sliding = friction x speed. <see cref="Add"/> in the prop's Start; nothing in the
/// prop changes. While the part sleeps it only asks whether it does; the source is made at the first sound. A multiplayer client hears the host's.
/// </summary>
[DefaultExecutionOrder(200)]
public class MechSound : MonoBehaviour
{
    /// <summary>One moving part: position (deg or m), its stops, its inertia.</summary>
    sealed class Moving
    {
        public Rigidbody body; public Func<float> at; public float lo, hi, tol, unit;       // unit: rad or m per unit of at()
        public MechVoices.Kind kind; public Vector3 local; public float tc = 1e-4f;
        /// <summary>What it does besides hitting its stops: position before, now, speed (rad/s or m/s).</summary>
        public Action<Moving, float, float, float> also;
        public float x, v; bool known, rubbing; MechSource source; Transform on;
        public Moving(Transform on) { this.on = on; }
        public MechVoices Voices { get { if (source == null) { source = SoundSource.Create<MechSource>(on, on.TransformPoint(local), "Sound (" + kind + ")"); var q = on.position * 37f; source.Init(kind, Mathf.Abs((int)(q.x * 7 + q.y * 31 + q.z * 13))); } return source.voices; } }
        bool Linear => unit != Mathf.Deg2Rad;
        public float Inertia()
        {
            if (Linear) return body.mass;
            var ax = body.transform.forward; return PropJoints.AxisInertia(body, ax) + body.mass * Vector3.ProjectOnPlane(body.worldCenterOfMass - body.position, ax).sqrMagnitude;
        }
        public void Rub(float watts, float hz) { if (watts > 1e-4f) { Voices.Rub(watts, hz); rubbing = true; } else if (rubbing) { rubbing = false; Voices.Rub(0, hz); } }

        public void Step(float dt)
        {
            if (body == null) return;
            if (body.IsSleeping()) { if (rubbing || v != 0) { v = 0; x = at(); if (rubbing) { rubbing = false; Voices.Rub(0, 500); } also?.Invoke(this, x, x, 0); } return; }
            float now = at(); if (!known) { known = true; x = now; return; }
            float was = x, vNow = (now - was) * unit / dt;
            // ran into a stop: what it had, less what it bounced back with. (Slower than 5 mm/s or 3 deg/s: laid down, not knocked)
            bool end = v > 0 ? now > hi - tol : now < lo + tol;
            if (end && Mathf.Abs(v) > (Linear ? 0.005f : 0.05f) && Mathf.Abs(vNow) < 0.5f * Mathf.Abs(v))
                Voices.Knock(Mathf.Min(0.5f * Inertia() * (v * v - vNow * vNow), 2), tc);
            x = now; v = vNow;
            also?.Invoke(this, was, now, vNow);
        }
    }

    Moving[] parts = Array.Empty<Moving>(); FuelHose hose; MechSource drag; float dragLp;
    static readonly System.Random rnd = new System.Random(5);

    /// <summary>Give this prop its sounds. Does nothing without sound or on a multiplayer client.</summary>
    public static void Add(Component prop)
    {
        if (!Enabled || SimFlake.Net.NetSession.IsClient || prop.TryGetComponent(out MechSound _)) return;
        var m = prop.gameObject.AddComponent<MechSound>();
        switch (prop)
        {
            case PushButton b: m.parts = new[] { Button(b) }; break;
            case ToggleSwitch t: m.parts = t.Cover != null ? new[] { Toggle(t), Cover(t) } : new[] { Toggle(t) }; break;
            case RotaryControl r: m.parts = new[] { Rotary(r) }; break;
            case LanderDrawer d: m.parts = new[] { Drawer(d) }; break;
            case LatchedPanel p: m.parts = new[] { Door(p), Latch(p) }; break;
            case CacheContainer c: m.parts = new[] { Lid(c), Wing(c) }; break;
            case TubularLock l: m.Lock(l); break;
            case FuelHose h: m.hose = h; break;
        }
    }

    static bool Crossed(float a, float b, float at) => a < at != b < at;

    static Moving Button(PushButton b) => new Moving(b.transform)
    {
        body = b.Cap, at = () => b.TravelMm, unit = 0.001f, lo = 0, hi = b.travel, tol = 0.4f, kind = MechVoices.Kind.Button, tc = 2.5e-4f,
        // the contact block's own snap: 1.5 mJ, a small leaf spring (estimate)
        also = (m, was, now, v) => { if (now > was ? Crossed(was, now, b.actuation) : Crossed(was, now, b.reset)) m.Voices.Snap(1.5e-3f, 8e-5f, 0.0012f); },
    };

    static Moving Toggle(ToggleSwitch t) => new Moving(t.transform)
    {
        body = t.Lever, at = () => t.AngleDeg, unit = Mathf.Deg2Rad, lo = -999, hi = 999, kind = MechVoices.Kind.Toggle,
        // over the centre its spring throws the lever and the contact to the other side
        also = (m, was, now, v) => { if (Crossed(was, now, 0) && Mathf.Abs(v) > 0.5f) m.Voices.Snap(t.flipTorque * 2 * t.throwDeg * Mathf.Deg2Rad, 6e-5f, 0.0045f, 0.2f); },
    };

    // (tolerance: the spring that holds it open lets go at 1 deg before the stop, so an open cover sags and is flicked back ten times a second, half a degree short
    // of the stop: with 3 deg each flick was a knock)
    static Moving Cover(ToggleSwitch t) => new Moving(t.transform)
    { body = t.Cover, at = () => t.CoverDeg, unit = Mathf.Deg2Rad, lo = 0, hi = t.coverOpen, tol = 0.3f, kind = MechVoices.Kind.Cover, tc = 2.5e-4f, local = new Vector3(0, 0.02f, -0.01f) };

    static Moving Rotary(RotaryControl r)
    {
        bool valve = r.style == RotaryControl.Style.Lever || r.style == RotaryControl.Style.Handle;
        return new Moving(r.transform)
        {
            body = r.Part, at = () => r.Position, unit = Mathf.Deg2Rad, lo = 0, hi = r.rangeDeg, tol = 2, tc = valve ? 1.2e-4f : 2.5e-4f,
            kind = valve ? MechVoices.Kind.Valve : r.detentStep > 0 ? MechVoices.Kind.Selector : MechVoices.Kind.Knob,
            also = (m, was, now, v) =>
            {
                m.Rub(r.frictionTorque * Mathf.Abs(v), valve ? 520 : 1400);
                // halfway to the next detent it snaps into it: the roller falls half a step under the detent's torque
                if (r.detentStep > 0 && Mathf.Abs(v) > 0.1f && Mathf.RoundToInt(was / r.detentStep) != Mathf.RoundToInt(now / r.detentStep))
                    m.Voices.Snap(r.detentTorque * 0.5f * r.detentStep * Mathf.Deg2Rad, 1e-4f, 0.006f, 0.15f);
            },
        };
    }

    static Moving Drawer(LanderDrawer d)
    {
        bool rolling = false;
        return new Moving(d.transform)
        {
            body = d.Part, at = () => d.Open, unit = 1, lo = 0, hi = d.travel, tol = 0.004f, kind = MechVoices.Kind.Drawer, tc = 0.0012f, local = new Vector3(0, -0.05f, 0.1f),
            also = (m, was, now, v) =>
            {
                float s = Mathf.Abs(v), W = d.friction * s;
                m.Rub(W * 0.5f, 420);
                // ball slides: ~4 mm balls, a cage of 20 a side; each passes marks and joints in the race. Half of the loss (estimate)
                if (s > 0.01f) { m.Voices.Roll(Mathf.Clamp(s / 0.004f * 4, 30, 800), W * 0.5e-6f, 1900); rolling = true; } else if (rolling) { rolling = false; m.Voices.Roll(0, 0, 1900); }
                if (Crossed(was, now, d.holdInRange * 0.35f) && s > 0.01f) m.Voices.Snap(0.03f, 2e-4f, 0.008f, 0.35f);      // over the hold-in bump
            },
        };
    }

    static Moving Door(LatchedPanel p) => new Moving(p.transform)
    {
        body = p.Door, at = () => p.OpenDeg, unit = Mathf.Deg2Rad, lo = 0, hi = p.maxOpen, tol = 2, kind = MechVoices.Kind.Door, tc = 4e-4f, local = new Vector3(0, 0, -0.02f),
        also = (m, was, now, v) => m.Rub(p.hingeFriction * Mathf.Abs(v), 700),
    };

    static Moving Latch(LatchedPanel p) => new Moving(p.Lever.transform)
    {
        body = p.Lever, at = () => p.LatchDeg, unit = Mathf.Deg2Rad, lo = 0, hi = 120, tol = 3, kind = MechVoices.Kind.Latch, tc = 8e-5f,
        // past 60 degrees the hook leaves the keeper: the pull it held on the door, ~30 N over 2 mm, lets go (estimate)
        also = (m, was, now, v) => { if (Crossed(was, now, 60) && p.OpenDeg < 3) m.Voices.Snap(0.03f, 8e-5f, 0.007f); m.Rub(p.latchFriction * Mathf.Abs(v) * 0.5f, 1100); },
    };

    static Moving Lid(CacheContainer c) => new Moving(c.transform)
    {
        body = c.Lid, at = () => c.LidDeg, unit = Mathf.Deg2Rad, lo = 0, hi = 115, tol = 2.5f, kind = MechVoices.Kind.Lid, tc = 3.5e-4f, local = new Vector3(0, CacheContainer.H, 0),
        also = (m, was, now, v) => m.Rub(c.lidFriction * Mathf.Abs(v) * 0.5f, 800),
    };

    static Moving Wing(CacheContainer c) => new Moving(c.Wing.transform)
    {
        body = c.Wing, at = () => c.LockDeg, unit = Mathf.Deg2Rad, lo = 0, hi = 90, tol = 4, kind = MechVoices.Kind.Wing, tc = 1.5e-4f,
        also = (m, was, now, v) =>
        {
            m.Rub(c.lockFriction * Mathf.Abs(v), 900);
            if (Crossed(was, now, 60) && Mathf.Abs(v) > 0.1f) m.Voices.Knock(0.01f, 1.5e-4f);      // the cam takes the lid's edge
        },
    };

    // ---- the tubular lock: its moving part comes and goes (the key) ----
    TubularLock lk; Moving turn; TubularKey keyWas; float depthWas; const int Pins = 7;
    void Lock(TubularLock l) { lk = l; turn = new Moving(l.transform) { at = () => l.AngleDeg, unit = Mathf.Deg2Rad, lo = 0, hi = l.turnAngle, tol = 3, kind = MechVoices.Kind.Lock, tc = 6e-5f }; }

    void StepLock(float dt)
    {
        var k = lk.Key;
        if (k != keyWas)
        {
            // the barrel finds the keyway, or leaves it: brass on brass, a gram or two of play
            turn.Voices.Knock(k != null ? 6e-4f : 2e-4f, 5e-5f);
            keyWas = k; turn.body = k != null ? k.Body : null; depthWas = lk.DepthMm; turn.Rub(0, 1300);
            return;
        }
        if (k == null) return;
        float d = lk.DepthMm, from = lk.fullDepth - lk.pinStroke;
        if (!k.Body.IsSleeping())
        {
            // seven pins, each caught by the barrel's end a little later than the last, each clicking down (or back up): 0.7 N over 2.5 mm between them, plus the key's own push
            if (Mathf.Abs(d - depthWas) > 0.02f)
                for (int i = 0; i < Pins; i++) if (Crossed(depthWas, d, from + (0.1f + 0.75f * i / Pins) * lk.pinStroke)) turn.Voices.Knock(2.5e-4f, 4e-5f, (float)rnd.NextDouble() * dt);
            if (depthWas < lk.fullDepth - 0.15f && d >= lk.fullDepth - 0.15f) { float v = (d - depthWas) * 0.001f / dt; turn.Voices.Knock(Mathf.Clamp(0.5f * (k.Mass + 0.05f) * v * v, 5e-4f, 0.01f), 6e-5f); }
            depthWas = d;
        }
        turn.also = turn.also ?? ((m, was, now, v) => m.Rub(lk.frictionTorque * Mathf.Abs(v), 1300));
        turn.Step(dt);
    }

    // ---- the hose: a woven band dragged over the ground ----
    void StepHose(float dt)
    {
        float w = 0; Vector3 at = Vector3.zero;
        for (int i = 0; i < hose.Links.Count; i++)
        {
            var b = hose.Links[i]; if (b == null || b.IsSleeping()) continue;
            var v = b.velocity; float s = Mathf.Sqrt(v.x * v.x + v.z * v.z);
            if (s < 0.01f || Mathf.Abs(v.y) > 0.5f * s + 0.02f) continue;       // hanging or swinging, not lying
            float p = 0.4f * b.mass * 9.81f * s; w += p; at += b.position * p;
        }
        dragLp += (w - dragLp) * Mathf.Clamp01(dt / 0.03f);
        if (dragLp < 2e-3f) { if (drag != null && dragLp > 0) drag.Hush(0, 0); dragLp = 0; return; }
        if (drag == null) drag = SoundSource.Create<MechSource>(hose.transform, at / Mathf.Max(w, 1e-6f), "Sound (hose)");
        if (w > 0) drag.transform.position = Vector3.Lerp(drag.transform.position, at / w, 0.1f);
        drag.Hush(dragLp * 1.5e-6f, 1300);
    }

    void FixedUpdate()
    {
        if (SimFlake.Net.NetSession.IsClient) return;      // (joined after the scene was loaded)
        float dt = Time.fixedDeltaTime;
        for (int i = 0; i < parts.Length; i++) parts[i].Step(dt);
        if (lk != null) StepLock(dt); else if (hose != null) StepHose(dt);
    }
}

/// <summary>Where a <see cref="MechSound"/>'s voices are heard from.</summary>
public class MechSource : SoundSource
{
    public MechVoices voices; Noise hush;
    public void Init(MechVoices.Kind k, int seed) => voices = new MechVoices(synth, (int)Part.Props, k, seed & 1023);
    public void Hush(float watts, float hz) { if (hush == null) { hush = synth.AddNoise((int)Part.Props, 1300, 0.45f, 2600); hush.Swell(0.4f, 6); } hush.Set(hz > 0 ? hz : 1300, watts, 0.45f, 2600); }
}
