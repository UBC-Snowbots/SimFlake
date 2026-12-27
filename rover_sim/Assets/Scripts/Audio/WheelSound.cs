using System.Collections.Generic;
using SimFlake.Audio;
using UnityEngine;
using static SimAudio;

/// <summary>
/// The sound of one driven wheel, at its hub: reads its <see cref="DriveWheel"/> every physics step and hands the numbers to
/// <see cref="WheelVoices"/> (motor, chopper, gearhead, tyre, scrub, impacts: the recipes are there, without Unity, so tools/audio/rig can replay a
/// recorded drive). What this class works out is the physics side, every item of it measured (claude/sound-model.md):
///   - power lost rolling and sliding: on soil from the soil model's energy balance, on colliders from rolling resistance and friction;
///   - impacts: the hub's velocity changing by more than 6 g over 10 ms (step to step the contacts buzz at 100 Hz with 4-15 g, load jumps are
///     +-50 % from step to step: neither is a hit);
///   - backlash knocks: the torque really reversed (20 % of peak, held 30 ms, while turning).
/// The rover appears a few cm above the ground: until it has settled the ground makes no sound.
/// <c>--audio-wheel-trace file</c> writes every wheel's numbers every step (input of tools/audio/rig/RoverRig.cs).
/// </summary>
public class WheelSound : SoundSource
{
    WheelVoices voices;
    StructureSound frame;
    readonly GroundData[] cache = new GroundData[1]; GroundSpec cachedFor; bool cached;
    readonly Vector3[] hubHist = new Vector3[5];
    int hubCount, index;
    float torqueLp, torqueSign, reverseT, lastKnock = -1, impactQuiet, groundLoss, sideLoss, lastGrounded = -1, born = -1, standing, wake;

    /// <summary>Events so far (recorder log).</summary>
    public int Knocks, Impacts;
    /// <summary>Last step: power the ground absorbs (W), rolling resistance (N), slip loss (W). Diagnostics.</summary>
    public float GroundLossW, RollingResistanceN, SlipLossW;
    /// <summary>Last step's watts of sound per part, for the menu / recorder log.</summary>
    public readonly float[] SoundWatts = new float[PartCount];
    /// <summary>0 while the rover settles after it appeared, then 1.</summary>
    public float Awake01 => wake;

    static int made;

    public void Init(DriveWheel w)
    {
        index = made++;
        bool has = w.motor != null;
        voices = new WheelVoices(synth, has, has ? Data(w.motor) : default, Data(w), index + 1);
    }

    internal void Mount(StructureSound s) => frame = s;

    static MotorData Data(DriveMotorSpec m)
    {
        float N = Mathf.Max(m.gearRatio, 1f); int S = m.gearStages > 0 ? m.gearStages : GearStages(N); int ring = m.ringTeeth;
        var stages = new float[Mathf.Clamp(S, 1, 5)];
        if (ring > 0 && m.stageSunTeeth != null && m.stageSunTeeth.Length > 0)
        {
            stages = new float[m.stageSunTeeth.Length];
            for (int i = 0; i < stages.Length; i++) stages[i] = 1f + ring / (float)Mathf.Max(m.stageSunTeeth[i], 6);
        }
        else
        {
            float each = Mathf.Pow(N, 1f / stages.Length); for (int i = 0; i < stages.Length; i++) stages[i] = each;
            ring = Mathf.RoundToInt(Mathf.Max(m.sunTeeth, 6) * (each - 1));
        }
        return new MotorData
        {
            brushless = m.brushless, fastDecay = m.fastDecay, coastAtZero = m.coastAtZero, polePairs = m.polePairs, segments = m.commutatorSegments, supplyV = m.supplyVoltage,
            ohm = m.terminalResistance, kt = m.torqueConstant, noLoadA = m.noLoadCurrent, mH = m.terminalInductance, pwmHz = m.pwmFrequency, ratio = N, efficiency = m.gearEfficiency,
            backlashDeg = m.backlashDeg, peakTorque = m.PeakWheelTorque, emNoise = m.electromagneticNoise, mechNoise = m.mechanicalNoise, gearNoise = m.gearNoise,
            ringTeeth = Mathf.Max(ring, 12), planets = Mathf.Max(m.planets, 1), stages = stages,
        };
    }

    static WheelData Data(DriveWheel w)
    {
        var s = w.wheel; var t = s != null ? s.tread : null; float r = Mathf.Max(w.Radius, 0.02f);
        return new WheelData
        {
            radius = r, width = s != null && s.width > 0 ? s.width : t != null && t.width > 0 ? t.width : r * 0.7f, mass = w.Body.mass, shoreA = s != null && s.shoreA > 0 ? s.shoreA : 50,
            rubber = s != null ? s.rubberThickness : 0.008f, lugHeight = t != null && t.lugCount > 0 ? t.lugHeight : 0, lugs = t != null ? t.lugCount : 0,
        };
    }

    GroundData Data(GroundSpec g)
    {
        if (cached && g == cachedFor) return cache[0];
        cached = true; cachedFor = g;
        cache[0] = g == null ? new GroundData { grain = 0.004f, rollNoise = 5e-6f, slipNoise = 2.5e-6f, grip = 0.6f }
            : new GroundData { grain = g.grainSize, clod = g.clodSize, rollNoise = g.rollingNoise, slipNoise = g.slipNoise, deformable = g.deformable, grip = g.deformable ? Mathf.Min(g.TanPhi, g.rubberFriction) : g.rubberFriction };
        return cache[0];
    }

    public void Step(DriveWheel w, float dt)
    {
        if (dt <= 0 || voices == null) return;
        var s = new WheelState { speed = w.Speed, torque = w.OutputTorque, current = w.MotorCurrent, volts = w.MotorVoltage };
        // open-loop firmware (mini rover) stops switching at a zero command; the sim's speed loop still holds the wheel, but no current is heard
        s.coasting = w.motor != null && w.motor.coastAtZero && Mathf.Abs(w.TargetSpeed) < 1e-3f;
        Contact(w, dt, ref s);
        Settle(s.grounded, dt);
        s.rollW *= wake; s.slipW *= wake;
        Trace(w, s);
        voices.Step(s, dt);
        System.Array.Clear(SoundWatts, 0, SoundWatts.Length); voices.Watts.CopyTo(SoundWatts, 0);
        Knock(w, s, dt);
    }

    // The rover is put down from a few cm up when the scene starts (six wheels at once): not part of anybody's drive.
    void Settle(bool grounded, float dt)
    {
        if (wake >= 1) return;
        if (born < 0) born = Time.fixedTime;
        standing = grounded ? standing + dt : 0;
        if (standing > 0.35f || Time.fixedTime - born > 3f) wake = Mathf.Min(1, wake + dt / 0.3f);
    }

    // The teeth cross the gap only if the reversed torque is real: over 20 % of peak and held for 30 ms, on the torque smoothed over ~40 ms
    // (the gear train's own give; the six P loops trade torque from step to step), and only while the drive turns.
    void Knock(DriveWheel w, in WheelState s, float dt)
    {
        if (w.motor == null) return;
        torqueLp += (s.torque - torqueLp) * Mathf.Clamp01(dt / 0.04f);
        float limit = 0.2f * Mathf.Max(w.motor.PeakWheelTorque, 0.1f);
        bool moving = Mathf.Abs(s.speed) > 0.3f || Mathf.Abs(w.SetpointSpeed) > 0.3f;
        int side = torqueLp > limit ? 1 : torqueLp < -limit ? -1 : 0;
        if (side == 0 || side == torqueSign) { reverseT = 0; return; }
        if ((reverseT += dt) < 0.03f) return;
        if (torqueSign != 0 && moving && Time.fixedTime - lastKnock > 0.25f) { lastKnock = Time.fixedTime; Knocks++; voices.Knock(torqueLp); TraceEvent("K", torqueLp, 0); }
        torqueSign = side; reverseT = 0;
    }

    void Contact(DriveWheel w, float dt, ref WheelState s)
    {
        var c = w.Contact; bool soil = w.Soil.grounded; var g = soil ? w.Soil.ground : c.groundSpec;
        float load = Mathf.Max(0, Finite(soil ? w.Soil.load : c.grounded ? c.normalForce : 0)), r = Mathf.Max(w.Radius, 0.02f);
        Hub(w, dt, soil && g != null && g.deformable);

        // rigid contacts hop for a step or two: the tyre keeps touching through gaps under 60 ms
        if (load >= 0.5f) lastGrounded = Time.fixedTime;
        s.grounded = load >= 0.5f || Time.fixedTime - lastGrounded < 0.06f;
        if (!s.grounded) { groundLoss = sideLoss = 0; return; }

        s.load = load; s.ground = Data(g); s.sink = soil ? w.Soil.sinkage : 0; s.patch = soil ? w.Soil.patchLength : 0;
        s.v = c.longitudinalVelocity; s.slip = c.surfaceSpeed - c.longitudinalVelocity; s.side = Mathf.Abs(c.lateralVelocity);
        if (load < 0.5f) return;                       // in the gap: nothing lost, the voices glide over it
        if (soil)
        {
            // The ground absorbs D = -(F.v + T.w): the whole soil force (its backward tilt IS the rolling resistance: no projection), the hub's
            // velocity over 4 steps (the contact's 100 Hz buzz cancels), axle torque x spin, smoothed over 50 ms. With the net traction F = H - R
            // along the tread, slip speed vs and hub speed v: D = H vs + R v + side scrub, which gives R and so the split.
            Vector3 n = w.Soil.normal.sqrMagnitude > 0.5f ? w.Soil.normal : Vector3.up, axis = w.AxisWorld, F = w.Soil.force, side = Vector3.Cross(n, c.forward).normalized;
            Vector3 vh = hubCount >= 5 ? (hubHist[(hubCount - 1) % 5] - hubHist[(hubCount - 5) % 5]) / (4 * dt) : Vector3.zero;
            float k = Mathf.Clamp01(dt / 0.05f);
            groundLoss += (Finite(-(Vector3.Dot(F, vh) + Vector3.Dot(w.Soil.torque, axis) * Vector3.Dot(w.Body.angularVelocity, axis))) - groundLoss) * k;
            sideLoss += (Finite(-Vector3.Dot(F, side) * Vector3.Dot(vh, side)) - sideLoss) * k;
            float scrub = Mathf.Max(0, sideLoss), D = Mathf.Max(0, groundLoss - scrub), v = Mathf.Abs(s.v), tread = v + Mathf.Sign(s.v) * s.slip;
            float R = tread > 0.01f ? Mathf.Max(0, (D - w.Soil.traction * s.slip) / tread) : 0;
            s.rollW = Mathf.Min(R * v, D); s.slipW = D - s.rollW + scrub;
            GroundLossW = D; RollingResistanceN = R;
        }
        else
        {
            float mu = g != null && g.material != null ? g.material.dynamicFriction : c.ground != null && c.ground.sharedMaterial != null ? c.ground.sharedMaterial.dynamicFriction : 0.6f;
            s.rollW = w.RollingResistanceTorque * Mathf.Abs(s.speed);
            s.slipW = Mathf.Abs(s.torque) / r * Mathf.Abs(s.slip) + mu * load * s.side;
            GroundLossW = s.rollW + s.slipW; RollingResistanceN = w.RollingResistanceTorque / r;
        }
        s.rollW = Finite(s.rollW); s.slipW = SlipLossW = Finite(s.slipW);
    }

    // hub velocity change over two 2-step windows (10 ms, about what a tyre smooths), above 6 g, free fall not counted
    void Hub(DriveWheel w, float dt, bool soft)
    {
        Vector3 hub = w.HubWorld;
        // put somewhere else (FIX CHASSIS, a reset): over 7 m/s gained within one step, more than any fall under 2.5 m. Silent until it has settled again
        if (hubCount > 0)
        {
            Vector3 last = hubHist[(hubCount - 1) % 5], before = hubCount > 1 ? hubHist[(hubCount - 2) % 5] : last;
            if ((hub - 2 * last + before).sqrMagnitude > 49f * dt * dt) { hubCount = 0; wake = standing = 0; born = Time.fixedTime; }
        }
        hubHist[hubCount % 5] = hub; hubCount++;
        if (hubCount < 5 || Time.fixedTime <= impactQuiet || wake <= 0) return;
        Vector3 h0 = hubHist[(hubCount - 5) % 5], h2 = hubHist[(hubCount - 3) % 5], h4 = hubHist[(hubCount - 1) % 5];
        float dv = ((h4 - 2 * h2 + h0) / (2 * dt) - Physics.gravity * (2 * dt)).magnitude;
        if (dv < 6f * 9.81f * 2 * dt) return;
        impactQuiet = Time.fixedTime + 3 * dt;         // the same hit, seen in the next windows
        Impacts++; TraceEvent("I", dv, soft ? 1 : 0);
        float e = voices.Impact(dv, soft);
        if (frame != null) frame.WheelHit(e, soft ? 0.009f : 0.0055f, dv, w.Body.mass);
    }

    // ---------------------------------------------------------------- trace for the rig

    static System.IO.StreamWriter trace; static bool traceAsked;
    internal static System.IO.StreamWriter Tracer
    {
        get
        {
            if (traceAsked) return trace;
            traceAsked = true; var a = System.Environment.GetCommandLineArgs(); int i = System.Array.IndexOf(a, "--audio-wheel-trace");
            if (i >= 0 && i + 1 < a.Length) { trace = new System.IO.StreamWriter(a[i + 1]); Application.quitting += () => { trace?.Dispose(); trace = null; }; }
            return trace;
        }
    }
    static string N(float v) => v.ToString("0.#####", System.Globalization.CultureInfo.InvariantCulture);
    bool told;
    void Trace(DriveWheel w, in WheelState s)
    {
        var t = Tracer; if (t == null) return;
        if (!told)
        {
            told = true; var d = Data(w);
            t.WriteLine($"M {index} {(w.motor != null ? w.motor.name : "-")} {N(d.radius)} {N(d.width)} {N(d.mass)} {N(d.shoreA)} {N(d.rubber)} {N(d.lugHeight)} {d.lugs}");
        }
        var p = w.HubWorld; var g = s.ground;
        t.WriteLine($"W {index} {N(Time.fixedTime)} {N(p.x)} {N(p.y)} {N(p.z)} {N(s.speed)} {N(s.torque)} {N(s.current)} {N(s.volts)} {(s.coasting ? 1 : 0)} {(s.grounded ? 1 : 0)} {N(s.v)} {N(s.slip)} {N(s.side)} {N(s.load)} {N(s.rollW)} {N(s.slipW)} " +
                    $"{N(s.sink)} {N(s.patch)} {N(g.grain)} {N(g.clod)} {N(g.rollNoise * 1e6f)} {N(g.slipNoise * 1e6f)} {N(g.grip)} {(g.deformable ? 1 : 0)}");
    }
    void TraceEvent(string what, float a, float b) => Tracer?.WriteLine($"{what} {index} {N(Time.fixedTime)} {N(a)} {N(b)}");

    // ---------------------------------------------------------------- for the other sounds (feet, gripper)

    public static float Blur(float rate) => GrainPitch.Blur(rate);
    public static float GrainHz(float d) => GrainPitch.GrainHz(d);
    public static float RubberClickHz(float d, float shoreA, float vn) => GrainPitch.RubberClickHz(d, shoreA, vn);
    /// <summary>Old engine (<see cref="ProcSynth"/>) grain click: one cycle, three spread modes.</summary>
    public static void SetGrainModes(ProcSynth.Ring ring, float f)
    {
        float tau = 1.2f / f;
        ring.freq[0] = f; ring.decay[0] = tau; ring.freq[1] = f * 1.9f; ring.decay[1] = tau / 1.9f; ring.freq[2] = f * 0.52f; ring.decay[2] = tau / 0.52f;
    }
}
