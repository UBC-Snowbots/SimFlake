using UnityEngine;
using static SimAudio;

/// <summary>
/// The sound of one driven wheel, worked out every physics step from its <see cref="DriveWheel"/> (motor, gearhead,
/// contact, soil). Sits at the hub. Every level is sound power = acoustic efficiency x a power the physics already has:
///
/// Motor (<see cref="DriveMotorSpec"/> Acoustics):
///   - magnetic whine, power = electromagneticNoise x I² R. Brushless six-step commutation pulls on the stator at
///     6 and 12 x the electrical frequency (pole pairs x shaft speed); a brushed motor's torque ripples at
///     2 x commutator segments per revolution;
///   - PWM whine at the switching frequency (and 2x, 3x) when it is audible: current ripple of the winding's L/R
///     under the duty cycle (loudest at half throttle), power = electromagneticNoise x R x ripple x (ripple + 2 I);
///   - bearings (brushless) or brushes (hiss + a tick per commutator segment edge), power = mechanicalNoise x the motor's
///     friction loss (no-load current x kt x speed).
/// Gearhead: mesh whine per planetary stage (sun teeth x relative speed, harmonics, planet-pass sidebands),
///   power = gearNoise x (load loss from the efficiency + no-load churning); a knock when the torque reverses across the
///   backlash (energy = torque x backlash angle).
/// Tyre on the ground (<see cref="GroundSpec"/> Acoustics), power = rollingNoise x rolling loss (PhysX: rolling-resistance
///   torque x speed; soil: the power the ground absorbs from the soil model's force and torque, minus the slip part). Grains of the ground's size click as
///   random hits at the rate the tread crosses them; sand hisses; on solid ground lugs slap at lugs x wheel speed.
///   A grain pressed by the tread is a Hertz contact with soft rubber: the force pulse lasts ~1 ms for a 3 mm grain (longer
///   for bigger ones, <see cref="RubberClickHz"/>), so the clicks are dull, not ticks. Only on coarse ground (gravel, talus) do
///   stones also knock each other (hard contact, the stone's own ring, <see cref="GrainHz"/>).
/// Slip: power = slipNoise x friction power (traction x slip speed + side friction x side speed). On solid ground part
///   of it is stick-slip squeal (at slide speeds that cause it), the rest scrub; on soil it shears grains.
/// Impacts: the hub decelerating faster than ~6 g over 10 ms (landing, a stone, a rock edge); energy ½ m_wheel Δv²,
///   a fraction of it rings the tyre/hub/rim.
/// </summary>
public class WheelSound : SoundEmitter
{
    /// <summary>Fraction of a wheel impact's energy that becomes sound: hard ground / soil (the soil absorbs it).</summary>
    public const float ImpactEfficiencyHard = 3e-4f, ImpactEfficiencySoil = 5e-5f;
    /// <summary>Fraction of a backlash knock's energy (torque x backlash angle) that becomes sound.</summary>
    public const float GearKnockEfficiency = 1e-4f;
    const int MaxStages = 5;

    ProcSynth.Tone[] em = new ProcSynth.Tone[4], pwm = new ProcSynth.Tone[3], gear = new ProcSynth.Tone[6 * MaxStages], squeal = new ProcSynth.Tone[2];
    ProcSynth.Tone shaft;
    ProcSynth.Band bearing, brushHiss, gearHiss, rollHiss, scrub;
    ProcSynth.Ring brushTicks, backlash, lugs, grains, stones, slipGrains, thump;

    DriveWheel wheel;
    float torqueSign, torqueLp, lastKnock = -1, impactQuiet, groundLoss, sideLoss, lastGrounded = -1, grainSizeSet = -1, squealHz, tyreShore = 50, clickHzSet = -1, slipClickHzSet = -1, moveLp, spinLp, reverseT;
    readonly Vector3[] hubHist = new Vector3[5];
    int hubCount;
    /// <summary>Events so far (recorder log).</summary>
    public int Knocks, Impacts;
    /// <summary>Last step: power the ground absorbs (W), rolling resistance (N), slip loss (W). Diagnostics.</summary>
    public float GroundLossW, RollingResistanceN, SlipLossW;
    bool rigidSet;

    /// <summary>Last step's numbers, for the menu / recorder log (W of sound per part).</summary>
    public readonly float[] SoundWatts = new float[PartCount];

    public void Init(DriveWheel w)
    {
        wheel = w;
        int m = (int)Part.Motors, g = (int)Part.Gearboxes, t = (int)Part.Tyres, s = (int)Part.Slip, im = (int)Part.Impacts;
        for (int i = 0; i < em.Length; i++) em[i] = synth.AddTone(m);
        for (int i = 0; i < pwm.Length; i++) { pwm[i] = synth.AddTone(m); pwm[i].jitter = 0.0005f; pwm[i].flutter = 0.02f; }
        shaft = synth.AddTone(m); shaft.flutter = 0.15f;
        bearing = synth.AddBand(m, 2500, 0.8f); bearing.modDepth = 0.2f; bearing.modRate = 8;
        brushHiss = synth.AddBand(m, 4500, 0.6f); brushHiss.modDepth = 0.3f; brushHiss.modRate = 15;
        brushTicks = synth.AddRing(m, 3800, 0.0004f, 1, 7200, 0.0002f, 0.5f);
        brushTicks.pulseJitter = 0.3f;
        for (int i = 0; i < gear.Length; i++) { gear[i] = synth.AddTone(g); gear[i].jitter = 0.003f; gear[i].flutter = 0.12f; }
        gearHiss = synth.AddBand(g, 800, 3f); gearHiss.modDepth = 0.3f;
        // teeth meeting across the gap ring the gear and housing: a dull clunk (steel gears in a grease-filled housing)
        backlash = synth.AddRing(g, 900, 0.01f, 1, 2100, 0.004f, 0.4f, 380, 0.02f, 0.6f);
        rollHiss = synth.AddBand(t, 1200, 0.7f); rollHiss.modDepth = 0.15f; rollHiss.modRate = 10;
        lugs = synth.AddRing(t, 550, 0.006f, 1, 1500, 0.003f, 0.5f);
        grains = synth.AddRing(t, 3000, 0.004f, 1, 5500, 0.0025f, 0.6f, 1650, 0.006f, 0.4f);
        stones = synth.AddRing(t, 3000, 0.004f, 1, 5500, 0.0025f, 0.6f, 1650, 0.006f, 0.4f);
        for (int i = 0; i < squeal.Length; i++) { squeal[i] = synth.AddTone(s); squeal[i].jitter = 0.02f; squeal[i].flutter = 0.6f; }
        scrub = synth.AddBand(s, 1800, 1f); scrub.modDepth = 0.2f; scrub.modRate = 15;
        slipGrains = synth.AddRing(s, 3000, 0.004f, 1, 5500, 0.0025f, 0.6f, 1650, 0.006f, 0.4f);
        // smaller wheels ring higher; no two wheels ring at quite the same pitch (else six landing together add up in phase)
        float k = Mathf.Sqrt(0.1f / Mathf.Max(w.Radius, 0.03f)) * (0.92f + 0.16f * Hash(w, 1));
        thump = synth.AddRing(im, 90 * k, 0.05f, 1, 380 * k, 0.025f, 0.5f, 1250 * k, 0.01f, 0.3f);
        // stick-slip squeal pitch: tread block resonance, harder rubber higher; a little different per wheel
        float shore = w.wheel != null && w.wheel.shoreA > 0 ? w.wheel.shoreA : 50;
        tyreShore = shore;
        squealHz = 1100f * Mathf.Sqrt(shore / 40f) * (0.9f + 0.2f * Hash(w, 2));
        float kb = 0.94f + 0.12f * Hash(w, 3);
        for (int i = 0; i < backlash.freq.Length; i++) backlash.freq[i] *= kb;
    }

    public void Step(DriveWheel w, float dt)
    {
        if (dt <= 0) return;
        System.Array.Clear(SoundWatts, 0, SoundWatts.Length);
        float wW = Mathf.Abs(w.Speed), r = Mathf.Max(w.Radius, 0.02f);
        Motor(w, wW);
        Ground(w, wW, r, dt);
    }

    void Motor(DriveWheel w, float wW)
    {
        var m = w.motor;
        if (m == null) { foreach (var t in em) t.amp = 0; foreach (var t in pwm) t.amp = 0; foreach (var t in gear) t.amp = 0; shaft.amp = 0; bearing.rms = brushHiss.rms = gearHiss.rms = 0; brushTicks.pulseAmp = 0; return; }
        float N = Mathf.Max(m.gearRatio, 1f), wM = wW * N, fM = wM / (2 * Mathf.PI);
        float I = Mathf.Abs(w.MotorCurrent), R = Mathf.Max(m.terminalResistance, 1e-4f);
        // open-loop firmware (mini rover) stops switching at a zero command: no current, no PWM, even though the sim's
        // speed loop still holds the wheel
        bool coasting = m.coastAtZero && Mathf.Abs(w.TargetSpeed) < 1e-3f;
        if (coasting) I = 0;

        // magnetic whine from the current
        float Wem = Finite(m.electromagneticNoise * I * I * R);
        if (m.brushless)
        {
            float fe = Mathf.Max(m.polePairs, 1) * fM;
            Set(em[0], 6 * fe, Wem * 0.55f); Set(em[1], 12 * fe, Wem * 0.25f); Set(em[2], fe, Wem * 0.1f); Set(em[3], 2 * fe, Wem * 0.1f);
        }
        else
        {
            float fc = 2 * Mathf.Max(m.commutatorSegments, 1) * fM;
            Set(em[0], fc, Wem * 0.6f); Set(em[1], 2 * fc, Wem * 0.25f); Set(em[2], fM, Wem * 0.1f); Set(em[3], 2 * fM, Wem * 0.05f);
        }

        // PWM: current ripple of the winding (R, L) under a square wave of duty D
        float Wpwm = 0;
        float f = m.pwmFrequency, Vs = Mathf.Max(m.supplyVoltage, 1e-3f), D = Mathf.Clamp01(Mathf.Abs(w.MotorVoltage) / Vs);
        if (!coasting && f > 20 && f < 20000 && D > 0 && D < 1 && m.terminalInductance > 0)
        {
            float tau = m.terminalInductance * 1e-3f / R, T = 1f / f;
            // slow decay: the winding sees +V for D, 0 for the rest. Fast decay: +V and -V, so twice the swing and a duty of
            // (1 + V/Vs) / 2 for the same mean voltage; the diodes stop the current at zero, so the ripple can't exceed 2 x the mean
            float swing = m.fastDecay ? 2 * Vs : Vs, Dd = m.fastDecay ? 0.5f * (1 + D) : D;
            float ripplePP = swing / R * (1 - Mathf.Exp(-Dd * T / tau)) * (1 - Mathf.Exp(-(1 - Dd) * T / tau)) / Mathf.Max(1 - Mathf.Exp(-T / tau), 1e-6f);
            if (m.fastDecay) ripplePP = Mathf.Min(ripplePP, 2 * I);
            float rms = ripplePP / (2 * Mathf.Sqrt(3));
            Wpwm = Finite(m.electromagneticNoise * R * rms * (rms + 2 * I));
        }
        Set(pwm[0], f, Wpwm * 0.6f); Set(pwm[1], 2 * f, Wpwm * 0.3f); Set(pwm[2], 3 * f, Wpwm * 0.1f);

        // bearings / brushes from the motor's own friction loss
        float Pf = m.torqueConstant * m.noLoadCurrent * wM;
        // parked, the solver jitters the wheel by fractions of a degree: no real commutator crossing, no ticks
        spinLp += (wW - spinLp) * Mathf.Clamp01(Time.fixedDeltaTime / 0.05f);
        bool spinning = spinLp > 0.1f;
        float Wm = Finite(m.mechanicalNoise * Pf);
        if (m.brushless)
        {
            Set(bearing, 2500, Wm * 0.8f); Set(shaft, fM, Wm * 0.2f);
            brushHiss.rms = 0; brushTicks.pulseAmp = 0;
        }
        else
        {
            bearing.rms = 0;
            Set(brushHiss, 4500, Wm * 0.45f);
            Pulse(brushTicks, 2 * Mathf.Max(m.commutatorSegments, 1) * fM, spinning ? Wm * 0.45f : 0);
            Set(shaft, fM, Wm * 0.1f);
        }

        // gearhead: load loss + no-load churning (taken as half the motor's own friction)
        float Pout = Mathf.Abs(w.OutputTorque) * wW;
        float Pg = Pout * (1f / Mathf.Max(m.gearEfficiency, 0.05f) - 1f) + 0.5f * Pf;
        float Wg = Finite(m.gearNoise * Pg);
        int S = m.gearStages > 0 ? Mathf.Min(m.gearStages, MaxStages) : GearStages(N);
        GearTones(gear, wM, N, S, Mathf.Max(m.sunTeeth, 6), Mathf.Max(m.planets, 1), Wg * 0.9f);
        float iS = Mathf.Pow(N, 1f / S);
        Set(gearHiss, Mathf.Max(m.sunTeeth, 6) * wM * (1 - 1 / iS) / (2 * Mathf.PI), Wg * 0.1f);

        // backlash: the torque changed direction: the teeth cross the gap and knock. On the torque smoothed over ~40 ms
        // (the gear train's own compliance; PhysX's speed loop dithers step to step), with 10 % hysteresis.
        torqueLp += (w.OutputTorque - torqueLp) * Mathf.Clamp01(Time.fixedDeltaTime / 0.04f);
        // The teeth only cross the gap if the reversed torque is real: over 20 % of peak and held for 30 ms (time to take
        // up the backlash). Brief reversals are the sim's six P loops trading torque, which knocked ~10 times a second.
        float Tq = torqueLp, thr = 0.2f * Mathf.Max(m.PeakWheelTorque, 0.1f);
        // only while the drive turns: holding still, PhysX's speed loop dithers the torque sign, real gears stay put
        bool moving = wW > 0.3f || Mathf.Abs(w.SetpointSpeed) > 0.3f;
        int side = Tq > thr ? 1 : Tq < -thr ? -1 : 0;
        if (side != 0 && side != torqueSign) { reverseT += Time.fixedDeltaTime; if (reverseT >= 0.03f) { if (torqueSign != 0 && moving) Knock(Tq, m); torqueSign = side; reverseT = 0; } }
        else reverseT = 0;

        SoundWatts[(int)Part.Motors] = Wem + Wpwm + Wm;
        SoundWatts[(int)Part.Gearboxes] = Wg;
    }

    void Knock(float torque, DriveMotorSpec m)
    {
        if (Time.fixedTime - lastKnock < 0.25f) return;
        lastKnock = Time.fixedTime; Knocks++;
        float e = Mathf.Abs(torque) * m.backlashDeg * Mathf.Deg2Rad * GearKnockEfficiency;
        backlash.HitEnergy(Mathf.Min(e, 1f));
    }

    void Ground(DriveWheel w, float wW, float r, float dt)
    {
        var c = w.Contact;
        bool soil = w.Soil.grounded, grounded = soil || c.grounded;
        GroundSpec g = soil ? w.Soil.ground : c.groundSpec;
        float load = grounded ? (soil ? w.Soil.load : c.normalForce) : 0;
        load = Mathf.Max(0, Finite(load));

        // impacts: the hub's velocity changing by more than ~6 g over 10 ms (landing, hitting a stone, a rock edge). That
        // deceleration is what makes the wheel and hub ring: energy ½ m_wheel Δv². Velocities are taken over two steps
        // (10 ms, about what a tyre's compliance smooths): step to step the PhysX/soil contact buzzes at 100 Hz with
        // 4-15 g that a real tyre would not pass on (measured on the URC site). Load jumps are no use either: with rigid
        // contacts the load moves between wheels by ±50 % from step to step.
        Vector3 hub = w.HubWorld;
        if (hubCount > 0 && (hub - hubHist[(hubCount - 1) % 5]).sqrMagnitude > 0.25f) hubCount = 0;   // teleport
        hubHist[hubCount % 5] = hub; hubCount++;
        if (hubCount >= 5 && Time.fixedTime > impactQuiet)
        {
            Vector3 h0 = hubHist[(hubCount - 5) % 5], h2 = hubHist[(hubCount - 3) % 5], h4 = hubHist[(hubCount - 1) % 5];
            Vector3 dv = (h4 - h2) / (2 * dt) - (h2 - h0) / (2 * dt) - Physics.gravity * (2 * dt);   // free fall is not an impact
            if (dv.magnitude > 6f * 9.81f * 2 * dt)
            {
                float e = 0.5f * Mathf.Max(w.Body.mass, 0.1f) * dv.sqrMagnitude * ((g != null && g.deformable && soil) ? ImpactEfficiencySoil : ImpactEfficiencyHard);
                thump.HitEnergy(Mathf.Min(e, 0.02f)); Impacts++;
                SoundWatts[(int)Part.Impacts] = e / dt;
                impactQuiet = Time.fixedTime + 3 * dt;   // the same hit, seen in the next windows
            }
        }

        // the tyre keeps touching through short gaps the rigid contact makes (wheels hop for a step or two)
        if (grounded && load >= 0.5f) lastGrounded = Time.fixedTime;
        else if (Time.fixedTime - lastGrounded < 0.06f) return;

        if (!grounded || load < 0.5f)
        {
            rollHiss.rms = 0; lugs.pulseAmp = 0; grains.rate = 0; stones.rate = 0; scrub.rms = 0; slipGrains.rate = 0;
            foreach (var t in squeal) t.amp = 0;
            return;
        }
        float v = Mathf.Abs(c.longitudinalVelocity);
        float d = g != null ? g.grainSize : 0.004f, etaR = g != null ? g.rollingNoise : 5e-6f, etaS = g != null ? g.slipNoise : 2.5e-6f;
        float width = soil ? Mathf.Max(w.Soil.patchWidth, 0.01f) : (w.wheel != null && w.wheel.width > 0 ? w.wheel.width : r * 0.7f);

        // Losses in the contact: rolling (compaction, rolling resistance) and slip (shear along the tread, side scrub).
        float vSlip = c.surfaceSpeed - c.longitudinalVelocity, vSide = Mathf.Abs(c.lateralVelocity);
        float Proll, Pslip;
        if (soil)
        {
            // From the soil model's energy balance: the ground absorbs D = -(F.v + T.w) (force . hub velocity + axle torque . spin).
            // With net traction F = H - R along the tread, slip speed vs and hub
            // speed v: D = H vs + R v + side scrub, so R (rolling resistance) and H (gross shear) follow. Smoothed over ~50 ms.
            // The whole force (its backward tilt from the pressure on the leading edge IS the rolling resistance), with the hub
            // velocity over 4 steps (20 ms): the contact's 100 Hz vertical buzz cancels out of it.
            Vector3 nrm = w.Soil.normal.sqrMagnitude > 0.5f ? w.Soil.normal : Vector3.up, axis = w.AxisWorld;
            Vector3 vt = hubCount >= 5 ? (hubHist[(hubCount - 1) % 5] - hubHist[(hubCount - 5) % 5]) / (4 * dt) : Vector3.zero;
            Vector3 Ft = w.Soil.force;
            Vector3 side = Vector3.Cross(nrm, c.forward).normalized;
            float k = Mathf.Clamp01(dt / 0.05f);
            float absorbed = -(Vector3.Dot(Ft, vt) + Vector3.Dot(w.Soil.torque, axis) * Vector3.Dot(w.Body.angularVelocity, axis));
            float scrubP = -Vector3.Dot(Ft, side) * Vector3.Dot(vt, side);
            groundLoss += (Finite(absorbed) - groundLoss) * k;
            sideLoss += (Finite(scrubP) - sideLoss) * k;
            // signs: along the rover's forward; R opposes v, H = F + R sign(v) acts along the slip
            float vL = c.longitudinalVelocity, vRoll = Mathf.Abs(vL);
            float D = Mathf.Max(0, groundLoss - Mathf.Max(0, sideLoss));
            float denom = vRoll + Mathf.Sign(vL) * vSlip;   // = the tread's own speed when rolling forwards
            float R = denom > 0.01f ? Mathf.Max(0, (D - w.Soil.traction * vSlip) / denom) : 0;
            Proll = Mathf.Min(R * vRoll, D);
            Pslip = Mathf.Max(0, D - Proll) + Mathf.Max(0, sideLoss);
            GroundLossW = D; RollingResistanceN = R; SlipLossW = Pslip;
        }
        else
        {
            float traction = Mathf.Abs(w.OutputTorque) / r;
            float mu = g != null && g.material != null ? g.material.dynamicFriction
                     : c.ground != null && c.ground.sharedMaterial != null ? c.ground.sharedMaterial.dynamicFriction : 0.6f;
            Pslip = traction * Mathf.Abs(vSlip) + mu * load * vSide;
            Proll = w.RollingResistanceTorque * wW;
            GroundLossW = Proll + Pslip; RollingResistanceN = w.RollingResistanceTorque / r; SlipLossW = Pslip;
        }
        float mu2 = g != null ? (g.deformable ? Mathf.Min(g.TanPhi, g.rubberFriction) : g.rubberFriction) : 0.6f;   // squeal needs grip
        // nothing rolls or slides when parked: the contact solver still trades sub-millimetre jitter and some "loss" with it,
        // which came out as sparse clicks (a rattle while sitting still). Moving under ~1 cm/s (over 50 ms) = silent.
        float vMove = Mathf.Max(Mathf.Max(v, Mathf.Abs(c.surfaceSpeed)), vSide);
        moveLp += (vMove - moveLp) * Mathf.Clamp01(dt / 0.05f);
        float gate = Mathf.Clamp01((moveLp - 0.01f) / 0.03f);
        float Wr = Finite(etaR * Proll) * gate;
        float Ws = Finite(etaS * Pslip) * gate;

        bool rigid = d <= 0, sand = !rigid && d < 0.001f;
        if (d != grainSizeSet || rigid != rigidSet) { SetGrainModes(stones, GrainHz(d > 0 ? d : 0.003f)); SetLugModes(rigid); grainSizeSet = d; rigidSet = rigid; }
        // grains under the rubber: dull pulses whose pitch is set by the Hertz contact time (tread comes down at ~0.2 v)
        float vSlide = Mathf.Abs(vSlip) + vSide, dSlip = sand ? 0.0006f : d > 0 ? d : 0.003f;
        float fClick = RubberClickHz(d > 0 ? d : 0.003f, tyreShore, Mathf.Max(0.2f * v, 0.02f));
        float fSlipClick = RubberClickHz(dSlip, tyreShore, Mathf.Max(0.2f * vSlide, 0.02f));
        if (Mathf.Abs(fClick - clickHzSet) > 0.05f * fClick) { SetGrainModes(grains, fClick); clickHzSet = fClick; }
        if (Mathf.Abs(fSlipClick - slipClickHzSet) > 0.05f * fSlipClick) { SetGrainModes(slipGrains, fSlipClick); slipClickHzSet = fSlipClick; }
        int lugCount = w.wheel != null && w.wheel.tread != null ? w.wheel.tread.lugCount : 0;
        float fLug = lugCount * wW / (2 * Mathf.PI);

        if (rigid)
        {
            Set(rollHiss, 700f + 300f * Mathf.Min(v, 3f), Wr * (lugCount > 0 ? 0.5f : 1f)); rollHiss.q = 0.8f; rollHiss.lowpass = rollHiss.freq * 1.5f;
            Pulse(lugs, fLug, lugCount > 0 ? Wr * 0.5f : 0);
            grains.rate = 0; stones.rate = 0;
        }
        else if (sand)
        {
            // millions of grains a second: no clicks at all, a smooth low hush; lugs pushing in are dull thuds
            Set(rollHiss, 700f, Wr * (lugCount > 0 ? 0.9f : 1f)); rollHiss.q = 0.6f; rollHiss.lowpass = 1100f;
            Pulse(lugs, fLug, lugCount > 0 ? Wr * 0.1f : 0);
            grains.rate = 0; stones.rate = 0;
        }
        else
        {
            // the tread crosses about width x v / d² grains a second; about half click. On coarse ground part of the
            // energy goes into stones shifting and knocking each other (gravel 20 %, talus 50 %): hard clicks
            // Above ~600 a second the ear stops hearing separate clicks: that share is smooth noise of the same pitch
            // (packed dirt at 0.5 m/s: ~2800/s, nearly all noise; gravel ~170/s: crunch)
            float rate = Mathf.Clamp(width * v / (d * d) * 0.5f, 0, 4000f);
            float knock = Mathf.Clamp01((d - 0.004f) / 0.02f) * 0.5f, blur = Blur(rate);
            Grains(grains, rate, Wr * 0.7f * (1 - knock) * (1 - blur));
            Grains(stones, rate * 0.5f, Wr * 0.7f * knock);
            Set(rollHiss, fClick * 0.8f, Wr * (0.3f + 0.7f * (1 - knock) * blur)); rollHiss.q = 0.7f; rollHiss.lowpass = fClick * 1.5f;
            lugs.pulseAmp = 0;
        }

        if (rigid)
        {
            // rubber stick-slip squeals at slide speeds of a few cm/s to ~0.5 m/s, if the pair grips well
            float vs = Mathf.Sqrt(vSlip * vSlip + vSide * vSide);   // slide speed
            float window = Mathf.Clamp01((vs - 0.01f) / 0.03f) * Mathf.Clamp01((0.6f - vs) / 0.3f) * Mathf.Clamp01((mu2 - 0.4f) / 0.3f);
            float Wsq = Ws * 0.35f * window;
            Set(squeal[0], squealHz, Wsq * 0.7f); Set(squeal[1], squealHz * 2.03f, Wsq * 0.3f);
            // scrub: rubber sliding over the rock's texture (~1 mm), so its pitch rises with the slide speed
            Set(scrub, Mathf.Clamp(vs / 0.001f, 250f, 2000f), Ws - Wsq); scrub.q = 0.8f; scrub.lowpass = scrub.freq * 1.5f;
            slipGrains.rate = 0;
        }
        else
        {
            foreach (var t in squeal) t.amp = 0;
            float dd = dSlip, vs = vSlide;
            // rubber shearing soil is a smooth process: only stones (gravel, talus) knock while the tyre slides over them.
            // Fine soil sliding by a few cm/s gave a few clicks a second: crackle on hardpack
            float knock = Mathf.Clamp01((d - 0.004f) / 0.02f) * 0.5f;
            float rate = Mathf.Clamp(width * vs / (dd * dd) * 0.3f, 0, 4000f), blur = sand ? 1 : 1 - knock * (1 - Blur(rate));
            Grains(slipGrains, rate, Ws * 0.6f * (1 - blur));
            float fs = sand ? 800f : fSlipClick * 0.7f;
            Set(scrub, fs, Ws * (0.4f + 0.6f * blur)); scrub.q = 0.6f; scrub.lowpass = fs * 1.5f;
        }
        SoundWatts[(int)Part.Tyres] = Wr;
        SoundWatts[(int)Part.Slip] = Ws;
    }

    /// <summary>Share of grain clicks heard as noise: separate below ~600 a second, a blur above ~3000.</summary>
    public static float Blur(float rate) => Mathf.Clamp01((rate - 600f) / 2400f);

    static float Hash(Object o, int salt) => Mathf.Repeat((o.GetInstanceID() * 0.6180339f + salt * 0.381966f) * 7.31f, 1f);

    /// <summary>Click pitch of a grain: small grains click high and short, stones knock lower.</summary>
    public static float GrainHz(float d) => Mathf.Clamp(3000f * Mathf.Sqrt(0.01f / Mathf.Max(d, 1e-4f)), 600f, 7500f);

    /// <summary>
    /// Pitch of a grain pressed by rubber (tread, boot sole): 1 / the Hertz contact time of a sphere of quartz-density grain
    /// (diameter <paramref name="d"/>) on a rubber flat of hardness <paramref name="shoreA"/> met at <paramref name="vn"/> m/s.
    /// t = 2.87 (m² / (R E*² v))^(1/5); E from Shore A (Gent), E* = E / (1 - 0.5²). 3 mm grain, Shore 40, 0.1 m/s: 0.8 ms = 1.2 kHz;
    /// 12 mm: 310 Hz. A hard tick (the old fixed 3-7 kHz) would need a contact a hundred times stiffer.
    /// </summary>
    public static float RubberClickHz(float d, float shoreA, float vn)
    {
        float S = Mathf.Clamp(shoreA, 10f, 90f);
        float E = 0.0981f * (56f + 7.62336f * S) / (0.137505f * (254f - 2.54f * S)) * 1e6f, Es = E / 0.75f;
        float a = Mathf.Max(d, 1e-4f) * 0.5f, m = 2650f * 4.18879f * a * a * a;
        float tc = 2.87f * Mathf.Pow(m * m / (a * Es * Es * Mathf.Max(vn, 1e-3f)), 0.2f);
        return Mathf.Clamp(1f / tc, 150f, 2500f);
    }

    public static void SetGrainModes(ProcSynth.Ring ring, float f)
    {
        // a grain click is a short broadband pulse (about one cycle of its own pitch), not a ringing tone: low Q, three
        // spread modes, so many random clicks add up to crunch rather than a whistle
        float tau = 1.2f / f;
        ring.freq[0] = f; ring.decay[0] = tau;
        ring.freq[1] = f * 1.9f; ring.decay[1] = tau / 1.9f;
        ring.freq[2] = f * 0.52f; ring.decay[2] = tau / 0.52f;
    }

    void SetLugModes(bool rigid)
    {
        // a lug slapping rock rings the rubber block; pushing into sand is a dull thud
        lugs.freq[0] = rigid ? 550 : 250; lugs.decay[0] = rigid ? 0.006f : 0.01f;
        lugs.freq[1] = rigid ? 1500 : 700; lugs.decay[1] = rigid ? 0.003f : 0.004f;
    }
}
