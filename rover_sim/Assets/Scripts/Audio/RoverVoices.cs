using System;

namespace SimFlake.Audio
{
    // The recipes of the rover's own sounds: plain numbers in (what the physics knows about a wheel or the frame), voices out. No Unity
    // objects, so tools/audio/rig/RoverRig.cs renders them from a recorded drive in seconds. WheelSound and StructureSound feed them live.

    /// <summary>One drive motor + gearhead + its electronics, as far as it can be heard (from DriveMotorSpec).</summary>
    public struct MotorData
    {
        public bool brushless, fastDecay, coastAtZero;
        public float polePairs, segments, supplyV, ohm, kt, noLoadA, mH, pwmHz, ratio, efficiency, backlashDeg, peakTorque;
        public float emNoise, mechNoise, gearNoise;
        /// <summary>Ring gear teeth, planets, and each planetary stage's own ratio from the motor to the wheel (1 + ring / sun).</summary>
        public int ringTeeth, planets; public float[] stages;
    }

    /// <summary>The wheel (WheelSpec): sizes in m, kg.</summary>
    public struct WheelData { public float radius, width, mass, shoreA, rubber, lugHeight; public int lugs; }

    /// <summary>The ground under it (GroundSpec): grain = size of its loose particles, clod = of the crust it breaks (m, 0 = none).</summary>
    public struct GroundData { public float grain, clod, rollNoise, slipNoise, grip; public bool deformable; }

    /// <summary>One wheel in one physics step.</summary>
    public struct WheelState
    {
        public float speed, torque, current, volts; public bool coasting, driven;
        public bool grounded; public float v, slip, side, load, rollW, slipW, sink, patch;
        public GroundData ground;
    }

    /// <summary>
    /// The sound of one driven wheel. Every level is watts of sound = an efficiency x a power loss of the physics; everything about
    /// its character comes from what it goes through:
    ///   - the <b>housing</b>: gearhead case, motor mount and the chassis arm they are bolted to, 10 damped modes, different in every wheel.
    ///     Gear teeth strike it (stage 1: a train of ring-gear teeth, each a little different, the same every turn of the carrier), the other
    ///     tones of the machine follow its response. So when the speed changes, each tone swells and fades as it crosses the
    ///     resonances: a machine, not a synth. Six wheels: six housings, motors within 0.4 % of each other: they beat slowly;
    ///   - the <b>tyre</b>: rubber on a hollow printed wheel, six strongly damped modes at 90-1200 Hz. The road's texture, the lugs landing one after the
    ///     other and the scrub all come through it: a body behind the hiss.
    /// </summary>
    public sealed class WheelVoices
    {
        public const int Motors = 0, Gearboxes = 1, Tyres = 2, Slip = 3, Impacts = 4;       // SimAudio.Part
        /// <summary>Share of a wheel impact's energy that becomes sound: hard ground / soil (which soaks it up). Estimates.</summary>
        public const float ImpactHard = 1.6e-4f, ImpactSoil = 4e-5f;
        /// <summary>Share of a backlash knock's energy (torque x backlash angle) that becomes sound (estimate).</summary>
        public const float KnockShare = 2e-5f;

        /// <summary>The ground mirrors a tyre standing on it (up to +5 dB in the lows). The mixer now adds that mirror itself; the tyre and impact
        /// efficiencies were set to levels that had it in them already.</summary>
        const float Mirror = 0.7f;

        readonly MotorData m; readonly WheelData w; readonly bool hasMotor; readonly int seed;
        readonly Body can, housing, tyre, tread, hub;
        readonly Orders em, gears, pwm, pwmLo, pwmHi; readonly Noise grease, road, hush, shear;
        readonly Grains grit, stones, slipStones;
        readonly float treadHz, slipLength, loud, tune;
        uint rng;
        float omega, torqueLp, torqueSlow, way, gripUntil, gripTo, grip, bend, bendTo, moveLp, loadLp, pingAt, time;

        /// <summary>Last step: watts of sound per part, for the log.</summary>
        public readonly float[] Watts = new float[5];

        float U(int k) { uint x = (uint)(seed * 73856093) ^ (uint)(k * 19349663); x ^= x << 13; x ^= x >> 17; x ^= x << 5; x *= 2654435761u; return (x >> 8) * (1f / 16777216f); }
        // smooth random -1..1 along the way (one value per unit of x): the ground is never the same twice, whatever the speed
        float Patch(float x, int salt) { int i = (int)Math.Floor(x); float u = x - i; u = u * u * (3 - 2 * u); return 2 * Lerp(U(salt + 97 * i), U(salt + 97 * (i + 1)), u) - 1; }
        float Next() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (rng >> 8) * (1f / 16777216f); }

        public WheelVoices(Synth s, bool motor, MotorData md, WheelData wd, int seed)
        {
            m = md; w = wd; hasMotor = motor; this.seed = seed; rng = (uint)seed * 2654435761u | 1u;
            // one machine is a little louder and a little faster than the next (tyre radius, load share: 0.4 %)
            loud = Lerp(0.75f, 1.3f, U(1)); tune = 1 + 0.008f * (U(2) - 0.5f);

            if (motor)
            {
                // housing: lowest the arm bending with the motor on its end, highest the case itself. Bolted, greased, on rubber wheels: Q 9-20.
                // The mini rover's small cans on printed brackets sit higher and ring less.
                bool small = m.kt * m.noLoadA < 0.006f && !m.brushless; float up = small ? 1.3f : 1f;
                float[] hz = { 165, 285, 440, 640, 900, 1260, 1760, 2480, 3500, 5000 };
                float[] g = { 0.35f, 0.55f, 0.8f, 1f, 1f, 1.05f, 1.05f, 1f, 0.85f, 0.6f };
                housing = s.AddTrainBody(Gearboxes, 0.05f, Math.Max(m.ringTeeth, 12), 0.3f, Modes(hz, g, up, small ? 8 : 10, small ? 15 : 20, 10));
                em = s.AddOrders(Motors, 0.22f, 0, MotorOrders());
                s.Colour(em, housing, 0.65f);          // (a third passes it by: between two resonances a tone gets quieter, it doesn't vanish)
                gears = s.AddOrders(Gearboxes, 0.35f, 0, GearOrders());
                s.Colour(gears, housing, 0.65f);
                grease = s.AddNoise(Gearboxes, 1500, 0.5f, 3200); grease.Swell(0.25f, 9);          // (not through the housing: it would keep all its modes busy for a hiss)
                if (!m.brushless)
                {
                    // the can and its brush holders: bars passing under two brushes, one after the other, each a little different
                    float[] ch = { 1150, 2050, 3100, 4300, 6100 }, cg = { 0.6f, 1f, 1f, 0.7f, 0.35f };
                    can = s.AddTrainBody(Motors, 0.05f, 2 * (int)Math.Max(m.segments, 1), 0.45f, Modes(ch, cg, 1, 7, 13, 30));
                }
                if (Audible(m.pwmHz))
                {
                    // the chopper runs on a crystal: dead steady, the same in every wheel. The current it chops goes through the turning
                    // commutator: tones at PWM -+ the bar rate, sliding apart as the motor speeds up
                    pwm = s.AddOrders(Motors, 0, 0, 1, 0.5f, 2, 0.26f, 3, 0.12f, 4, 0.08f, 5, 0.04f); s.Colour(pwm, housing, 0.6f);
                    pwmLo = s.AddOrders(Motors, 0, 0, 1, 1); pwmHi = s.AddOrders(Motors, 0, 0, 1, 0.75f, 2, 0.25f);
                    s.Colour(pwmLo, housing, 0.8f); s.Colour(pwmHi, housing, 0.8f);
                }
            }

            // the wheel as a drum: bigger = lower. The rubber on it eats the ringing (Q 3-7)
            float k = (float)Math.Sqrt(0.12f / Math.Max(w.radius, 0.03f)) * Lerp(0.94f, 1.06f, U(3));
            float[] th = { 88, 152, 255, 430, 720, 1210 }, tg = { 0.8f, 1f, 1f, 0.8f, 0.55f, 0.3f };
            tyre = s.AddTrainBody(Tyres, 0.12f, Math.Max(w.lugs, 1), 0.55f, Modes(th, tg, k, 3.2f, 6.5f, 50));
            road = s.AddNoise(Tyres, 500, 0.45f, 1100); s.Rub(road, tyre, 0.35f);
            hush = s.AddNoise(Tyres, 1700, 0.5f, 2300);
            grit = s.AddGrains(Tyres, 0.75f, 0.9f);
            stones = s.AddGrains(Tyres, 0.45f, 5f);

            // a tread block sheared sideways and let go: it swings at its shear resonance, c_shear / 4 h
            float E = GrainPitch.RubberModulus(w.shoreA), G = E / 3, h = Math.Max(w.rubber + w.lugHeight, 0.003f);
            treadHz = Clamp((float)Math.Sqrt(G / 1100f) / (4 * h) * Lerp(0.9f, 1.12f, U(4)), 200, 2200);
            // it sticks until friction gives way: grip lost x pressure (~100 kPa) x h / G of slide per cycle
            slipLength = Clamp(0.25f * 1e5f * h / G, 1.5e-4f, 2e-3f);
            tread = s.AddTrainBody(Slip, 0.05f, 7, 0.35f, treadHz, 7f / (3.14f * treadHz), 1, treadHz * 2.03f, 6f / (3.14f * treadHz * 2), 0.5f, treadHz * 3.1f, 5f / (3.14f * treadHz * 3), 0.3f, treadHz * 4.6f, 4f / (3.14f * treadHz * 4.6f), 0.14f, 230 * k, 0.008f, 0.5f);
            shear = s.AddNoise(Slip, 700, 0.5f, 1400); s.Rub(shear, tyre, 0.2f);
            slipStones = s.AddGrains(Slip, 0.6f, 2f);

            // the wheel struck: hub, axle, motor mount and the arm it sits on
            float ki = k * (small01() ? 1.25f : 1f);
            float[] ih = { 92, 148, 236, 371, 560, 880, 1370, 2150, 3300, 4900 }, ig = { 1f, 0.9f, 0.8f, 0.7f, 0.6f, 0.5f, 0.42f, 0.34f, 0.25f, 0.16f };
            hub = s.AddBody(Impacts, 0.3f, Modes(ih, ig, ki, 5, 13, 70));
            bool small01() => w.radius < 0.08f;
        }

        static bool Audible(float pwm) => pwm > 20 && pwm < 20000;

        // the same kind of part, no two alike: each mode a few per cent off, its own damping
        float[] Modes(float[] hz, float[] g, float up, float qLow, float qHigh, int salt)
        {
            var r = new float[3 * hz.Length];
            for (int i = 0; i < hz.Length; i++)
            {
                float f = hz[i] * up * Lerp(0.92f, 1.09f, U(salt + 3 * i)), q = Lerp(qLow, qHigh, U(salt + 3 * i + 1));
                r[3 * i] = f; r[3 * i + 1] = q / (3.1416f * f); r[3 * i + 2] = g[i] * Lerp(0.7f, 1.3f, U(salt + 3 * i + 2));
            }
            return r;
        }

        // on the motor shaft. Six-step commutation: the torque dips every 60 electrical degrees; the rotor is never quite centred: -+ 1.
        // Brushed: 2 x segments, and the shaft's own turns (rotor balance, a bent brush)
        float[] MotorOrders()
        {
            if (m.brushless)
            {
                float c = 6 * Math.Max(m.polePairs, 1), p = Math.Max(m.polePairs, 1);
                return new[] { c, 0.45f, 2 * c, 0.2f, 3 * c, 0.07f, c - 1, 0.06f, c + 1, 0.06f, 2 * p, 0.09f, p, 0.03f, 1, 0.04f };
            }
            float n = 2 * Math.Max(m.segments, 1);
            return new[] { n, 0.42f, 2 * n, 0.2f, 3 * n, 0.08f, n - 1, 0.08f, n + 1, 0.08f, 1, 0.08f, 2, 0.06f };
        }

        // on the wheel's axle (all stages turn with it): each stage's mesh (ring teeth x its carrier), and the planets passing
        float[] GearOrders()
        {
            var st = m.stages; var l = new System.Collections.Generic.List<float>(); float below = 1;       // below = turns of this stage's carrier per turn of the wheel
            for (int k = st.Length - 1; k >= 0; k--)
            {
                // the slow stages carry the torque, the fast one the speed: about the same loss each, the slow ones too low to radiate well
                float mesh = m.ringTeeth * below, share = k == 0 ? 1f : k == 1 ? 0.45f : 0.2f;
                if (k == 0) l.AddRange(new[] { mesh, 0.3f * share, 2 * mesh, 0.2f * share, 3 * mesh, 0.1f * share, mesh - m.planets * below, 0.14f * share, mesh + m.planets * below, 0.14f * share });
                else l.AddRange(new[] { mesh, 0.3f * share, 2 * mesh, 0.3f * share, 3 * mesh, 0.2f * share, 4 * mesh, 0.1f * share });
                below *= st[k];
            }
            return l.ToArray();
        }

        public void Step(in WheelState s, float dt)
        {
            time += dt; Array.Clear(Watts, 0, 5);
            if (hasMotor) Drive(s, dt);
            Ground(s, dt);
        }

        // ---------------------------------------------------------------- motor and gearhead

        void Drive(in WheelState s, float dt)
        {
            // the speed the ear follows: over 25 ms (the joint's speed jitters from step to step, a rotor's inertia doesn't)
            omega += (Math.Abs(s.speed) - omega) * Clamp01(dt / 0.025f);
            // no speed loop is stiff: when the ground asks for more torque the motor sags a little and comes back. All its tones move together
            float peak = Math.Max(m.peakTorque, 0.1f), T = Math.Abs(s.torque);
            torqueLp += (T - torqueLp) * Clamp01(dt / 0.04f); torqueSlow += (T - torqueSlow) * Clamp01(dt / 0.8f);
            float sag = 1 - Clamp(0.05f * (torqueLp - torqueSlow) / peak, -0.02f, 0.02f) + 0.004f * Patch(way * 5, 20);
            float wm = omega * m.ratio * tune * sag, fm = wm / 6.2832f, I = s.coasting ? 0 : Math.Abs(s.current), R = Math.Max(m.ohm, 1e-4f);
            bool turning = omega > 0.1f; float spin = Clamp01((omega - 0.1f) / 0.3f);      // parked, the solver rocks the wheel by fractions of a degree: a real motor sits still
            float load = Clamp01(torqueLp / peak);

            float Wem = spin * m.emNoise * I * I * R * loud;
            em.Set(fm, Wem, 0.35f * load);

            float Wpwm = 0;
            if (pwm != null)
            {
                float duty = 0, ripple = s.coasting ? 0 : Ripple(I, s.volts, out duty);
                Wpwm = m.emNoise * R * ripple * (ripple + 2 * I);
                float bars = 2 * m.segments * fm, lo = Math.Abs(m.pwmHz - bars);
                pwm.Set(m.pwmHz, Wpwm * 0.7f, 0.8f * Math.Abs(duty - 0.5f));      // thin pulses: more harmonics
                pwmLo.Set(lo, turning ? Wpwm * 0.15f : 0); pwmHi.Set(m.pwmHz + bars, turning ? Wpwm * 0.15f : 0);
            }

            float rub = m.kt * m.noLoadA * wm;                 // W, the motor's own friction
            float Wm = spin * m.mechNoise * rub * loud;
            if (can != null) can.Train(2 * m.segments * fm, Wm * 0.8f, Clamp(0.09f / Math.Max(2 * m.segments * fm, 1), 4e-5f, 4e-4f));

            // gearhead: what the efficiency loses under load, plus churning grease
            float Pg = Math.Abs(s.torque) * omega * (1 / Math.Max(m.efficiency, 0.05f) - 1) + 0.5f * rub;
            float Wg = spin * m.gearNoise * Pg * loud;
            float carrier = fm / m.stages[0], mesh = m.ringTeeth * carrier;
            // teeth roll into each other softly (their overlap), harder the more they carry: up to half a tooth's time
            // (from ~500 teeth a second on nobody hears them one by one: the mesh's tones alone, much cheaper)
            float teeth = Wg * 0.4f * Clamp01((560 - mesh) / 160);
            housing.Train(mesh, teeth, Clamp((0.5f - 0.25f * load) / Math.Max(mesh, 1), 5e-5f, 3e-3f));
            gears.Set(omega * tune * sag / 6.2832f, Wg * 0.88f - teeth, 0.25f * load);
            grease.Set(900 + 5f * (float)Math.Sqrt(Math.Max(wm, 0)) * 8, Wg * 0.12f + (can == null ? Wm : Wm * 0.2f));

            Watts[Motors] = Wem + Wpwm + (can != null ? Wm * 0.8f : 0); Watts[Gearboxes] = Wg + (can == null ? Wm : Wm * 0.2f);
        }

        // RMS ripple of the winding's current under a chopped supply (R, L, duty), A
        float Ripple(float I, float volts, out float duty)
        {
            duty = Clamp01(Math.Abs(volts) / Math.Max(m.supplyV, 1e-3f));
            if (duty <= 0 || duty >= 1 || m.mH <= 0) return 0;
            float tau = m.mH * 1e-3f / Math.Max(m.ohm, 1e-4f), T = 1 / m.pwmHz, swing = m.fastDecay ? 2 * m.supplyV : m.supplyV, d = m.fastDecay ? 0.5f * (1 + duty) : duty;
            double pp = swing / m.ohm * (1 - Math.Exp(-d * T / tau)) * (1 - Math.Exp(-(1 - d) * T / tau)) / Math.Max(1 - Math.Exp(-T / tau), 1e-6);
            if (m.fastDecay) pp = Math.Min(pp, 2 * I);         // the diodes stop the current at zero
            return (float)(pp / 3.4641);
        }

        /// <summary>The teeth crossed the backlash: a small dull "tk" in the gearhead.</summary>
        public void Knock(float torque) => housing?.Hit(Math.Abs(torque) * m.backlashDeg * 0.01745f * KnockShare, 0.0011f);

        // ---------------------------------------------------------------- tyre on the ground

        void Ground(in WheelState s, float dt)
        {
            if (!s.grounded) { road.p[Noise.Watts] = hush.p[Noise.Watts] = shear.p[Noise.Watts] = 0; grit.Set(0, 0, 1000); stones.Set(0, 0, 2000); slipStones.Set(0, 0, 1000); tyre.Train(0, 0, 0.002f); tread.Train(0, 0, 0.001f); return; }
            var g = s.ground; float v = Math.Abs(s.v), slide = (float)Math.Sqrt(s.slip * s.slip + s.side * s.side);
            // under ~1 cm/s (over 50 ms) nothing rolls: contact solvers jitter and "lose" power standing still
            float move = Math.Max(v, Math.Max(Math.Abs(s.side), Math.Abs(s.v + s.slip)));
            moveLp += (move - moveLp) * Clamp01(dt / 0.05f); loadLp += (s.load - loadLp) * Clamp01(dt / 0.08f);
            float gate = Clamp01((moveLp - 0.01f) / 0.03f), Wr = Mirror * g.rollNoise * s.rollW * gate, Ws = Mirror * g.slipNoise * s.slipW * gate;
            // 26 dB under the wheel's other sounds nobody hears it: not worth its CPU
            float all = Wr + Ws + Watts[Motors] + Watts[Gearboxes]; if (Ws < 0.0025f * all) Ws = 0; if (Wr < 0.0025f * all) Wr = 0;
            Watts[Tyres] = Wr; Watts[Slip] = Ws;

            // the ground changes along the way: looser, firmer, a patch of grit (every ~15 cm; +-6 dB), finer or coarser (every ~50 cm)
            way += Math.Max(v, slide) * dt; if (way > 1000) way -= 1000;
            float loose = Patch(way * 6.5f, 31), tone = 1 + 0.16f * Patch(way * 2f, 47); Wr *= (float)Math.Exp(0.8f * loose + 0.25f * Patch(way * 1.3f, 59)) * 0.87f; Ws *= (float)Math.Exp(0.35f * Patch(way * 8f, 71)) * 0.98f;
            float turn = Math.Abs(s.speed) / 6.2832f, lugHz = w.lugs * turn, perRev = Math.Max(1.5f, 5 * turn);
            // heavier: the patch grows, short bumps average out under it: lower and duller
            float heavy = Clamp((float)Math.Pow(Math.Max(loadLp, 1) / Math.Max(60f * w.radius / 0.12f, 1), -0.15), 0.75f, 1.3f);
            float vp = (float)Math.Pow(Math.Max(v, 0.02f), 0.6f) * tone;
            bool rock = g.grain <= 0, sand = !rock && g.grain < 0.001f, coarse = g.grain > 0.005f;
            tyre.p[Body.Scale] = 0.92f + 0.12f * heavy; tyre.p[Body.Damp] = sand ? 0.55f : g.deformable ? 0.8f : 1f;

            if (rock)
            {
                // rubber on stone: lugs slapping down one by one, the tread's texture humming under them
                road.Set(800 * vp * heavy, Wr * (w.lugs > 0 ? 0.4f : 0.8f), 0.45f, 2000 * vp * heavy + 250); road.Swell(0.5f, 3 * perRev);
                hush.Set(1500 + 500 * v, Wr * 0.12f, 0.5f, 2400); hush.Swell(0.3f, Math.Max(lugHz, 6));
                tyre.Train(lugHz, w.lugs > 0 ? Wr * 0.5f : 0, 0.0011f * (float)Math.Pow(Math.Max(v, 0.05f), -0.2));
                grit.Set(0, 0, 1000); stones.Set(0, 0, 2000);
            }
            else if (sand)
            {
                // sinks in and pushes a wave of grains along: a deep breath with each lug, the dry grains running down behind it
                road.Set(330 * (0.7f + 0.6f * vp) * heavy, Wr * 0.68f, 0.45f, 800 + 250 * v); road.Swell(0.7f, w.lugs > 0 ? Clamp(lugHz, 3, 30) : perRev);
                hush.Set(1500 + 400 * v, Wr * 0.2f, 0.6f, 2100); hush.Swell(0.85f, w.lugs > 0 ? Clamp(lugHz * 0.7f, 3, 14) : 1.5f * perRev);
                tyre.Train(lugHz, w.lugs > 0 ? Wr * 0.12f : 0, 0.009f);
                grit.Set(0, 0, 1000); stones.Set(0, 0, 2000);
            }
            else
            {
                float click = GrainPitch.RubberClickHz(g.grain, w.shoreA, Math.Max(0.2f * v, 0.02f)), rate = Math.Max(w.width, 0.02f) * v / (g.grain * g.grain) * 0.5f;
                if (coarse)
                {
                    // stones pushed down, tipping, settling in little avalanches (big = low), and stone knocking on stone
                    grit.Set(Clamp(rate, 0, 900), Wr * 0.5f, click * 1.25f, 0.7f);
                    stones.Set(Clamp(rate * 0.6f, 0, 500), Wr * 0.2f, GrainPitch.GrainHz(g.grain) * 0.62f, 0.8f);
                    road.Set(520 * vp * heavy, Wr * 0.3f, 0.45f, 1300 * vp + 300); road.Swell(0.35f, perRev);
                    hush.p[Noise.Watts] = 0;
                    // now and then one is pinched by the tread's edge and shot out
                    if (time > pingAt) { if (pingAt > 0 && v > 0.1f) stones.Shower(Wr * 0.045f, 1 + 3 * Next(), 0.07f, GrainPitch.GrainHz(g.grain) * Lerp(0.6f, 1.15f, Next())); pingAt = time + Lerp(0.25f, 1.6f, Next()) / Math.Max(v, 0.15f) * 0.5f; }
                }
                else
                {
                    // firm dirt: far too many crumbs to tell apart (thousands a second): a fine, even grind over the tyre's own rumble.
                    // Where there is a crust, it breaks in flakes: many small cracks together, swelling with every flake
                    bool crust = g.clod > 0; float flakes = crust ? Math.Max(w.width, 0.02f) * v / (9 * g.clod * g.clod) : 0;      // (plates three crumbs across)
                    grit.Set(crust ? Clamp(flakes * 6, 40, 700) : Clamp(rate, 300, 700), Wr * (crust ? 0.6f : 0.2f), crust ? 720 * (float)Math.Pow(0.012f / g.clod, 0.5) * (0.8f + 0.4f * vp) : click * (1f + 0.5f * vp), crust ? 1f : 0f);
                    road.Set(780 * vp * heavy, Wr * (crust ? 0.22f : 0.36f), 0.45f, 1900 * vp * heavy + 300); road.Swell(0.45f, 2 * perRev);
                    hush.Set(1700 + 500 * v, Wr * (crust ? 0.1f : 0.24f), 0.5f, 2800 + 500 * v); hush.Swell(0.5f, Clamp(lugHz * 0.5f, 7, 16));
                    // the odd pebble under the tread, pressed in or tipped: a soft tick each, ten a metre
                    if (crust) stones.Set(0, 0, 2000); else stones.Set(10 * v, Wr * 0.1f, 950 * vp + 250, 0.3f);
                }
                tyre.Train(lugHz, w.lugs > 0 ? Wr * 0.12f : 0, 0.0035f);
            }
            Scrub(s, g, slide, Ws, rock, sand, coarse, dt);
        }

        void Scrub(in WheelState s, in GroundData g, float slide, float Ws, bool rock, bool sand, bool coarse, float dt)
        {
            if (rock)
            {
                Ws *= 0.4f;                            // mostly deep, where the ground's mirror adds most: a point turn came out 5 dB over the old one, and turns were too loud before
                // Rubber on rock grabs and lets go. Slowly: judder, one release every slipLength of slide. Faster, the releases reach the tread
                // block's own swing and lock onto it: it barks and squeals, comes and goes as the patch finds grip. Faster still: just scrubs.
                float fr = slide / slipLength, lockAt = Clamp01((fr - 0.55f * treadHz) / (0.35f * treadHz)), slow = Clamp01((slide - 0.008f) / 0.02f);
                float fast = Clamp01((3.2f * treadHz - fr) / (1.5f * treadHz)), bite = Clamp01((g.grip - 0.35f) / 0.3f);
                if (time > gripUntil) { float p = 0.45f * bite; gripTo = Next() < p ? Lerp(0.5f, 1f, Next()) : 0.06f * Next(); gripUntil = time + Lerp(0.04f, gripTo > 0.3f ? 0.22f : 0.6f, Next()); bendTo = Lerp(-1, 1, Next()); }
                grip += (gripTo - grip) * Clamp01(dt / 0.025f); bend += (bendTo - bend) * Clamp01(dt / 0.06f);
                // the pitch is never held: more of the patch stuck = a stiffer block, and it bends with every new grip
                float own = treadHz * (0.86f + 0.16f * grip + 0.09f * bend); tread.p[Body.Scale] = own / treadHz;
                float on = grip * slow * fast * (0.35f + 0.65f * lockAt), hz = Lerp(fr, own, lockAt);
                tread.p[Body.Damp] = 1 + 1.5f * lockAt * grip;
                tread.Train(Clamp(hz, 12, 1.1f * treadHz), Ws * 0.55f * on, 0.35f / Math.Max(hz, 0.5f * treadHz));
                shear.Set(Clamp(slide / 0.0007f, 300, 1500), Ws * (1 - 0.55f * on), 0.5f, Clamp(slide / 0.00035f, 900, 2800)); shear.Swell(0.4f, Clamp(slide / 0.012f, 4, 28));
                slipStones.Set(0, 0, 1000);
                return;
            }
            tread.Train(0, 0, 0.001f);
            // Soil doesn't slide smoothly: a wedge holds, fails, the next one builds up, every ~12 mm of slide (Janosi's shear distance).
            // So the hush of shearing grains swells roughly at that rate: slow = heaving, fast = a coarse rasp
            float wedges = Clamp(slide / 0.012f, 3, 40), knock = coarse ? 0.45f : 0f;
            float f = sand ? 420 + 500 * slide : coarse ? 380 + 450 * slide : 560 + 700 * slide;
            shear.Set(f, Ws * (1 - knock), 0.45f, 2.1f * f); shear.Swell(sand ? 0.45f : 0.6f, wedges);
            slipStones.Set(coarse ? Clamp(Math.Max(w.width, 0.02f) * slide / (g.grain * g.grain) * 0.6f, 0, 700) : 0, Ws * knock, GrainPitch.GrainHz(Math.Max(g.grain, 0.003f)) * 0.5f, 0.7f);
        }

        // ---------------------------------------------------------------- impacts

        /// <summary>The hub's speed changed by <paramref name="dv"/> m/s in a hit (landing, a stone, a rock edge). The rubber squashes for 4-9 ms:
        /// a thud. Hit hard on something hard it squashes flat and the wheel itself strikes: a clank on top. Returns the joules of sound.</summary>
        public float Impact(float dv, bool soil)
        {
            float e = 0.5f * Math.Max(w.mass, 0.1f) * dv * dv * (soil ? ImpactSoil : ImpactHard) * Mirror * loud, tc = (soil ? 0.009f : 0.0055f) * (float)Math.Pow(Math.Max(dv, 0.1f), -0.2);
            e = Math.Min(e, 1.2e-3f); hub.Hit(e, tc);
            float flat = soil ? 0 : Clamp01((dv - 0.7f) / 1.6f);
            if (flat > 0) hub.Hit(e * 0.5f * flat, 0.0007f, 0.0025f);
            Watts[Impacts] += e;
            return e;
        }

        internal static float Lerp(float a, float b, float t) => a + (b - a) * t;
        internal static float Clamp(float x, float a, float b) => x < a ? a : x > b ? b : x;
        internal static float Clamp01(float x) => x < 0 ? 0 : x > 1 ? 1 : x;
        /// <summary>x while it is small, bending over towards the most (hits far beyond everyday ones: the ear has had enough, the limiter too).</summary>
        internal static float Cap(float x, float most) => x / (1 + x / most);
    }

    /// <summary>
    /// The rover's frame: bolted aluminium tubes and plates (14 modes, damped by the joints), and four loose things that live on it, each a real
    /// little part: it sits on its seat until the frame drops away faster than it is held, flies, lands, bounces. So rattles come in
    /// "ta-ta-tat" after a bump, each part with its own voice: the electronics lid buzzing, a cable slapping, a bolt ticking, a pivot clacking.
    /// </summary>
    public sealed class FrameVoices
    {
        public const float HitShare = 7e-4f;                     // of a hit's energy becomes sound (estimate)
        sealed class Loose { public Body body; public float kg, hold, bounce, gap, tc, share, z, v, quiet; }
        readonly Body frame; readonly Noise scrape, rumble; readonly Loose[] loose; readonly float size;
        /// <summary>J of sound in the last step.</summary>
        public float Joules { get; private set; }

        uint rng; float R() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (rng >> 8) * (1f / 16777216f); }

        /// <param name="mass">kg, the whole rover: a small one rings higher.</param>
        public FrameVoices(Synth s, float mass, int seed)
        {
            size = WheelVoices.Clamp((float)Math.Pow(35f / Math.Max(mass, 1f), 0.33), 0.8f, 2.2f);
            rng = (uint)seed * 2654435761u | 1u;
            float[] hz = { 64, 103, 151, 214, 296, 402, 540, 735, 990, 1340, 1810, 2450, 3300, 4400 }, g = { 0.7f, 0.9f, 1f, 1f, 0.95f, 0.85f, 0.75f, 0.65f, 0.55f, 0.46f, 0.38f, 0.3f, 0.22f, 0.15f };
            var md = new float[3 * hz.Length];
            for (int i = 0; i < hz.Length; i++) { float f = hz[i] * size * WheelVoices.Lerp(0.92f, 1.08f, R()); md[3 * i] = f; md[3 * i + 1] = WheelVoices.Lerp(9, 24, R()) / (3.1416f * f); md[3 * i + 2] = g[i] * WheelVoices.Lerp(0.7f, 1.3f, R()); }
            int im = WheelVoices.Impacts;
            frame = s.AddBody(im, 0.2f, md);
            scrape = s.AddNoise(im, 1100, 0.5f, 2600); scrape.Swell(0.5f, 18); s.Rub(scrape, frame, 0.5f);
            rumble = s.AddNoise(WheelVoices.Tyres, 170, 0.5f, 420); rumble.Swell(0.3f, 5); s.Rub(rumble, frame, 0.6f);
            float q = (float)Math.Sqrt(size);
            loose = new[]
            {
                // electronics lid: a thin plate held by a latch
                new Loose { kg = 0.12f, hold = 1.7f, bounce = 0.45f, gap = 0.0012f, tc = 0.0011f, share = 2.2e-4f, body = s.AddBody(im, 0.1f, 310 * q, 0.022f, 0.8f, 545 * q, 0.018f, 1, 890 * q, 0.012f, 0.8f, 1420 * q, 0.008f, 0.5f, 2230 * q, 0.005f, 0.3f) },
                // cable bundle slapping the tube
                new Loose { kg = 0.08f, hold = 0.9f, bounce = 0.15f, gap = 0.006f, tc = 0.004f, share = 1.2e-4f, body = s.AddBody(im, 0.45f, 185 * q, 0.012f, 1, 390 * q, 0.007f, 0.6f, 760 * q, 0.004f, 0.3f) },
                // a bolt or shackle in its hole
                new Loose { kg = 0.012f, hold = 1.15f, bounce = 0.55f, gap = 0.0008f, tc = 0.00016f, share = 5e-4f, body = s.AddBody(im, 0.02f, 1750, 0.009f, 0.5f, 2900, 0.010f, 1, 4650, 0.006f, 0.6f, 7300, 0.003f, 0.25f) },
                // play in a suspension pivot: a dull clack
                new Loose { kg = 0.35f, hold = 2.4f, bounce = 0.3f, gap = 0.0005f, tc = 0.0009f, share = 1.5e-4f, body = s.AddBody(im, 0.15f, 240 * q, 0.011f, 0.7f, 620 * q, 0.009f, 1, 1280 * q, 0.005f, 0.6f, 2050 * q, 0.003f, 0.3f) },
            };
        }

        /// <summary>Something struck the frame: energy (J) of the blow; hard and fast = short contact = bright.</summary>
        public float Hit(float joules, float tc, float delay = 0) { float e = WheelVoices.Cap(joules * HitShare, 6e-4f); if (e < 1e-9f) return 0; frame.Hit(e, tc, delay); Joules += e; return e; }
        /// <summary>What a wheel's impact passes on through the axle and suspension: the tubes answer, dully, and the loose parts hop off their
        /// seats (<paramref name="dv"/>: how much of the jolt reaches the frame, m/s).</summary>
        public void Shock(float soundJoules, float tc, float dv)
        {
            frame.Hit(soundJoules * 0.6f, tc * 1.3f, 0.002f); Joules += soundJoules * 0.6f;
            foreach (var l in loose) { float over = dv - 0.05f * l.hold; if (over > 0) l.v += over * l.bounce * (0.4f + 0.6f * R()); }
        }

        /// <summary>Per physics step: <paramref name="up"/> = the frame's own acceleration along its up axis (m/s^2, over 10 ms),
        /// <paramref name="scrapeW"/> = friction power of the frame dragging over something, <paramref name="rollW"/> = tyre sound of all wheels.</summary>
        public void Step(float up, float scrapeW, float speed, float rollW, float dt)
        {
            Joules = 0;
            float Ws = Math.Min(scrapeW * 6e-6f, 3e-4f); scrape.Set(WheelVoices.Clamp(500 + 1400 * speed, 500, 2200), Ws, 0.5f, WheelVoices.Clamp(1300 + 2500 * speed, 1300, 4500));
            rumble.p[Noise.Watts] = rollW * 0.05f; rumble.p[Noise.Hz] = 120 + 90 * Math.Min(speed, 2);
            up = WheelVoices.Clamp(up, -60, 60);
            const int N = 5; float h = dt / N;
            foreach (var l in loose)
            {
                // relative to its seat: gravity and its clip hold it down, the frame's acceleration adds to that
                float a = -(9.81f * l.hold + up);
                if (l.z <= 0 && a <= 0 && l.v <= 0) { l.z = l.v = 0; continue; }
                for (int k = 0; k < N; k++)
                {
                    l.v += a * h; l.z += l.v * h; float hit = 0;
                    if (l.z <= 0) { hit = -l.v; l.v = hit * l.bounce; l.z = 0; if (l.v < 0.015f) l.v = 0; }
                    else if (l.z >= l.gap) { hit = l.v; l.v = -hit * l.bounce; l.z = l.gap; }
                    if (hit > 0.02f)
                    {
                        float e = Math.Min(0.5f * l.kg * hit * hit * l.share, 2e-6f);
                        l.body.Strike(e, l.tc * (float)Math.Pow(hit / 0.2f, -0.2), k * h); Joules += e;
                    }
                }
            }
        }
    }

    /// <summary>A part that came off the rover, or the break itself: a crack through metal or plastic, then it knocks about on the ground.</summary>
    public sealed class DebrisVoices
    {
        public const float BreakShare = 4e-4f, HitShare = 4e-4f;
        readonly Body body; readonly Grains bits; readonly float up;
        /// <param name="tube">A mast or a rocker: rings longer than a wheel does.</param>
        public DebrisVoices(Synth s, float mass, bool tube, int seed)
        {
            up = WheelVoices.Clamp((float)Math.Pow(1.5f / Math.Max(mass, 0.05f), 0.33), 0.6f, 2.2f) * WheelVoices.Lerp(0.95f, 1.06f, ((uint)seed * 2654435761u >> 8) / 16777216f);
            int im = WheelVoices.Impacts;
            body = tube ? s.AddBody(im, 0.12f, 176 * up, 0.07f, 0.8f, 405 * up, 0.055f, 1, 742 * up, 0.045f, 0.9f, 1190 * up, 0.035f, 0.7f, 1760 * up, 0.025f, 0.55f, 2480 * up, 0.018f, 0.4f, 3700 * up, 0.011f, 0.3f, 5300 * up, 0.007f, 0.2f)
                        : s.AddBody(im, 0.3f, 118 * up, 0.02f, 1, 205 * up, 0.017f, 0.9f, 340 * up, 0.012f, 0.8f, 570 * up, 0.009f, 0.6f, 930 * up, 0.006f, 0.45f, 1600 * up, 0.004f, 0.3f, 2700 * up, 0.003f, 0.2f);
            bits = s.AddGrains(im, 0.7f, 6);
        }
        /// <summary>It breaks: the energy the part held (J), let go in under a millisecond; screws and splinters after it. The cap is for the ears, not physics:
        /// a camera mast snapping 3 m away came out at 1.5 Pa, four times full scale (0.4 Pa), and pushed the limiter 14 dB down.</summary>
        public void Break(float joules) { float e = WheelVoices.Cap(joules * BreakShare, 2e-4f); body.Hit(e, 0.00035f); body.Hit(e * 0.35f, 0.0012f, 0.017f); bits.Shower(e * 0.12f, 9, 0.16f, 3200, 0.01f); }
        /// <summary>It hits the ground: kinetic energy taken out (J).</summary>
        public void Hit(float joules, bool hard, float speed) => body.Hit(WheelVoices.Cap(joules * (hard ? HitShare : HitShare * 0.3f), 2.5e-4f), (hard ? 0.0014f : 0.007f) * (float)Math.Pow(Math.Max(speed, 0.1f), -0.2));
    }
}
