using System;

namespace SimFlake.Audio
{
    /// <summary>
    /// A stepper motor with its gearbox on a link of the arm. What a real one does:
    ///   - every full step the rotor falls from one magnetic pole to the next and is caught again: a small jerk that knocks the motor case and
    ///     the link it is bolted to. 200 different ones a turn (no two teeth the same): a buzz, not a tone;
    ///   - the driver's microsteps smooth that, but the two phases never match, so the torque also ripples at the electrical frequency
    ///     (a quarter of the step rate) and twice that: the hum under the buzz. The step clock is a crystal: nothing wobbles;
    ///   - the rotor on its magnetic spring has a resonance (150-250 steps/s): speeding up and slowing down it swells as it passes;
    ///   - the case and the link have fixed resonances: a ramp is heard as the step rate's harmonics sweeping through them;
    ///   - planetary stages mesh at their own rates, heard through the link;
    ///   - overloaded, the rotor falls back a pole at a time and slams the gear train against its play: a heavy, regular, uneven clatter;
    ///   - standing still, a modern driver is silent; for a moment after a stop its chopper still hisses.
    /// Pure C#: <see cref="Run"/> every physics step. Everything rings one <see cref="frame"/>; a stopped axis costs nothing.
    /// </summary>
    public sealed class StepperVoices
    {
        public readonly Body frame, slip; readonly Orders lines, mesh; readonly Noise hiss; readonly float f0; readonly int stages; readonly float hissW; float after;

        /// <param name="big">NEMA 23 (else 17)</param><param name="torque">holding torque at the motor, N m</param>
        /// <param name="linkM">length of the link it is bolted to, m: long ones ring lower</param>
        public StepperVoices(Synth s, int part, int seed, bool big, float torque, float ratio, int stages, float linkM)
        {
            this.stages = Math.Max(1, Math.Min(stages, 4));
            // rotor inertia (catalogues: 5.4e-6 kg m2 for a 40 mm NEMA 17, 3e-5 for a 56 mm NEMA 23) and as much again 0.8 for coupling and sun gear (estimate)
            f0 = (float)(Math.Sqrt(50 * torque / ((big ? 3e-5 : 5.4e-6) * 1.8)) / (2 * Math.PI));
            float k = big ? 0.68f : 1f, L = Math.Max(linkM, 0.05f), q = 240f * (float)Math.Pow(0.4f / L, 0.65), Q = 13f;
            float T(float f) => Q / ((float)Math.PI * f);
            // the link: its walls and bearings, damped by grease and screws; the motor's can and end bells over it (estimates)
            var m = Ring.Own(new[]
            {
                q, T(q), 0.35f, 1.63f * q, T(1.63f * q), 0.6f, 2.35f * q, T(2.35f * q), 0.7f, 3.4f * q, T(3.4f * q), 0.7f,
                760 * k, 0.0060f, 0.8f, 1400 * k, 0.0042f, 1.2f, 2050 * k, 0.0030f, 0.8f, 2900 * k, 0.0022f, 0.7f, 3650 * k, 0.0016f, 0.65f, 5300 * k, 0.0009f, 0.35f,
            }, seed, 0.05f);
            frame = s.AddTrainBody(part, 0.05f, 200, 0.22f, m);
            // falling back a pole: the whole gear train goes, so the link's own modes lead; 50 poles a turn, none like the next
            slip = s.AddTrainBody(part, 0.12f, 50, 0.45f, Ring.Own(new[]
            {
                0.8f * q, T(0.8f * q) * 1.3f, 0.9f, 1.45f * q, T(1.45f * q), 1, 2.2f * q, T(2.2f * q), 0.9f, 3.1f * q, T(3.1f * q), 0.7f,
                880 * k, 0.0060f, 0.7f, 1330 * k, 0.0045f, 0.5f, 2150 * k, 0.0028f, 0.35f, 3400 * k, 0.0016f, 0.2f,
            }, seed + 3, 0.05f));
            // per motor turn: 50 electrical cycles, 200 steps (the driver's 16 microsteps lie over hearing or under everything else)
            lines = s.AddOrders(part, 0.10f, 0, 50, 0.24f, 100, 0.34f, 150, 0.06f, 200, 0.24f, 400, 0.09f, 600, 0.03f);
            s.Through(lines, frame, 0.012f);
            // planetary, 12-tooth suns, 3 planets: mesh = 12 x (1 - 1/i) per turn of the stage's sun: only tens of Hz, too slow for such a small thing to push air
            // with. Each tooth is a small knock, so what is heard are the harmonics that meet the frame's resonances, nearly all from the first two stages
            float i1 = (float)Math.Pow(Math.Max(ratio, 1.5f), 1f / this.stages); int ns = Math.Min(2, this.stages); int[] har = { 3, 5, 7, 9, 12, 16, 21, 28 };
            var o = new float[2 * (har.Length + (ns - 1) * 4)];
            for (int n = 0; n < ns; n++) for (int x = n == 0 ? 0 : 4; x < har.Length; x++)       // (of the second only the high ones)
            { int j = 2 * (n == 0 ? x : har.Length + x - 4); o[j] = 12 * (1 - 1 / i1) * har[x] / (n == 0 ? 1 : i1); o[j + 1] = (n == 0 ? 1f : 0.25f) * (har[x] < 5 ? 0.25f : 1f / (float)Math.Sqrt(har[x])); }
            mesh = s.AddOrders(part, 0.35f, 0, o); s.Through(mesh, frame, 1f);
            hiss = s.AddNoise(part, 6500, 0.5f, 11000); hiss.glide = 0.08f; hissW = Voice.WattsForSpl(big ? 17 : 14);
        }

        /// <summary>Speeds that make its rotor resonate (full steps/s).</summary>
        public float Resonance => f0;

        /// <summary>Every physics step. <paramref name="turns"/>: motor turns a second; <paramref name="ripple"/> / <paramref name="gear"/>: sound power (W) of the torque ripple and of the gears;
        /// <paramref name="electrical"/>: share of the ripple at the electrical lines; slips a second and the sound power (W) of those.</summary>
        public void Run(float turns, float ripple, float electrical, float gear, float slips, float slipW, bool powered, float dt)
        {
            float steps = 200 * turns, x = steps / f0, d = 1 - x * x, r2 = 1 / (d * d + 0.13f * x * x);
            float swell = 1 + 0.75f * r2;
            bool on = turns > 0.004f && powered;
            // slow turning, the electrical lines lie too low to be heard: the jerks have it all
            electrical *= steps / (steps + 250);
            float jerks = ripple * (1 - 0.55f * electrical) * swell, hum = ripple * 0.55f * electrical * (0.6f + 0.4f * swell);
            // the slower it steps, the more each step is a knock of its own
            frame.Train(on ? steps : 0, on ? jerks * 0.6f : 0, 0.00022f);
            // (a tone that meets a resonance comes out some 13 dB up)
            lines.Set(on ? turns : lines.p[Orders.Hz], on ? jerks * 0.15f * steps / (steps + 250) + hum : 0, 0);
            mesh.Set(on ? turns : mesh.p[Orders.Hz], on ? gear * 0.05f : 0, 0);
            slip.Train(slips, slips > 2 ? slipW : 0, 0.00035f);
            after = on ? 0.6f : Math.Max(0, after - dt);
            hiss.p[Noise.Watts] = !on && after > 0 && powered ? hissW : 0;       // (moving, everything else covers it)
        }

        /// <summary>The gear train crossing its play, the link hitting something: a knock on the frame (J of sound if it were sharp).</summary>
        public void Knock(float joules, float tc, float delay = 0) => frame.Strike(joules, tc, delay);
    }

    /// <summary>
    /// Something pushed through soil: many grains pushed over each other. Fine soil is a hush whose level never quite stands still, coarse soil single
    /// stones knocking and little avalanches; pressing in is a slow, low crunch. Powers are sound powers (W).
    /// </summary>
    public sealed class SoilScrapeVoices
    {
        readonly Noise hush; readonly Grains stones, crumbs, crunch;
        public SoilScrapeVoices(Synth s, int part)
        {
            hush = s.AddNoise(part, 1000, 0.45f, 1800); hush.Swell(0.4f, 9); hush.glide = 0.015f;
            stones = s.AddGrains(part, 0.55f, 1.5f); crumbs = s.AddGrains(part, 0.6f, 1.0f); crunch = s.AddGrains(part, 0.7f, 1.3f);
        }
        /// <param name="grain">m</param><param name="rate">grains the front passes a second</param>
        public void Run(float shearW, float pressW, float speed, float rate, float grain)
        {
            if (shearW <= 0) { hush.p[Noise.Watts] = 0; stones.p[Grains.Watts] = 0; crumbs.p[Grains.Watts] = 0; }
            else
            {
                // over ~600 a second they blur into the hush
                float blur = Math.Min(1, Math.Max(0, (rate - 150) / 900)), hits = grain < 0.001f ? 0 : Math.Min(1, (grain - 0.001f) / 0.008f) * (1 - 0.8f * blur);
                float f = Math.Min(1400, 750 + 3500 * speed);
                hush.Set(f, shearW * (1 - hits) * 0.8f, 0.45f, f * 1.7f);
                stones.Set(Math.Min(rate, 700), shearW * hits, StruckVoices.GrainHz(Math.Max(grain, 0.006f)), 0.8f);
                // sand isn't smooth either: clods and crust breaking, soft and dense
                crumbs.Set(900, shearW * (1 - hits) * 0.2f, f * 1.5f, 0.6f);
            }
            if (pressW <= 0) crunch.p[Grains.Watts] = 0;
            else crunch.Set(grain < 0.001f ? 1300 : 350, pressW, grain < 0.001f ? 420 : 620, 0.7f);
        }
    }

    /// <summary>A rubber pad slipping on something: it sticks and lets go some hundred times a second (a squeak) while the slip is slow and the grip hard,
    /// and only rubs when it is fast or light.</summary>
    public sealed class SqueakVoices
    {
        readonly Orders squeak; readonly Noise rub; readonly Synth rnd = new Synth(99); float gate, gateTo, t;
        public SqueakVoices(Synth s, int part)
        {
            squeak = s.AddOrders(part, 0.25f, 0.02f, 1, 1, 2, 0.45f, 3, 0.30f, 4, 0.16f, 5, 0.10f, 6, 0.06f, 7, 0.04f); squeak.glide = 0.012f;
            rub = s.AddNoise(part, 900, 0.5f, 1800); rub.Swell(0.4f, 17); rub.glide = 0.015f;
        }
        /// <param name="watts">friction power</param><param name="speed">m/s of slip</param><param name="smooth">0..1: how smooth the other side is (metal, glass, plastic 1, soil 0)</param>
        public void Run(float watts, float speed, float smooth, float dt)
        {
            if (watts <= 1e-5f) { squeak.p[Orders.Watts] = 0; rub.p[Noise.Watts] = 0; gate = 0; t = 0; return; }
            if ((t -= dt) <= 0) { t = 0.03f + 0.09f * rnd.Rand01(); gateTo = rnd.Rand01() < 0.6f ? 0.3f + 0.7f * rnd.Rand01() : 0; }      // it catches and lets go
            gate += (gateTo - gate) * Math.Min(1, dt / 0.012f);
            float window = Math.Min(1, speed / 0.003f) * Math.Min(1, 0.06f / Math.Max(speed, 1e-4f)); window *= window;
            squeak.Set(520 * (float)Math.Pow(Math.Max(speed, 0.001f) / 0.01f, 0.18) * (1 + 0.12f * gate), watts * 2.5e-5f * window * gate * smooth, 0);
            rub.Set(700 + 1500 * Math.Min(speed, 0.4f), watts * 2e-6f, 0.5f, 2000);
        }
    }
}
