using System;

namespace SimFlake.Audio
{
    /// <summary>
    /// Breathing, heard from inside the helmet. The air makes noise where it squeezes through: turbulence grows steeply with the flow
    /// (pressure about flow^1.5 here), and the mouth, throat and the bowl of the helmet colour it (their resonances, as a Body the noise
    /// runs through). In: a narrow, tense opening, brighter. Out: open throat, lower, a quick start and a long fall-off; at rest it runs
    /// out well before the next breath. Under it, very faint, the pack's fan. Pressures are at the ear. Levels are estimates: a calm
    /// breath in a quiet helmet ~36 dB, hard panting ~57.
    /// </summary>
    public sealed class BreathRecipe
    {
        readonly Synth s; readonly Noise air, rush, vent; readonly Body mouthIn, mouthOut, valve; readonly Puff burst; readonly Orders fan;
        float lastPhase, size = 1;

        public BreathRecipe(Synth synth, int part)
        {
            s = synth;
            // a throat's resonances (Hz, 1 / (pi x bandwidth), strength); 330 / 520: the bowl
            mouthIn = s.AddBody(part, 0, 520, 0.0022f, 0.5f, 980, 0.0020f, 0.8f, 1620, 0.0018f, 1f, 2450, 0.0014f, 0.75f, 3500, 0.0010f, 0.35f);
            mouthOut = s.AddBody(part, 0, 330, 0.0030f, 0.8f, 560, 0.0028f, 1f, 1050, 0.0020f, 0.7f, 1750, 0.0015f, 0.35f, 2600, 0.0011f, 0.15f);
            air = s.AddNoise(part, 1500, 0.4f, 4000).Swell(0.22f, 13); s.Through(air, mouthIn, 0.75f); air.glide = 0.02f;
            rush = s.AddNoise(part, 700, 0.4f, 1900).Swell(0.28f, 9); s.Through(rush, mouthOut, 0.75f); rush.glide = 0.02f;
            burst = s.AddPuff(part, 0.5f); s.Through(burst, mouthOut, 0.8f);
            valve = s.AddBody(part, 0.2f, 640, 0.004f, 1f, 1430, 0.0025f, 0.6f, 2700, 0.0015f, 0.3f);
            fan = s.AddOrders(part, 0.15f, 0.003f, 1f, 0.5f, 7f, 1f, 14f, 0.2f); vent = s.AddNoise(part, 420, 0.4f, 900);
            fan.glide = vent.glide = 0.5f;
        }

        /// <summary>Flow of a breath, 0..1, at phase 0..1 (in: 0..0.45, out: the rest). Positive in, negative out.</summary>
        public static float Flow(float phase, float exertion)
        {
            phase -= (float)Math.Floor(phase);
            if (phase < 0.45f) { float u = phase / 0.45f; return (float)Math.Pow(Math.Sin(Math.PI * Math.Pow(u, 0.85)), 0.9); }
            float x = (phase - 0.45f) / 0.55f, tau = 0.26f + 0.22f * exertion;
            float f = (1f - (float)Math.Exp(-x / 0.07f)) * (float)Math.Exp(-x / tau) * 1.25f;
            return -f * Math.Min(1f, (1f - x) / 0.12f);
        }

        /// <param name="gain">1 in the closed helmet, less with the head in the open</param>
        public void Breathe(float phase, float exertion, float gain, bool helmet)
        {
            exertion = Math.Min(Math.Max(exertion, 0), 1);
            if (phase < lastPhase - 0.5f) size = 1f + 0.16f * s.RandPm() + (s.Rand01() < 0.06f ? 0.35f : 0);       // no two breaths alike, now and then a deep one
            bool turnOut = lastPhase < 0.45f && phase >= 0.45f, turnIn = phase < lastPhase - 0.5f;
            lastPhase = phase;
            float q = Flow(phase, exertion), a = Math.Abs(q), up = (float)Math.Pow(exertion, 0.75f), n3 = a * a * a * size * size;
            float inW = Voice.WattsForSpl(27f + 15f * up) * gain * gain, outW = Voice.WattsForSpl(27f + 17f * up) * gain * gain;
            air.Set(1250 + 350 * a + 250 * exertion, q > 0 ? inW * n3 : 0, 0.4f, 3600 + 700 * exertion);
            rush.Set(560 + 220 * a + 160 * exertion, q < 0 ? outW * n3 : 0, 0.4f, 1500 + 700 * exertion);
            if (helmet && (turnIn || turnOut)) valve.Hit(3e-11f * gain * (1 + 2 * exertion), 0.0006f);                  // the regulator's flap, barely there
            fan.Set(helmet ? 62f : 0, helmet ? Voice.WattsForSpl(19f) * gain * gain : 0); vent.Set(420, helmet ? Voice.WattsForSpl(25f) * gain * gain : 0);
        }

        /// <summary>A push (jumping off, lifting): a short breath squeezed out.</summary>
        public void Effort(float strength, float gain) => burst.Blow(Voice.WattsForSpl(44f) * 0.09f * strength * gain * gain, 0.018f, 0.055f, 900, 480);
        public void Quiet() { air.p[Noise.Watts] = rush.p[Noise.Watts] = vent.p[Noise.Watts] = fan.p[Orders.Watts] = 0; }
    }

    /// <summary>
    /// The suit from outside: coated cloth rubbing (with how fast the limbs turn), the pack and its straps thumping with the steps, hands
    /// patting things, the body falling. Levels at 1 m, estimates: walking cloth ~27 dB, running ~34 (the wearer's ears are 0.35 m away: +9).
    /// </summary>
    public sealed class SuitRecipe
    {
        readonly Synth s; readonly Noise cloth, breath; readonly Grains crinkle; readonly Body pack, buckle, flesh, board; readonly Puff swish;
        readonly Orders piezo; readonly Body casing;
        public SuitRecipe(Synth synth, int part)
        {
            s = synth;
            cloth = s.AddNoise(part, 950, 0.45f, 2300).Swell(0.5f, 11); cloth.glide = 0.03f;
            crinkle = s.AddGrains(part, 0.8f, 1.1f);
            pack = s.AddBody(part, 0.4f, 58, 0.022f, 1f, 97, 0.02f, 0.9f, 163, 0.014f, 0.7f, 281, 0.009f, 0.4f, 505, 0.005f, 0.25f);
            buckle = s.AddBody(part, 0.1f, 1740, 0.006f, 1f, 2630, 0.0045f, 0.7f, 4150, 0.003f, 0.35f);
            flesh = s.AddBody(part, 0.55f, 46, 0.026f, 1f, 79, 0.024f, 1f, 132, 0.018f, 0.7f, 221, 0.011f, 0.4f, 390, 0.006f, 0.22f);
            swish = s.AddPuff(part, 0.5f);
            board = s.AddBody(part, 0.2f, 118, 0.045f, 1f, 265, 0.03f, 0.8f, 431, 0.022f, 0.6f, 742, 0.013f, 0.4f, 1260, 0.007f, 0.2f);
            breath = s.AddNoise(part, 620, 0.4f, 1500).Swell(0.25f, 9); breath.glide = 0.03f;
        }

        /// <summary>How fast the limbs turn, rad/s (sum over the arms and legs); how much cloth there is (1 = a suit).</summary>
        public void Move(float radPerS, float suit)
        {
            float x = Math.Min(radPerS / 6f, 2.4f); x = x < 0.12f ? 0 : x - 0.12f;
            float w = Voice.WattsForSpl(27f) * x * x * suit * suit;
            cloth.Set(820 + 260 * Math.Min(x, 1.5f), w * 0.8f); crinkle.Set(25 + 60 * x, w * 0.2f, 1500, 0.7f);
        }

        /// <summary>A step shakes the pack: its frame on the back, sometimes a buckle.</summary>
        public void Jolt(float v, float suit)
        {
            float e = Math.Min(v * v, 6f) * suit * suit;
            pack.p[Body.Scale] = 1f + 0.08f * s.RandPm();
            pack.Strike(e * 0.6e-7f, 0.011f, 0.03f + 0.02f * s.Rand01()); swish.Blow(e * 0.08e-7f, 0.02f, 0.03f, 900, 600, 0.02f);
            if (s.Rand01() < 0.3f) buckle.Hit(e * 0.8e-9f, 0.0004f, 0.05f + 0.04f * s.Rand01());
        }

        /// <summary>A gloved hand closing on something: pat and rub.</summary>
        public void Pat(float hard, float delay = 0)
        {
            flesh.p[Body.Scale] = 2.4f; flesh.Strike(hard * 2.5e-9f, 0.005f, delay);
            swish.Blow(hard * 2e-9f, 0.02f, 0.045f, 1200, 700, delay + 0.01f); crinkle.Shower(hard * 0.6e-9f, 9, 0.09f, 1500, delay + 0.02f);
        }

        /// <summary>Part of the body hits the ground: <paramref name="joules"/> of its motion gone. Soft and heavy.</summary>
        public void Fall(float joules, bool softGround)
        {
            float e = Math.Min(joules, 120f);
            flesh.p[Body.Scale] = 1f + 0.18f * s.RandPm();
            flesh.Strike(e * (softGround ? 1.1e-7f : 2.2e-7f), softGround ? 0.02f : 0.012f);
            swish.Blow(e * 0.35e-7f, 0.012f, 0.05f, softGround ? 520 : 800, softGround ? 300 : 500);
            if (e > 4f) { crinkle.Shower(e * 0.05e-7f, 10, 0.12f, 1300); if (s.Rand01() < 0.4f) buckle.Hit(e * 0.3e-9f, 0.0004f, 0.02f); }
        }

        /// <summary>The sign's wooden pole and board: a knock as it swings up or down.</summary>
        public void Knock(float e, float delay = 0) => board.Strike(e * 4e-8f, 0.002f, delay);

        /// <summary>Someone else's breath, through the visor: barely there.</summary>
        public void Breathe(float phase, float exertion, float gain)
        {
            float q = Math.Abs(BreathRecipe.Flow(phase, exertion));
            breath.Set(480 + 250 * q, gain > 0 ? Voice.WattsForSpl(16f + 21f * exertion) * q * q * q * gain * gain : 0);
        }
        public void Quiet() { cloth.p[Noise.Watts] = crinkle.p[Grains.Watts] = breath.p[Noise.Watts] = 0; }
    }

    /// <summary>The command device: rubber-domed buttons and a piezo buzzer in a plastic case (a 12 mm disc: loud near its 2.7 kHz
    /// resonance; the case adds a little box). Levels at 1 m.</summary>
    public sealed class DeviceRecipe
    {
        readonly Synth s; readonly Orders tone; readonly Body shell, dome;
        public DeviceRecipe(Synth synth, int part)
        {
            s = synth;
            shell = s.AddBody(part, 0.1f, 910, 0.004f, 1f, 1580, 0.003f, 0.8f, 2710, 0.0035f, 0.9f, 4300, 0.0015f, 0.3f);
            dome = s.AddBody(part, 0.25f, 1150, 0.0022f, 1f, 2100, 0.0015f, 0.8f, 3700, 0.0009f, 0.4f);
            tone = s.AddOrders(part, 0, 0, 1, 1f, 2, 0.05f, 3, 0.11f, 5, 0.02f); s.Through(tone, shell, 0.35f); tone.glide = 0.0035f;     // a square wave through the disc
        }
        /// <summary>The dome collapses, and springs back when let go.</summary>
        public void Key() { shell.Hit(0.6e-9f, 0.0007f); dome.Hit(2e-9f, 0.0003f); dome.Hit(0.8e-9f, 0.0004f, 0.07f + 0.03f * s.Rand01()); }
        public void Tone(float hz, float db) => tone.Set(hz, hz > 0 ? Voice.WattsForSpl(db) : 0);
    }
}
