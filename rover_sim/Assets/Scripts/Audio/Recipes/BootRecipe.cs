using System;

namespace SimFlake.Audio
{
    /// <summary>
    /// One boot step, numbers in, sound out (no Unity objects: tools/audio/rig renders it). A step is not one noise but three moments:
    ///   - the heel lands: the boot (a rubber sole under a hollow shaft with a foot in it) thuds at 80-300 Hz; how much of the upper modes
    ///     it starts, and how hard the lugs tap, follows from how long the contact takes (rock 1-2 ms, sand 12 ms);
    ///   - the foot rolls over: the ball of the foot comes down (walking ~0.11 s later, running almost at once) and the ground takes the
    ///     whole weight: grains and stones rearrange under it;
    ///   - the toes push off: a scuff backwards, throwing a little of what lies there.
    /// The ground answers in its own way: sand flows (two soft hushes, deeper prints lower and longer), a crust breaks (a dry thud with
    /// a short crunch in it), gravel stones shift against each other (small ones many, big ones few and lower), rock and slabs give
    /// nothing back but the tap. Energies scale with the kinetic energy of the foot (1/2 m v^2) and the load; the fractions that become
    /// sound are estimates, set so that steps are 45-60 dB at the ear.
    /// </summary>
    public sealed class BootRecipe
    {
        public enum Kind { Rock, Crust, Clay, Gravel, Sand }

        readonly Synth s; readonly Body boot, lugs; readonly Puff flow, scuff; readonly Grains fine, stones;
        readonly float size;      // this boot's own pitch (left and right are never quite the same)

        public BootRecipe(Synth synth, int part, float size = 1f)
        {
            s = synth; this.size = size;
            boot = s.AddBody(part, 0.45f, 74, 0.016f, 1f, 121, 0.014f, 0.9f, 196, 0.010f, 0.7f, 318, 0.007f, 0.45f, 540, 0.0045f, 0.3f, 890, 0.003f, 0.2f);
            lugs = s.AddBody(part, 0.12f, 430, 0.0045f, 1f, 790, 0.003f, 0.8f, 1280, 0.0022f, 0.6f, 2050, 0.0014f, 0.4f, 3300, 0.0009f, 0.22f);
            flow = s.AddPuff(part, 0.45f); scuff = s.AddPuff(part, 0.6f);
            fine = s.AddGrains(part, 0.65f, 0.9f); stones = s.AddGrains(part, 0.5f, 1.8f);
        }

        /// <param name="v">m/s the foot comes down at: ~0.4 walking, ~1 running, a jump's landing speed</param>
        /// <param name="load">N, peak load on the foot</param>
        /// <param name="depth">m, how deep the print is</param>
        /// <param name="grain">m, size of the loose particles</param>
        /// <param name="stance">s, how long the foot stays down (walking ~0.6, running ~0.25)</param>
        /// <param name="landing">both feet at once, from a jump: no roll-over, no push-off</param>
        public void Step(Kind k, float grain, float depth, float load, float v, float stance, bool landing = false)
        {
            float R() => s.Rand01(); float Vary(float a) => 1f + a * s.RandPm();
            v = Math.Min(Math.Max(v, 0.08f), 6f);
            float w = Math.Min(Math.Max(load / 1000f, 0.3f), 4f);
            // the foot and shank (1.5 kg) hit; landing, more of the leg does, but the knees give way
            float hit = 0.5f * 1.5f * v * v; if (landing) hit = 0.5f * 0.45f * (float)Math.Pow(v, 1.4f);
            // what the weight does to the ground: grows with the load and how briskly it comes on
            float work = w * (v < 1.3f ? 1.9f * (float)Math.Pow(v, 1.3) : 2.67f + 0.55f * (Math.Min(v, 3.5f) - 1.3f)) * Vary(0.2f);
            float ball = landing ? 0.012f + 0.02f * R() : Math.Min(0.19f, 0.18f * stance) * Vary(0.12f);
            float off = Math.Min(0.42f * stance, 0.30f) * Vary(0.1f);
            float push = landing ? 0 : (0.35f + 0.45f * Math.Min(v, 1.5f)) * Vary(0.45f);        // some steps scuff, some hardly
            boot.p[Body.Scale] = size * Vary(0.05f) * (k == Kind.Sand ? 0.85f : 1f); lugs.p[Body.Scale] = size * Vary(0.07f);
            float dull = landing ? 1.3f : 1f / (float)Math.Pow(Math.Max(v, 0.2f) / 0.4f, 0.2f);                    // Hertz: slower = longer contact
            float slow = Math.Min(1.8f, Math.Max(0.6f, stance / 0.6f));

            switch (k)
            {
                case Kind.Rock:
                    boot.Strike(hit * 0.9e-6f, 0.0032f * dull);
                    lugs.Strike(hit * 1.3e-6f, 0.0009f * dull, 0.001f);
                    lugs.Strike(hit * 1.0e-6f * Vary(0.4f), 0.0012f * dull, ball);
                    boot.Strike(hit * 0.25e-6f, 0.006f * dull, ball);
                    scuff.Blow(work * 1.0e-7f, 0.012f, 0.03f * slow, 1500, 1100, ball * 0.3f);              // rolling over grit
                    fine.Shower(work * 0.3e-7f, 5 + 5 * R(), 0.08f, 1700);
                    if (push > 0) scuff.Blow(push * w * 1.7e-7f, 0.02f, 0.032f * slow, 1300, 1900, off);
                    break;
                case Kind.Crust:
                    boot.Strike(hit * 0.6e-6f, 0.0045f * dull);
                    lugs.Strike(hit * 0.8e-6f, 0.0016f * dull, 0.001f);
                    boot.Strike(hit * 0.22e-6f, 0.008f * dull, ball);
                    flow.Blow(work * 1.6e-7f, 0.006f, 0.022f * slow, 950, 520);
                    flow.Blow(work * 1.5e-7f, 0.02f, 0.035f * slow, 800, 450, ball * 0.8f);
                    fine.Shower(work * 0.8e-7f, 14 + 10 * R(), 0.045f * slow, 1050);
                    fine.Shower(work * 0.7e-7f, 12 + 10 * R(), 0.07f * slow, 900, ball * 0.8f);
                    if (push > 0) { scuff.Blow(push * w * 0.9e-7f, 0.02f, 0.03f * slow, 1000, 1400, off); fine.Shower(push * w * 0.5e-7f, 8, 0.05f, 1200, off + 0.015f); }
                    break;
                case Kind.Clay:                                             // popcorn clay: a puffy crust of soft crumbs
                    boot.Strike(hit * 0.35e-6f, 0.008f * dull);
                    flow.Blow(work * 1.3e-7f, 0.014f, 0.035f * slow, 620, 360);
                    flow.Blow(work * 1.2e-7f, 0.03f, 0.05f * slow, 540, 320, ball * 0.7f);
                    fine.Shower(work * 0.6e-7f, 26 + 14 * R(), 0.07f * slow, 640);
                    fine.Shower(work * 0.6e-7f, 26 + 14 * R(), 0.10f * slow, 560, ball * 0.7f);
                    if (push > 0) scuff.Blow(push * w * 0.7e-7f, 0.025f, 0.035f * slow, 700, 950, off);
                    break;
                case Kind.Gravel:
                {
                    float big = Math.Min(1f, Math.Max(0f, (grain - 0.006f) / 0.024f));               // gravel 12 mm .. talus 30 mm
                    float fs = 1900f * (float)Math.Sqrt(0.012f / Math.Max(grain, 0.005f)), ff = 3000f;
                    boot.Strike(hit * 0.35e-6f, 0.005f * dull);
                    for (int i = 0; i < 2; i++)
                    {
                        float t = i == 0 ? 0 : ball * 0.75f, e = work * (i == 0 ? 0.8f : 1.1f), len = (i == 0 ? 0.075f : 0.15f) * slow;
                        flow.Blow(e * 1.3e-7f, i == 0 ? 0.008f : 0.03f, 0.03f * slow + 0.02f * i, 1250, 800, t);
                        stones.Shower(e * (2.6e-7f + 1.6e-7f * big), 22 - 8 * big + 10 * R(), len, fs, t);
                        fine.Shower(e * 2.2e-7f, 55 + 20 * R(), len * 1.1f, ff, t);
                    }
                    // a stone or two settling after the weight has gone
                    if (push > 0)
                    {
                        flow.Blow(push * w * 0.6e-7f, 0.02f, 0.04f, 1100, 1400, off);
                        stones.Shower(push * w * 1.3e-7f, 7 + 6 * R(), 0.09f, fs * 1.1f, off); fine.Shower(push * w * 0.6e-7f, 26, 0.12f, ff, off);
                    }
                    if (R() < 0.35f) stones.Shower(work * 0.08e-7f, 2, 0.05f, fs * 1.2f, off + 0.08f + 0.1f * R());
                    break;
                }
                default:                                                    // sand
                {
                    float deep = Math.Min(1f, Math.Max(depth, 0) / 0.03f), lo = 1f - 0.35f * deep;
                    boot.Strike(hit * 0.25e-6f, 0.013f * dull);
                    flow.Blow(work * 1.0e-7f, 0.022f, (0.035f + 0.02f * deep) * slow, 1000 * lo, 430 * lo);
                    flow.Blow(work * 1.25e-7f, 0.038f, (0.055f + 0.03f * deep) * slow, 780 * lo, 340 * lo, ball * 0.85f);
                    if (push > 0) scuff.Blow(push * w * 0.45e-7f, 0.03f, 0.05f * slow, 800, 1250, off);      // the toes throw a little back
                    break;
                }
            }
        }
    }
}
