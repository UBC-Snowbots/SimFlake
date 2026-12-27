using System;

namespace SimFlake.Audio
{
    /// <summary>
    /// Shots. The real thing is ~155 dB peak at the shooter's ear; the loudest this game can be is 86 dB (0.4 Pa = full scale), and a rover
    /// beside you is 60. So a shot's level is squeezed (<see cref="Ear"/>): 70 dB of real range into ~31, both for how loud it is and for how it falls
    /// off with distance (half as many dB per doubling). The power is told by the rest: a peak that just fills the range, a body of hot gas
    /// roaring on for tens of ms at nearly the same level, its pitch (a 12 gauge moves six times the powder of a .45: lower and longer), and
    /// the land answering.
    ///   - blast: the shock (a Friedlander pulse), then the hiss of the jet;
    ///   - roar: the gas ball breaking up, sliding down in pitch;
    ///   - boom: the low end of it, what one feels.
    /// Echoes come from the terrain itself (<see cref="Echo"/>, one per direction that has something to answer), the ground reflection and a hall's reverb
    /// from the mixer.
    /// </summary>
    public sealed class ShotRecipe
    {
        readonly Synth s; readonly Blast shock; readonly Puff jet, roar, boom; readonly Body gun;
        /// <summary>The loudest a shot gets at the ear (Pa peak): a little over full scale, for the limiter to round off.</summary>
        public const float EarPeakPa = 0.33f;

        public ShotRecipe(Synth synth, int part)
        {
            s = synth;
            shock = s.AddBlast(part); jet = s.AddPuff(part, 0.5f, 2f); roar = s.AddPuff(part, 0.4f, 2.5f); boom = s.AddPuff(part, 0.55f, 2.5f);     // pressed flat, like anything far too loud
            gun = s.AddBody(part, 0.1f, 2600, 0.006f, 0.8f, 4400, 0.010f, 1f, 5740, 0.008f, 0.5f, 6800, 0.003f, 0.4f);
        }

        /// <summary>Peak pressure (Pa) at an ear r metres away, for a gun this strong (1 = 12 gauge).</summary>
        public static float Ear(float r, float strength) => EarPeakPa * (float)Math.Pow(strength, 0.45) / (float)Math.Sqrt(Math.Max(r, 0.6f) / 0.6f);

        /// <param name="r">m, how far the listener is</param>
        public void Shotgun(float r) => Fire(Ear(r, 1f), r, 0.0011f, 0.065f, 1000, 190, 0.15f, 112, 54, 1f);
        /// <summary>A .45 from a 5 inch barrel: subsonic, a third of the energy, shorter and higher; the slide slams back and home inside it.</summary>
        public void Pistol(float r, float slideBack, float slideHome)
        {
            Fire(Ear(r, 0.55f), r, 0.0006f, 0.024f, 1350, 340, 0.055f, 185, 88, 0.6f);
            float g = 0.4f * Math.Max(r, 0.3f) / 0.6f;
            gun.Hit(1.2e-7f * g, 0.00018f, slideBack); gun.Hit(2.2e-7f * g, 0.0001f, slideHome);
        }

        void Fire(float ear, float r, float T, float tRoar, float f0, float f1, float tBoom, float b0, float b1, float low)
        {
            float V() => 1f + 0.12f * s.RandPm();
            float p1 = ear * Math.Max(r, 0.3f);                                      // at 1 m, before the mixer's 1/r
            shock.Fire(p1 * 0.7f * V(), T * V());
            float w = p1 * p1 * (float)(4 * Math.PI) / Voice.RhoC;                      // W of a steady noise with this RMS
            jet.Blow(w * 0.55f * 0.008f, 0.0002f, 0.008f * V(), 3600 * V(), 1700); jet.Blow(w * 0.03f * 0.03f, 0.004f, 0.03f, 1900, 900);
            roar.Blow(w * 0.20f * tRoar, 0.0012f, tRoar * V(), f0 * V(), f1);
            roar.Blow(w * 0.02f * tRoar * 3, 0.01f, tRoar * 3.2f, f1 * 1.8f, f1 * 0.7f);    // the smoke still boiling
            boom.Blow(w * 0.17f * low * tBoom, 0.004f, tBoom * V(), b0 * V(), b1);
        }

        /// <summary>Post on a source at the place that answers: a slope or a wall <paramref name="d"/> m from the listener (the gun is r away). The gun's sound, there and back,
        /// smeared over the slope's depth and with its highs gone.</summary>
        public static void Echo(Puff p, float strength, float r, float d, float hard, float lateBy)
        {
            float ear = Ear(r, strength) * (0.05f + 0.20f * hard) * (float)Math.Pow(40f / Math.Max(d, 15f), 0.75);
            float p1 = ear * Math.Max(d, 1f), w = p1 * p1 * (float)(4 * Math.PI) / Voice.RhoC, len = 0.025f + 0.0006f * d, f = 620f / (1 + d / 160f) * (strength < 0.8f ? 1.35f : 1f);
            p.Blow(w * len, 0.006f + d * 0.00016f, len, f, f * 0.5f, lateBy);
            p.Blow(w * 0.12f * len * 2, 0.03f + d * 0.0003f, len * 2.4f, f * 0.6f, f * 0.35f, lateBy + len);
        }

        /// <summary>Indoors: what the walls and roof get of it (the mixer's reverb only hears the squeezed shot, so its tail would be as many dB
        /// too low as the peak was pressed down). Post on a source a few metres up.</summary>
        public static void Hall(Puff p, float strength, float d)
        {
            float ear = Ear(0.6f, strength) * 0.62f, p1 = ear * Math.Max(d, 1f), w = p1 * p1 * (float)(4 * Math.PI) / Voice.RhoC;
            p.Blow(w * 0.017f, 0.006f, 0.06f, 800, 260, d / 343f); p.Blow(w * 0.014f, 0.02f, 0.12f, 280, 95, d / 343f);
        }

        /// <summary>The whole land rumbling back: no direction, long.</summary>
        public static void Roll(Puff p, float strength, float r, float d)
        {
            float ear = Ear(r, strength) * 0.028f, p1 = ear * Math.Max(d, 1f), w = p1 * p1 * (float)(4 * Math.PI) / Voice.RhoC;
            p.Blow(w * 0.5f, 0.12f, 0.5f, 260, 110, 0.10f); p.Blow(w * 0.35f, 0.5f, 0.9f, 150, 75, 0.45f);
        }
    }

    /// <summary>
    /// The guns' parts knocking on each other. Each part rings with its own bending modes (from its shape: <c>claude/sound-model.md</c>), held in
    /// gloved hands (short), started by hits with their own contact times (steel on steel ~0.1 ms: bright, plastic or a palm ~1 ms: dull),
    /// several small ones in a row the way latches, sears and rims really go. Levels at 1 m: actions 60-72 dB peak-ish, reload parts below.
    /// </summary>
    public sealed class GunRecipe
    {
        readonly Synth s;
        readonly Body barrel, receiver, small, slide, frame, magazine, spring, wood; readonly Puff rub; readonly Grains loose;
        public enum Gun { Double, Pump, Pistol }

        public GunRecipe(Synth synth, int part, Gun g)
        {
            s = synth;
            // free-free steel tubes: f_n = (beta_n L)^2 / (2 pi L^2) sqrt(E I / rho A). Sawn-off double 0.36 m; Mossberg 0.47 m; .45 barrel 128 mm
            barrel = g == Gun.Double ? s.AddBody(part, 0.1f, 1000, 0.020f, 0.7f, 1032, 0.018f, 0.55f, 2750, 0.015f, 0.8f, 2815, 0.013f, 0.7f, 5400, 0.008f, 0.5f, 8700, 0.004f, 0.25f)
                   : g == Gun.Pump ? s.AddBody(part, 0.1f, 560, 0.018f, 0.5f, 1550, 0.016f, 0.7f, 3000, 0.011f, 0.6f, 4950, 0.007f, 0.4f)
                   : s.AddBody(part, 0.05f, 5740, 0.010f, 1f, 11900, 0.004f, 0.3f);
            // the pump's aluminium receiver (a box of 3 mm walls), the double's steel action, the pistol's frame in the hand
            receiver = g == Gun.Pump ? s.AddBody(part, 0.25f, 390, 0.006f, 0.5f, 920, 0.007f, 0.7f, 2200, 0.009f, 1f, 4100, 0.006f, 0.75f, 6300, 0.004f, 0.45f)
                     : g == Gun.Double ? s.AddBody(part, 0.3f, 310, 0.007f, 0.7f, 740, 0.006f, 0.8f, 1800, 0.005f, 0.7f, 3900, 0.0035f, 0.5f)
                     : s.AddBody(part, 0.25f, 480, 0.005f, 0.6f, 1150, 0.005f, 0.7f, 2600, 0.006f, 0.9f, 6800, 0.003f, 0.35f);
            // levers, latches, extractors, sears
            small = s.AddBody(part, 0.15f, 1720, 0.0035f, 0.5f, 3300, 0.005f, 1f, 5100, 0.004f, 0.6f, 7900, 0.0025f, 0.3f);
            // the slide: a steel box beam 0.19 m long
            slide = s.AddBody(part, 0.15f, 2150, 0.006f, 0.5f, 4400, 0.013f, 1f, 4470, 0.011f, 0.7f, 7300, 0.006f, 0.3f, 12050, 0.004f, 0.2f);
            frame = s.AddBody(part, 0.4f, 240, 0.009f, 1f, 520, 0.007f, 0.8f, 1050, 0.004f, 0.4f);                 // gun and gloved hands together
            magazine = s.AddBody(part, 0.25f, 690, 0.006f, 0.6f, 1800, 0.009f, 1f, 3400, 0.006f, 0.6f, 5900, 0.0035f, 0.3f);
            spring = s.AddBody(part, 0, 380, 0.035f, 1f, 765, 0.025f, 0.6f, 1160, 0.018f, 0.4f, 1580, 0.012f, 0.3f);
            wood = s.AddBody(part, 0.45f, 210, 0.008f, 1f, 460, 0.006f, 0.8f, 980, 0.0035f, 0.45f, 1900, 0.002f, 0.2f);   // plastic / wood furniture
            rub = s.AddPuff(part, 0.7f); loose = s.AddGrains(part, 0.45f, 2.5f);
        }

        float V(float a) => 1f + a * s.RandPm();
        // joules (of sound) from the level a hit has at 1 m over its ~10 ms
        static float J(float db) => Voice.WattsForSpl(db) * 0.0025f;
        void Hit(Body b, float db, float tcMs, float at) => b.Hit(J(db) * V(0.25f), tcMs * 0.001f * V(0.15f), at * V(0.03f));
        void Slide(float db, float from, float to, float hz0, float hz1) { float d = to - from; rub.Blow(Voice.WattsForSpl(db) * d * 0.6f, d * 0.45f, d * 0.4f, hz0, hz1, from); }
        void New(float spread = 0.02f) { float k = V(spread); foreach (var b in new[] { barrel, receiver, small, slide, frame, magazine }) b.p[Body.Scale] = k; }

        // ---- double
        public void BreakOpen()
        {
            New(); Hit(small, 63, 0.12f, 0); Hit(receiver, 57, 0.28f, 0.004f);                         // top lever thrown over, the bolt leaves its bites
            Slide(48, 0.02f, 0.14f, 900, 1700); Hit(small, 52, 0.15f, 0.07f); Hit(small, 50, 0.15f, 0.095f);  // hinge, ejector rods coming up
            Hit(barrel, 63, 0.25f, 0.15f); Hit(receiver, 63, 0.49f, 0.15f); Hit(frame, 55, 2f, 0.153f); Hit(barrel, 52, 0.4f, 0.19f);    // barrels reach their stop, and bounce
        }
        public void BreakClose()
        {
            New(); Slide(47, 0, 0.012f, 1500, 2200);
            Hit(barrel, 68, 0.18f, 0.001f); Hit(receiver, 69, 0.32f, 0.001f); Hit(frame, 60, 1.6f, 0.003f);            // breech face to face
            Hit(small, 66, 0.1f, 0.013f); Hit(receiver, 58, 0.21f, 0.014f); Hit(small, 55, 0.15f, 0.031f);           // the bolt snaps home, the lever swings back
        }
        public void EjectPop()
        {
            New(); Hit(small, 61, 0.1f, 0); Hit(spring, 44, 0.3f, 0.001f); Slide(55, 0.001f, 0.03f, 1300, 2400);   // ejector sears, hulls rasp out
            Hit(barrel, 50, 0.6f, 0.006f); Hit(barrel, 48, 0.6f, 0.011f); Hit(wood, 49, 0.9f, 0.018f);
        }
        public void ShellIn()
        {
            New(); Hit(wood, 45, 0.8f, 0); Slide(50, 0.003f, 0.062f, 1500, 800);                              // plastic hull down the chamber
            Hit(barrel, 54, 0.45f, 0.06f); Hit(receiver, 52, 0.56f, 0.061f); Hit(small, 47, 0.2f, 0.066f);           // the brass rim seats
        }

        // ---- pump
        public void RackBack()
        {
            New(); Hit(small, 61, 0.12f, 0.002f); Hit(receiver, 57, 0.35f, 0.005f);                              // the action unlocks
            Slide(58, 0.006f, 0.165f, 1100, 2100); loose.Shower(J(50), 9, 0.15f, 2300, 0.02f);                    // bars, bolt and carrier rattle down the rails
            Hit(small, 56, 0.15f, 0.085f); Hit(wood, 50, 0.8f, 0.12f);                                       // the shell stop lets the next one go
            Hit(receiver, 69, 0.21f, 0.17f); Hit(barrel, 59, 0.3f, 0.17f); Hit(frame, 60, 1.8f, 0.172f); Hit(wood, 62, 0.9f, 0.171f); Hit(receiver, 56, 0.28f, 0.195f);
        }
        public void RackForward()
        {
            New(); Hit(small, 57, 0.15f, 0.012f); Slide(58, 0.004f, 0.2f, 1400, 2300); loose.Shower(J(49), 8, 0.17f, 2300, 0.02f);
            Hit(wood, 51, 0.7f, 0.09f);                                                                  // the shell rides up the carrier into the chamber
            Hit(receiver, 71, 0.15f, 0.21f); Hit(barrel, 65, 0.22f, 0.21f); Hit(frame, 62, 1.6f, 0.212f); Hit(wood, 63, 0.9f, 0.211f);
            Hit(small, 64, 0.1f, 0.218f); Hit(small, 55, 0.15f, 0.236f);                                       // the lock drops into the barrel extension, the carrier falls
        }
        public void TubeLoad()
        {
            New(); Hit(small, 55, 0.2f, 0.01f); Hit(wood, 47, 0.9f, 0.012f); Slide(50, 0.012f, 0.12f, 700, 1300); // carrier pushed up, hull in the tube
            Hit(spring, 45, 0.6f, 0.03f); Hit(spring, 41, 0.6f, 0.08f);
            Hit(small, 63, 0.1f, 0.12f); Hit(receiver, 57, 0.24f, 0.121f); Hit(small, 51, 0.15f, 0.133f);           // the stop snaps behind the rim, the carrier drops back
        }

        // ---- pistol
        public void SlideBack()
        {
            New(); Hit(small, 56, 0.12f, 0.002f); Slide(53, 0.002f, 0.088f, 1500, 2700); Hit(barrel, 46, 0.2f, 0.008f);     // the barrel drops out of its lugs
            Hit(small, 55, 0.15f, 0.028f); Hit(small, 57, 0.12f, 0.046f); Hit(spring, 40, 0.5f, 0.05f);            // the hammer over half cock, then full
            Hit(slide, 60, 0.22f, 0.09f); Hit(receiver, 61, 0.35f, 0.09f); Hit(frame, 53, 1.5f, 0.092f);
        }
        /// <param name="k">1 = let go from all the way back, less when eased</param>
        public void SlideHome(float k)
        {
            float d = 20f * (float)Math.Log10(Math.Max(k, 0.05f));                                          // energy with the speed squared
            New(); Slide(48 + d, 0, 0.012f, 2000, 2600);
            Hit(slide, 68 + d, 0.11f / Math.Max(k, 0.3f), 0.001f); Hit(barrel, 61 + d, 0.12f, 0.001f); Hit(receiver, 67 + d, 0.35f, 0.0015f); Hit(frame, 58 + d, 1.3f, 0.003f);
            Hit(small, 58 + d * 0.5f, 0.1f, 0.006f); Hit(small, 49 + d * 0.5f, 0.15f, 0.021f);                     // disconnector, extractor over the rim
        }
        public void SlideLock() { New(); Hit(slide, 63, 0.2f, 0); Hit(receiver, 63, 0.28f, 0.0005f); Hit(frame, 54, 1.4f, 0.002f); Hit(small, 63, 0.12f, 0.002f); Hit(slide, 50, 0.25f, 0.017f); }
        public void MagOut()
        {
            New(); Hit(small, 60, 0.15f, 0); Hit(receiver, 51, 0.42f, 0.001f); Slide(50, 0.006f, 0.065f, 1500, 2300); Hit(magazine, 50, 0.4f, 0.012f); Hit(magazine, 47, 0.3f, 0.04f);
            loose.Shower(J(41), 4, 0.05f, 2600, 0.015f);                                                 // rounds shifting in it
        }
        public void MagIn()
        {
            New(); Hit(magazine, 53, 0.35f, 0); Hit(receiver, 48, 0.42f, 0.002f); Slide(50, 0.004f, 0.07f, 1300, 2100); Hit(magazine, 46, 0.3f, 0.032f);
            Hit(small, 63, 0.12f, 0.07f); Hit(receiver, 60, 0.28f, 0.0705f); Hit(magazine, 56, 0.5f, 0.071f); Hit(frame, 55, 2.2f, 0.074f);      // the catch, and the palm behind it
        }
        public void HammerCock() { New(); Hit(small, 55, 0.15f, 0); Hit(spring, 38, 0.6f, 0.01f); Hit(small, 54, 0.13f, 0.034f); Hit(small, 60, 0.11f, 0.055f); Hit(receiver, 49, 0.28f, 0.0555f); }
        public void HammerDrop() { New(); Hit(small, 64, 0.1f, 0); Hit(slide, 56, 0.13f, 0); Hit(receiver, 54, 0.24f, 0.0005f); }
        public void Click(float db = 54) { New(0.05f); Hit(small, db, 0.13f, 0); Hit(receiver, db - 8, 0.4f, 0.0008f); Hit(small, db - 9, 0.2f, 0.009f); }
    }

    /// <summary>
    /// Small things landing: a plastic hull (a hollow thock and its brass head), a .45 case (its thin wall rings: n = 2 at 5.6 kHz, n = 3 at
    /// ~16), a magazine (a steel box with springs in it). What they fall on decides how long the hit takes and how much bounces back: concrete
    /// and rock ~0.05-0.2 ms, a crust ~0.6, sand 3 ms, where only the grains give a little hush.
    /// </summary>
    public sealed class DropRecipe
    {
        readonly Synth s; readonly Body thing; readonly Puff soil; readonly Grains grit; readonly int kind;
        public DropRecipe(Synth synth, int part, int kind)
        {
            s = synth; this.kind = kind;
            thing = kind == 0 ? s.AddBody(part, 0.2f, 820, 0.0035f, 0.7f, 1700, 0.0045f, 1f, 2900, 0.003f, 0.6f, 5200, 0.003f, 0.3f, 7600, 0.002f, 0.15f)
                  : kind == 1 ? s.AddBody(part, 0.02f, 3150, 0.012f, 0.35f, 5600, 0.032f, 1f, 5690, 0.027f, 0.6f, 9200, 0.010f, 0.25f, 13800, 0.006f, 0.12f)
                  : s.AddBody(part, 0.25f, 520, 0.006f, 0.6f, 1130, 0.008f, 0.8f, 1800, 0.012f, 1f, 3400, 0.008f, 0.6f, 5900, 0.004f, 0.3f);
            soil = s.AddPuff(part, 0.6f); grit = s.AddGrains(part, 0.6f, 1f);
        }

        /// <param name="speed">m/s</param>
        /// <param name="ground">1 rock, concrete .. 0 loose sand</param>
        public void Land(float speed, float ground)
        {
            float v = Math.Min(speed, 6f), m = kind == 0 ? 0.008f : kind == 1 ? 0.006f : 0.09f, e = 0.5f * m * v * v;
            float soft = 1 - Math.Min(1, Math.Max(0, ground)), tc = (kind == 0 ? 0.00022f : kind == 1 ? 0.00006f : 0.0002f) * (float)Math.Pow(45, soft) * (float)Math.Pow(3 / Math.Max(v, 0.5f), 0.2);
            thing.p[Body.Scale] = 1 + 0.05f * s.RandPm();
            float eta = (kind == 0 ? 2.2e-6f : kind == 1 ? 4e-6f : 0.7e-6f) * (1 - 0.8f * soft);
            thing.Strike(e * eta, tc);
            if (ground > 0.6f) { thing.Strike(e * eta * 0.3f, tc * 1.3f, 0.018f + 0.03f * s.Rand01()); if (s.Rand01() < 0.6f) thing.Strike(e * eta * 0.1f, tc * 1.5f, 0.055f + 0.05f * s.Rand01()); }     // tumbles onto its other end
            soil.Blow(e * soft * 0.6e-6f, 0.004f, 0.018f, 1300 - 500 * soft, 700); if (soft > 0.1f && soft < 0.7f) grit.Shower(e * 0.25e-6f, 5, 0.04f, 2000);
        }
    }

    /// <summary>What a pellet, a bullet or a hammer does where it hits. Metal: a hard crack through the panel's or tube's modes (every hit its own
    /// pitch), sometimes the lead whining off. Ground: a dull slap with dirt thrown up and raining back. Rock: a crack and chips. A suit: a thud.</summary>
    public sealed class ImpactRecipe
    {
        public enum On { Metal, Soil, Rock, Suit }
        readonly Synth s; readonly Body plate, slap; readonly Puff dirt; readonly Grains chips;
        public ImpactRecipe(Synth synth, int part)
        {
            s = synth;
            plate = s.AddBody(part, 0.12f, 610, 0.016f, 0.6f, 1370, 0.02f, 0.9f, 2480, 0.017f, 1f, 3890, 0.012f, 0.7f, 5620, 0.007f, 0.4f, 8100, 0.004f, 0.2f);
            slap = s.AddBody(part, 0.5f, 145, 0.009f, 1f, 290, 0.007f, 0.8f, 620, 0.004f, 0.5f, 1300, 0.002f, 0.3f);
            dirt = s.AddPuff(part, 0.5f); chips = s.AddGrains(part, 0.6f, 1.2f);
        }
        /// <param name="db">level at 1 m of the hit itself</param>
        public void Hit(On on, float db, float delay)
        {
            float j = Voice.WattsForSpl(db) * 0.012f * (0.6f + 0.8f * s.Rand01());
            plate.p[Body.Scale] = 0.72f + 0.7f * s.Rand01(); slap.p[Body.Scale] = 0.85f + 0.3f * s.Rand01();
            switch (on)
            {
                case On.Metal: plate.Hit(j, 0.00008f, delay); slap.Hit(j * 0.35f, 0.0004f, delay); dirt.Blow(j * 0.25f, 0.0003f, 0.004f, 3000, 1800, delay); break;
                case On.Rock: slap.Hit(j * 0.5f, 0.0003f, delay); dirt.Blow(j * 0.6f, 0.0003f, 0.007f, 2600, 1100, delay); chips.Shower(j * 0.12f, 9, 0.25f, 2600, delay + 0.03f); break;
                case On.Suit: slap.Hit(j * 0.8f, 0.0015f, delay); dirt.Blow(j * 0.2f, 0.002f, 0.012f, 900, 500, delay); break;
                default: slap.Hit(j * 0.6f, 0.0012f, delay); dirt.Blow(j * 0.8f, 0.001f, 0.022f, 1000, 380, delay); chips.Shower(j * 0.1f, 14, 0.3f, 1300, delay + 0.06f); break;
            }
        }
    }

    /// <summary>A part dying: the short's bang (a small arc blast in a box), its case, arcs spitting on for half a second.</summary>
    public sealed class PopRecipe
    {
        readonly Synth s; readonly Blast arc; readonly Puff bang; readonly Body box; readonly Grains spit;
        public PopRecipe(Synth synth, int part)
        {
            s = synth; arc = s.AddBlast(part); bang = s.AddPuff(part, 0.5f);
            box = s.AddBody(part, 0.2f, 270, 0.018f, 1f, 610, 0.014f, 0.8f, 1290, 0.009f, 0.5f, 2700, 0.005f, 0.3f); spit = s.AddGrains(part, 0.5f, 1.4f);
        }
        public void Pop(float k)
        {
            float w = Voice.WattsForSpl(74) * k; arc.Fire(0.22f * (float)Math.Sqrt(k), 0.0005f);
            bang.Blow(w * 0.03f, 0.0004f, 0.028f, 1500, 380); bang.Blow(w * 0.012f, 0.02f, 0.16f, 420, 200, 0.02f); box.Hit(w * 0.012f, 0.0004f);
            for (int i = 0; i < 4; i++) { float t = 0.06f + 0.5f * s.Rand01() * s.Rand01(); spit.Shower(w * 0.0011f, 8, 0.035f, 2300, t); bang.Blow(w * 0.0012f, 0.001f, 0.012f, 2400, 1700, t); }
        }
    }
}
