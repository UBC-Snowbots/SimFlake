using System;
using System.Collections.Generic;

namespace SimFlake.Audio
{
    /// <summary>The rock pick hammer's own modes for a blow on its head, shank or grip: its bending modes come from a beam FE of its shape (<c>tools/props/hammer_modes.py</c>); this
    /// says how loud each is, for a knock at that part.</summary>
    public static class HammerVoices
    {
        /// <param name="modes">Hz, decay (ms), how much the mode moves at this part (0..1)</param><param name="part">0 head, 1 shank, 2 grip</param>
        public static float[] Modes((float hz, float ms, float shape)[] modes, int part)
        {
            var m = new List<float>();
            // a blow starts every mode at the speed (impulse x its motion there / mass); how much of that is heard: a 25 mm bar pushes little air when it moves slowly
            foreach (var q in modes) { if (q.shape < 0.02f) continue; m.Add(q.hz); m.Add(q.ms * 0.001f); m.Add(q.shape * (float)Math.Sqrt(Ring.Radiation(q.hz, 0.03f))); }
            // over the beam model's range: the head alone, a 170 x 24 mm bar (free-free bending 2.76 and 5.4 x its 4.4 kHz, squeezing along its length)
            if (part == 0) m.AddRange(new[] { 7350, 0.011f, 0.55f, 11600, 0.007f, 0.45f, 14700, 0.005f, 0.3f });
            return m.ToArray();
        }
    }

    /// <summary>Loose things of the task worlds, as they sound when they drop. Modes from their shapes (<see cref="Ring"/>), shares radiated: estimates.</summary>
    public sealed class Things
    {
        public string name; public float eff, mass, radius, clutter; public float[] modes; public Stuff stuff;
        /// <summary>Tubular key: brass, 5 mm barrel into a 20 x 20 x 2 mm bow, 46 mm long. Rings at 6 kHz and up: a tinkle.</summary>
        public static readonly Things Key = new Things { name = "key", eff = 1e-4f, mass = 0.011f, radius = 0.001f, stuff = Stuff.Brass,
            modes = Ring.Join(Ring.Bar(3400, 0.046f, 0.0036f, 0.004f, 3), new[] { 3850, 0.012f, 0.35f, 8900, 0.009f, 0.6f, 10900, 0.006f, 0.5f }) };
        /// <summary>Sample tube: 16 x 100 mm of 1.2 mm glass with 4 cm of soil in it (damps it) and a plastic cap.</summary>
        public static readonly Things Tube = new Things { name = "tube", eff = 8e-5f, mass = 0.025f, radius = 0.008f, stuff = Stuff.Glass,
            modes = Ring.Join(Ring.Bar(5500, 0.100f, 0.020f, 0.022f, 2, 0.8f), new[] { 2300, 0.0045f, 0.5f, 4350, 0.0040f, 0.9f, 5250, 0.0050f, 1, 6900, 0.0030f, 0.7f, 9200, 0.0020f, 0.4f }) };
        /// <summary>The cache: 2 mm aluminium box 230 x 130 x 150 with foam in it, a lid and a handle that rattle.</summary>
        public static readonly Things Cache = new Things { name = "cache", eff = 8e-5f, mass = 1.1f, radius = 0.003f, stuff = Stuff.Aluminium, clutter = 1900,
            modes = Ring.Join(Ring.Plate(5300, 0.23f, 0.15f, 0.002f, 0.035f, 7), Ring.Plate(5300, 0.15f, 0.13f, 0.002f, 0.035f, 5, 0.8f), new[] { 172, 0.020f, 0.5f }) };
        /// <summary>The hose's coupler: a thick plastic ring; its loose steel arms and pull rings jingle.</summary>
        public static readonly Things Coupler = new Things { name = "coupler", eff = 8e-5f, mass = 0.23f, radius = 0.004f, stuff = Stuff.Plastic, clutter = 4100,
            modes = new[] { 470, 0.0085f, 0.7f, 860, 0.0062f, 1, 1340, 0.0046f, 0.9f, 2150, 0.0030f, 0.6f, 3300, 0.0018f, 0.4f, 5000, 0.0010f, 0.2f } };
        /// <summary>A piece of the arm that came off: aluminium and a motor.</summary>
        public static readonly Things ArmPiece = new Things { name = "arm_piece", eff = 1.2e-4f, mass = 0.8f, radius = 0.004f, stuff = Stuff.Aluminium, clutter = 2300,
            modes = new[] { 265, 0.024f, 0.6f, 430, 0.020f, 0.9f, 690, 0.015f, 1, 1080, 0.011f, 0.9f, 1720, 0.008f, 0.8f, 2650, 0.005f, 0.6f, 4100, 0.003f, 0.4f, 6300, 0.0018f, 0.25f } };
        /// <summary>A stone 10 cm across; smaller ones are higher (<see cref="Body.Scale"/>). Rock knocking on rock: dry and short.</summary>
        public static readonly Things Stone = new Things { name = "stone", eff = 1.5e-4f, mass = 1.4f, radius = 0.01f, stuff = Stuff.Rock,
            modes = new[] { 640, 0.0035f, 0.3f, 1450, 0.0028f, 0.7f, 2350, 0.0024f, 1, 3700, 0.0018f, 0.8f, 5600, 0.0010f, 0.4f } };
        /// <summary>A link of the arm hitting something: a hollow aluminium box beam full of motor, screwed together: duller than a bare plate.</summary>
        public static readonly Things ArmLink = new Things { name = "arm_link", eff = 5e-5f, mass = 2, radius = 0.006f, stuff = Stuff.Aluminium, clutter = 1500,
            modes = new[] { 205, 0.020f, 0.7f, 360, 0.016f, 0.9f, 590, 0.012f, 1, 940, 0.0085f, 0.8f, 1500, 0.0055f, 0.6f, 2500, 0.0032f, 0.4f, 4000, 0.0018f, 0.25f } };
        public static readonly Things[] All = { Key, Tube, Cache, Coupler, ArmPiece, Stone, ArmLink };
    }
}
