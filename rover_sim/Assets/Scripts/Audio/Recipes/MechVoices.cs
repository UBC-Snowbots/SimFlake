using System;

namespace SimFlake.Audio
{
    /// <summary>
    /// A small mechanism on a panel: switches, latches, locks, slides. What you hear of them is a few parts of a gram to a few hundred
    /// grams hitting their stops (<see cref="part"/>: short, 1.5-8 kHz) and, underneath, the panel they are screwed to answering
    /// (<see cref="mount"/>, 60-1500 Hz). Without that answer a switch sounds like a toy. Snap-through mechanisms make two knocks: the
    /// contact or cam letting go, then landing on the other side. Pure C#; the energies come from the mechanism's own springs and speeds.
    /// </summary>
    public sealed class MechVoices
    {
        public enum Kind { Button, Toggle, Cover, Selector, Knob, Valve, Lock, Drawer, Latch, Door, Lid, Wing, Coupling }
        public readonly Synth synth; public readonly Kind kind;
        public readonly Body part, mount; Noise rub; Grains roll;
        /// <summary>Shares of a knock's energy radiated by the part itself and by what it is mounted on, if the knock were infinitely sharp (estimates, set
        /// so that a panel switch peaks at 60-70 dB at 1 m).</summary>
        readonly float effPart, effMount, effRub;
        readonly int menu; readonly Synth rnd;

        /// <param name="seed">two switches of one kind are not quite the same</param>
        /// <param name="mountModes">what it is screwed to; null = the usual one of its kind</param>
        public MechVoices(Synth s, int menuPart, Kind k, int seed, float[] mountModes = null)
        {
            synth = s; kind = k; menu = menuPart; rnd = new Synth(seed * 31 + 5);
            float[] m, p = mountModes; float click = 0.06f;
            // a panel of the lander: 1.6 mm sheet between its frame's bars
            float[] Panel() => Ring.Plate(5300, 0.28f, 0.21f, 0.0016f, 0.07f, 12);
            switch (k)
            {
                case Kind.Button:       // plastic cap on a steel spring, a contact block behind
                    m = new[] { 1350, 0.0022f, 0.7f, 2150, 0.0016f, 1, 3300, 0.0011f, 0.9f, 4700, 0.0008f, 0.6f, 6900, 0.0005f, 0.35f }; effPart = 3e-6f; effMount = 6e-6f; break;
                case Kind.Toggle:       // steel lever in a brass bushing
                    m = new[] { 1750, 0.0030f, 0.7f, 2750, 0.0026f, 1, 4150, 0.0018f, 0.9f, 5900, 0.0013f, 0.7f, 8300, 0.0008f, 0.4f, 11200, 0.0005f, 0.2f }; effPart = 3e-7f; effMount = 5e-7f; break;
                case Kind.Cover:        // a thin plastic hood
                    m = new[] { 720, 0.0042f, 0.8f, 1180, 0.0034f, 1, 1900, 0.0024f, 0.9f, 2900, 0.0015f, 0.6f, 4600, 0.0009f, 0.35f }; effPart = 5e-6f; effMount = 4e-6f; break;
                case Kind.Selector:     // a detent roller falling into its notch, heavier than a toggle
                    m = new[] { 980, 0.0036f, 0.8f, 1620, 0.0028f, 1, 2500, 0.0020f, 0.8f, 3900, 0.0012f, 0.5f, 6200, 0.0007f, 0.25f }; effPart = 2.5e-6f; effMount = 5e-6f; break;
                case Kind.Knob:
                    m = new[] { 1200, 0.0020f, 0.8f, 2100, 0.0014f, 1, 3600, 0.0009f, 0.6f }; effPart = 4e-6f; effMount = 6e-6f; break;
                case Kind.Valve:        // a flat steel bar on a stem, the ball valve and its pipe
                    m = Ring.Join(Ring.Bar(5100, 0.13f, 0.003f, 0.012f, 5), new[] { 640, 0.018f, 0.5f, 1420, 0.010f, 0.4f, 2650, 0.006f, 0.3f }); effPart = 5e-6f; effMount = 6e-6f;
                    p = p ?? new[] { 138, 0.045f, 0.6f, 265, 0.038f, 0.8f, 430, 0.028f, 0.8f, 742, 0.018f, 0.7f, 1210, 0.011f, 0.5f, 1980, 0.006f, 0.3f }; break;
                case Kind.Lock:         // brass pins and a zinc body behind the panel, a steel cam
                    m = new[] { 2350, 0.0032f, 0.8f, 3700, 0.0026f, 1, 5200, 0.0019f, 0.8f, 7400, 0.0012f, 0.5f, 9900, 0.0008f, 0.3f }; effPart = 4e-6f; effMount = 8e-6f; break;
                case Kind.Drawer:       // the stops of the ball slides, the box round them
                    m = new[] { 830, 0.012f, 0.7f, 1540, 0.008f, 1, 2380, 0.006f, 0.8f, 3950, 0.0035f, 0.5f, 6100, 0.002f, 0.25f }; effPart = 4e-6f; effMount = 1.5e-5f;
                    p = p ?? Ring.Plate(5300, 0.42f, 0.36f, 0.002f, 0.05f, 13); break;
                case Kind.Latch:        // a zinc plated steel bar, 11 cm
                    m = Ring.Join(Ring.Bar(5100, 0.112f, 0.006f, 0.010f, 4), new[] { 1150, 0.010f, 0.6f, 2650, 0.006f, 0.6f }); effPart = 1.5e-5f; effMount = 2e-5f; break;
                case Kind.Door:
                    m = new[] { 960, 0.010f, 0.6f, 1850, 0.006f, 0.8f, 3400, 0.003f, 0.5f }; effPart = 4e-6f; effMount = 4e-5f;
                    p = p ?? Ring.Plate(5300, 0.385f, 0.287f, 0.002f, 0.03f, 14); break;
                case Kind.Lid:          // the cache: a folded sheet lid on a small sheet box with foam in it
                    m = new[] { 1240, 0.007f, 0.8f, 2300, 0.005f, 0.8f, 4100, 0.003f, 0.5f }; effPart = 2e-5f; effMount = 3e-5f;
                    p = p ?? Ring.Join(Ring.Plate(5300, 0.23f, 0.13f, 0.002f, 0.06f, 9), new[] { 185, 0.016f, 0.3f }); break;
                case Kind.Wing:         // a plastic wing on a steel cam
                    m = new[] { 1050, 0.0030f, 0.9f, 1780, 0.0024f, 1, 2950, 0.0016f, 0.7f, 4800, 0.0010f, 0.4f }; effPart = 3e-6f; effMount = 1.2e-5f;
                    p = p ?? Ring.Plate(5300, 0.23f, 0.13f, 0.002f, 0.06f, 9); break;
                default:                // the hose coupling: glass filled plastic on plastic, a short pipe behind
                    m = new[] { 540, 0.006f, 0.7f, 960, 0.0045f, 1, 1530, 0.003f, 0.8f, 2600, 0.0018f, 0.5f }; effPart = 1.5e-5f; effMount = 1.2e-5f; break;
            }
            effRub = k == Kind.Drawer ? 5e-7f : k == Kind.Knob ? 1e-6f : k == Kind.Wing ? 3e-7f : k == Kind.Valve ? 5e-8f : 1.5e-7f;       // rubbing (greased, PTFE, plastic) is quiet
            part = s.AddBody(menuPart, click, Ring.Own(m, seed)); mount = s.AddBody(menuPart, 0.12f, Ring.Own(p ?? Panel(), seed + 9, 0.02f));
        }

        /// <summary>One part landing on a stop with <paramref name="joules"/>; contact time <paramref name="tc"/> s (steel on steel 0.05 ms, plastic 0.2 ms, a rubber
        /// buffer 2 ms).</summary>
        public void Knock(float joules, float tc, float delay = 0, float mountShare = 1)
        {
            if (joules < 1e-8f) return;
            float j = joules * (0.8f + 0.4f * rnd.Rand01());
            part.Strike(j * effPart, tc, delay, 0.5f + 0.2f * rnd.RandPm());
            // the panel feels the push through the part's own give: longer
            mount.Strike(j * effMount * mountShare, tc * 2 + 0.00015f, delay + 0.0001f, 0.37f + 0.05f * rnd.RandPm());
        }

        /// <summary>A snap-through: something lets go, <paramref name="flight"/> s later it lands on the other side.</summary>
        public void Snap(float joules, float tc, float flight, float first = 0.25f)
        {
            float f = flight * (0.85f + 0.3f * rnd.Rand01());
            Knock(joules * first, tc * 0.8f, 0, 0.4f); Knock(joules * (1 - first), tc, f); Knock(joules * 0.05f, tc, f * 1.0f + 0.004f + 0.003f * rnd.Rand01(), 0.5f);     // and a last small bounce
        }

        /// <summary>Parts rubbing or rolling on each other: <paramref name="watts"/> of friction, heard mostly through the mount. 0 stops it.</summary>
        public void Rub(float watts, float hz, float swell = 0.3f)
        {
            if (rub == null) { if (watts <= 0) return; rub = synth.AddNoise(menu, hz, 0.6f, hz * 2); synth.Through(rub, mount, 0.5f); rub.Swell(swell, 13); rub.glide = 0.02f; }
            if (watts < 1e-5f) watts = 0;
            rub.Set(hz, watts * effRub, 0.6f, hz * 2);
        }

        /// <summary>Balls rolling in a slide (or teeth passing): <paramref name="rate"/> small knocks a second carrying <paramref name="watts"/> of sound.</summary>
        public void Roll(float rate, float watts, float hz)
        {
            if (roll == null) { if (watts <= 0) return; roll = synth.AddGrains(menu, 0.5f, 1.4f); synth.Through(roll, mount, 0.45f); }
            roll.Set(rate, watts, hz, 0.4f);
        }
    }

    /// <summary>
    /// A keyboard with click-jacket switches. Down: the jacket is thrown onto the housing (a hard plastic tick, then the leaf slapping back about a
    /// millisecond later), the stem lands on the housing's floor (the clack), the keycap rings over it, the plate and the case answer from
    /// below (the thock), the spring pings, a long key's wire rattles in its clips. Up: the jacket dragged back, the stem against the top.
    /// Each key sits at its own place on the plate and has its own cap (<see cref="Voice"/> spots): its sound is its own and stays so.
    /// </summary>
    public sealed class KeyboardVoices
    {
        readonly Body jacket, stem, plate, wire, spring, table; readonly Body[] cap = new Body[3]; readonly Synth rnd = new Synth(4711);
        /// <summary>f (Hz), decay (ms), gain triples of the switch (KeySwitchSpec): the jacket's click and the stem on its housing.</summary>
        public KeyboardVoices(Synth s, int part, float[] clickModes, float[] stemModes, float pingHz, float pingMs, bool onPanel)
        {
            jacket = s.AddBody(part, 0.05f, Ring.Join(clickModes, new[] { 3150, 0.0009f, 0.6f, 5650, 0.0006f, 0.7f, 9600, 0.0003f, 0.35f, 1480, 0.0016f, 0.3f }));
            stem = s.AddBody(part, 0.06f, Ring.Join(stemModes, new[] { 1750, 0.0021f, 0.7f, 3450, 0.0013f, 0.6f, 6400, 0.0006f, 0.25f }));
            // ABS caps, hollow: 1 - 1.5u, 1.75 - 2.75u, the space bar (bigger = lower; from published spectra of typing, estimates)
            cap[0] = s.AddBody(part, 0, 1320, 0.0040f, 0.8f, 1690, 0.0034f, 1, 2480, 0.0022f, 0.6f, 3900, 0.0012f, 0.3f);
            cap[1] = s.AddBody(part, 0, 930, 0.0050f, 0.9f, 1180, 0.0044f, 1, 1820, 0.0030f, 0.7f, 2900, 0.0016f, 0.35f);
            cap[2] = s.AddBody(part, 0, 415, 0.0085f, 0.9f, 585, 0.0070f, 1, 890, 0.0050f, 0.8f, 1450, 0.0030f, 0.5f, 2350, 0.0017f, 0.25f);
            // a 1.5 mm steel plate clipped into an ABS case, 355 x 125 mm: lots of short modes
            plate = s.AddBody(part, 0.1f, 212, 0.013f, 0.6f, 318, 0.011f, 0.8f, 436, 0.010f, 1, 571, 0.0085f, 0.9f, 742, 0.0070f, 0.8f, 968, 0.0056f, 0.6f, 1275, 0.0042f, 0.45f, 1610, 0.0032f, 0.3f);
            spring = s.AddBody(part, 0, pingHz, pingMs * 0.001f, 1, pingHz * 0.62f, pingMs * 0.0013f, 0.6f, pingHz * 1.41f, pingMs * 0.0006f, 0.4f);
            wire = s.AddBody(part, 0, 1040, 0.0035f, 0.8f, 1920, 0.0024f, 1, 3150, 0.0016f, 0.7f, 5100, 0.0010f, 0.4f);
            // what it stands on: a sheet panel of the lander, or a bench top
            table = s.AddBody(part, 0.2f, onPanel ? Ring.Plate(5300, 0.45f, 0.35f, 0.002f, 0.07f, 8) : new[] { 118, 0.020f, 0.9f, 205, 0.015f, 1, 340, 0.010f, 0.7f, 610, 0.006f, 0.4f });
        }

        /// <param name="joules">sound energy (J): the event's energy x its efficiency</param><param name="place">0..1, which key: its own mix of modes</param>
        /// <param name="along">0..1, where along the board</param>
        public void Click(float joules, float place, float along, bool up)
        {
            float j = joules * (0.85f + 0.3f * rnd.Rand01()), at = Near(place);
            float gap = (up ? 0.0021f : 0.0014f) * (0.8f + 0.4f * rnd.Rand01());
            j *= 1.7f; jacket.Hit(j * (up ? 0.55f : 0.62f), 4e-5f, 0, at); jacket.Hit(j * (up ? 0.25f : 0.18f), 7e-5f, gap, at + 0.21f);
            plate.Hit(j * 0.05f, 0.00015f, 0.0001f, along); if (!up) table.Hit(j * 0.005f, 0.0005f, 0.0002f, along);
        }

        public void Land(float joules, float place, float along, int size, bool stabilised, bool bottom, float ping, float rattle)
        {
            float j = joules * (0.85f + 0.3f * rnd.Rand01()), at = Near(place), tc = (bottom ? 0.00013f : 0.00009f) * (0.9f + 0.2f * rnd.Rand01());
            j *= 1.7f; float rest = 1 - ping - (stabilised ? rattle : 0);
            stem.Hit(j * rest * (bottom ? 0.46f : 0.50f), tc, 0, at);
            cap[size].Hit(j * rest * (bottom ? 0.56f : 0.52f), tc * 1.2f, 0.00015f, at + 0.13f);
            plate.Hit(j * rest * (bottom ? 0.16f : 0.09f), tc * 1.5f, 0.0002f, along);
            table.Hit(j * rest * (bottom ? 0.022f : 0.006f), 0.0006f, 0.0004f, along);
            spring.Hit(j * ping * 0.5f, 5e-5f, 0.0006f, at);
            if (!stabilised) return;
            // the wire slaps in its two clips, one side, then the other, then both a little
            float t = 0.0007f; for (int i = 0; i < 4; i++) { wire.Hit(j * rattle * (i == 0 ? 0.45f : i == 1 ? 0.3f : 0.125f), 0.00012f, t, rnd.Rand01()); t += 0.0015f + 0.0035f * rnd.Rand01(); }
        }
        float Near(float place) { float v = place + 0.02f * rnd.RandPm(); return v - (float)Math.Floor(v); }
    }
}
