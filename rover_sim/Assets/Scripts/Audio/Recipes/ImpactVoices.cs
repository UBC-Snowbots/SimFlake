using System;
using System.Collections.Generic;

namespace SimFlake.Audio
{
    /// <summary>What things are made of, as far as a knock can tell.</summary>
    public enum Stuff : byte { Steel, Aluminium, Sheet, Brass, Glass, Plastic, Wood, Rubber, Foam, Fabric, Concrete, Rock, Dirt, Sand, Gravel }

    /// <summary>
    /// The physics of a knock, from handbook numbers: how long two things touch (Hertz) and the frequencies plain shapes ring at. Pure C#.
    /// </summary>
    public static class Ring
    {
        /// <summary>Contact modulus of one side (Pa, plane strain). Steel, aluminium, brass, glass, concrete: handbook. A thin sheet gives
        /// way as a whole, foam and fabric crush, soil: estimates from the contact times they lead to.</summary>
        static readonly float[] E = { 2.2e11f, 7.6e10f, 1.5e9f, 1.1e11f, 7e10f, 2.8e9f, 1.2e9f, 1.5e7f, 5e5f, 3e6f, 3e10f, 4e10f, 3e7f, 6e6f, 6e7f };
        public static float Contact(Stuff a, Stuff b) => 1f / (1f / E[(int)a] + 1f / E[(int)b]);
        /// <summary>Time (s) a body of mass m (kg) and local radius R (m) stays in contact, hitting at v (m/s) (Hertz, exact for spheres).</summary>
        public static float Time(float m, float R, float eStar, float v) =>
            Math.Min(0.02f, 2.87f * (float)Math.Pow((double)m * m / (R * (double)eStar * eStar * Math.Max(v, 0.03f)), 0.2));

        /// <summary>Share of what a small thing's surface does at f that gets away as sound: a <paramref name="size"/> m across dipole.</summary>
        public static float Radiation(float f, float size) { float ka = 2 * (float)Math.PI * f / 343f * size * 0.5f; return ka * ka / (1 + ka * ka); }

        static readonly float[] BarRatio = { 1f, 2.757f, 5.404f, 8.933f, 13.34f, 18.64f, 24.81f, 31.87f };
        /// <summary>A free bar's bending modes. c = sqrt(E / rho) (m/s): 5100 steel and aluminium, 3400 brass, 5500 glass, 1700 plastic. <paramref name="loss"/>:
        /// what it loses per radian (steel alone 2e-4, held or lying on something 5e-3 .. 0.05).</summary>
        public static float[] Bar(float c, float length, float thick, float loss, int n = 6, float gain = 1)
        {
            var m = new List<float>();
            for (int i = 0; i < Math.Min(n, BarRatio.Length); i++)
            {
                float f = 1.028f * thick / (length * length) * c * BarRatio[i]; if (f > 16000) break;
                m.Add(f); m.Add(Decay(f, loss)); m.Add(gain * (float)Math.Sqrt(Radiation(f, 2 * thick + 0.15f * length)));
            }
            return m.ToArray();
        }

        /// <summary>A flat sheet a x b x h (m) held at its edges: its lowest <paramref name="n"/> modes over 40 Hz. Neighbouring fields of a sheet move against each other, so
        /// only modes with odd counts both ways push much air, and slow ones little (sound goes with the acceleration).</summary>
        public static float[] Plate(float c, float a, float b, float h, float loss, int n, float gain = 1, float upTo = 9000)
        {
            var l = new List<(float f, float g)>();
            for (int i = 1; i <= 14; i++) for (int k = 1; k <= 14; k++)
            {
                float f = 0.4534f * c * h * (i * i / (a * a) + k * k / (b * b)); if (f < 40 || f > upTo) continue;
                l.Add((f, (i % 2 == 1 && k % 2 == 1 ? 1f : 0.45f) * f * f / (f * f + 350f * 350f) / (float)Math.Sqrt(Math.Sqrt(i * k))));
            }
            l.Sort((x, y) => x.f.CompareTo(y.f));
            // more than n: every other one of the upper ones, they lie closer than an ear can tell
            var m = new List<float>(); float step = Math.Max(1f, l.Count / (float)n), at = 0; float last = 0;
            while ((int)at < l.Count && m.Count < 3 * n)
            {
                var q = l[(int)at]; at += step * (0.5f + at / l.Count); if ((int)at < 1) at = 1;
                if (q.f < last * 1.02f) continue; last = q.f;
                m.Add(q.f); m.Add(Decay(q.f, loss)); m.Add(gain * q.g);
            }
            return m.ToArray();
        }

        /// <summary>Time a mode takes to fall to 1/e of its amplitude, at most a quarter of a second (things lie on or hang from something).</summary>
        public static float Decay(float f, float loss) => Math.Min(0.25f, 1f / ((float)Math.PI * f * Math.Max(loss, 1e-4f)));

        /// <summary>Every mode a few per cent off, always the same for the same seed: no two alike.</summary>
        public static float[] Own(float[] modes, int seed, float by = 0.03f)
        {
            var r = new Synth(seed + 77); var m = (float[])modes.Clone();
            for (int i = 0; i < m.Length; i += 3) { m[i] *= 1 + by * r.RandPm(); m[i + 1] *= 1 + 0.25f * r.RandPm(); m[i + 2] *= 1 + 0.25f * r.RandPm(); }
            return m;
        }
        public static float[] Join(params float[][] a) { var l = new List<float>(); foreach (var x in a) l.AddRange(x); return l.ToArray(); }
    }

    /// <summary>
    /// The other side of a knock: the ground, the floor or the panel that was hit answers too, and that answer is what makes a sound
    /// belong to a place. A voice is made the first time its kind of surface is hit. Shares of the impact energy: estimates (the ISO tapping
    /// machine, steel hammers on concrete, radiates 1.5-5e-4 of its power in all; sheet metal radiates far better, soil far worse).
    /// </summary>
    public sealed class StruckVoices
    {
        readonly Synth s; readonly int part;
        Body slab, sheet, block, ground; Puff thud; Grains grit;
        /// <summary>The sheet that rings when <see cref="Stuff.Sheet"/> or metal is hit: size (m) and thickness of a panel of the thing it belongs to.</summary>
        public float panelA = 0.62f, panelB = 0.44f, panelH = 0.0016f;
        public StruckVoices(Synth s, int part) { this.s = s; this.part = part; }

        public static bool Loose(Stuff x) => x == Stuff.Dirt || x == Stuff.Sand || x == Stuff.Gravel;

        /// <param name="tc">contact time, s</param><param name="grain">m, the ground's grains (0 = none)</param>
        public void Hit(Stuff on, float joules, float tc, float grain = 0, float delay = 0)
        {
            if (joules < 1e-6f) return;
            switch (on)
            {
                case Stuff.Concrete: case Stuff.Rock:
                    if (slab == null) slab = s.AddBody(part, 0.35f, 155, 0.010f, 0.3f, 290, 0.007f, 0.6f, 520, 0.005f, 0.9f, 910, 0.0034f, 1, 1650, 0.0022f, 0.9f, 2900, 0.0013f, 0.7f);
                    slab.Strike(joules * 6e-5f, tc, delay);
                    if (joules > 0.02f) Grit(joules * 1.5e-6f, Math.Min(40, 6 + 30 * joules), 0.05f, 4200, delay + 0.002f);         // dust and crumbs jumping
                    break;
                case Stuff.Dirt: case Stuff.Sand: case Stuff.Gravel:
                {
                    if (ground == null) ground = s.AddBody(part, 0.6f, 84, 0.012f, 0.8f, 142, 0.010f, 1, 245, 0.007f, 0.9f, 430, 0.0045f, 0.5f, 760, 0.003f, 0.25f);
                    if (thud == null) thud = s.AddPuff(part, 0.6f);
                    ground.Strike(joules * (on == Stuff.Sand ? 1e-5f : 3e-5f), Math.Max(tc, 0.0025f), delay);
                    thud.Blow(joules * (on == Stuff.Sand ? 1.5e-5f : 1.2e-5f), 0.0025f, on == Stuff.Sand ? 0.022f : 0.014f, on == Stuff.Sand ? 420 : 300, 140, delay);
                    float d = grain > 0 ? grain : on == Stuff.Gravel ? 0.012f : on == Stuff.Sand ? 0.0004f : 0.003f;
                    if (d >= 0.001f) Grit(joules * (on == Stuff.Gravel ? 1.5e-5f : 3e-6f), Math.Min(60, 8 + 60 * joules), on == Stuff.Gravel ? 0.09f : 0.05f, GrainHz(d), delay + 0.003f);
                    else Grit(joules * 1.5e-6f, Math.Min(120, 30 + 90 * joules), 0.06f, 2600, delay + 0.004f);
                    break;
                }
                case Stuff.Steel: case Stuff.Aluminium: case Stuff.Sheet: case Stuff.Brass:
                    if (sheet == null) sheet = s.AddBody(part, 0.1f, Ring.Plate(5300, panelA, panelB, panelH, 0.035f, 14));
                    sheet.Strike(joules * 4e-4f, tc, delay);
                    break;
                case Stuff.Plastic: case Stuff.Wood: case Stuff.Glass:
                    if (block == null) block = s.AddBody(part, 0.25f, 190, 0.012f, 0.8f, 410, 0.008f, 1, 860, 0.005f, 0.8f, 1700, 0.0025f, 0.5f, 3300, 0.0012f, 0.3f);
                    block.Strike(joules * 3e-4f, tc, delay);
                    break;
            }
        }

        void Grit(float joules, float n, float seconds, float hz, float delay)
        {
            if (grit == null) grit = s.AddGrains(part, 0.6f, 1.1f);
            grit.Shower(joules, n, seconds, hz, delay);
        }

        /// <summary>Pitch (Hz) of stones of this size (m) knocking on each other or on something hard: 1 / their contact time (Hertz, at a walking
        /// pace), about 10 kHz for 3 mm, 2.6 kHz for 12 mm, 1 kHz for 30 mm; the finest are grit against grit, not ringing over 5 kHz.</summary>
        public static float GrainHz(float d) => Math.Max(500, Math.Min(5000, 31f / Math.Max(d, 1e-4f)));
    }

    /// <summary>
    /// A loose thing that gets knocked, dropped and dragged: its own body (one or more: a hammer's head doesn't ring like its grip), and
    /// whatever it lands on (<see cref="StruckVoices"/>). A hit rings the modes its contact time reaches, so the same tool clangs on concrete, clacks on
    /// plastic and only thuds in sand, without a word about it here.
    /// </summary>
    public sealed class ImpactVoices
    {
        public readonly Synth synth; public readonly StruckVoices struck;
        readonly int part; readonly Body[] own; readonly float[] eff; Grains rattle, scratch; Noise rub;
        /// <summary>Local radius of what touches first, m (an edge, a corner).</summary>
        public float radius = 0.004f;
        public ImpactVoices(Synth s, int part, float efficiency, params float[][] bodies)
        {
            synth = s; this.part = part; own = new Body[bodies.Length]; eff = new float[bodies.Length]; struck = new StruckVoices(s, part);
            for (int i = 0; i < own.Length; i++) { own[i] = s.AddBody(part, 0.04f, bodies[i]); eff[i] = efficiency; }
        }
        public void Efficiency(int body, float e) => eff[body] = e;
        public Body Own(int i) => own[i];

        /// <summary>Loose bits on it (arms, rings, soil in a tube) that rattle after a knock: how many hits, what pitch, share of the energy.</summary>
        public void Clutter(float hz, float cycles, float share) { rattle = synth.AddGrains(part, 0.6f, cycles); clutterHz = hz; clutter = share; }
        float clutterHz, clutter;

        /// <summary>An impact that took <paramref name="joules"/> out of the motion of <paramref name="mass"/> kg at <paramref name="speed"/> m/s.</summary>
        public float Hit(int body, float joules, float mass, float speed, Stuff mine, Stuff other, float grain = 0, float delay = 0, float spot = -1)
        {
            float tc = Ring.Time(mass, radius, Ring.Contact(mine, other), speed);
            own[body].Strike(joules * eff[body], tc, delay, spot);
            // hard on hard is never one clean contact: the rough faces click against each other first, much shorter (a twelfth of the energy, estimate)
            if (tc < 5e-4f) own[body].Strike(joules * eff[body] * 0.08f, tc * 0.25f, delay, spot);
            struck.Hit(other, joules, tc, grain, delay);
            if (rattle != null && joules > 2e-5f) rattle.Shower(joules * clutter, 6 + Math.Min(24, 100 * joules), 0.07f, clutterHz, delay + 0.004f);
            return tc;
        }

        /// <summary>Sliding: <paramref name="watts"/> of friction at <paramref name="speed"/> m/s. Hard on hard: the tips of the rough surfaces (about 1 mm apart) knock the body;
        /// on soil: the ground's own hush; rubber or cloth: a dull rub. 0 W stops it.</summary>
        public void Slide(int body, float watts, float speed, Stuff mine, Stuff other)
        {
            if (watts <= 0 && rub == null) return;
            if (rub == null)
            {
                scratch = synth.AddGrains(part, 0.5f, 0.9f); synth.Through(scratch, own[body], 0.4f);
                rub = synth.AddNoise(part, 900, 0.5f, 2000); rub.Swell(0.35f, 11);
            }
            bool soft = mine >= Stuff.Rubber && mine <= Stuff.Fabric || other >= Stuff.Rubber && other <= Stuff.Fabric, loose = StruckVoices.Loose(other);
            float w = soft ? watts * 2e-6f : loose ? watts * 3e-6f : watts * 1.5e-4f, hard = soft || loose ? 0.05f : 0.75f, f = soft ? 500 : loose ? 1000 : 1700;
            scratch.Set(Math.Min(2400, Math.Max(60, speed / 0.0008f)), w * hard, loose ? 1800 : 3200, 0.5f);
            float hz = f * (0.7f + 0.6f * Math.Min(1, speed / 0.4f)); rub.Set(hz, w * (1 - hard), 0.5f, hz * 1.8f);
        }
    }
}
