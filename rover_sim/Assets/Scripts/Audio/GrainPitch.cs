using System;

namespace SimFlake.Audio
{
    /// <summary>What pitch loose grains and stones make, from contact mechanics. Tyres, boots, the gripper.</summary>
    public static class GrainPitch
    {
        /// <summary>Young's modulus of rubber (Pa) from its Shore A hardness (Gent). Shore 40: 1.7 MPa.</summary>
        public static float RubberModulus(float shoreA)
        {
            float s = Math.Min(Math.Max(shoreA, 10f), 90f);
            return 0.0981f * (56f + 7.62336f * s) / (0.137505f * (254f - 2.54f * s)) * 1e6f;
        }

        /// <summary>
        /// Pitch of a grain pressed by rubber (tread, boot sole): 1 / the Hertz contact time t = 2.87 (m^2 / (R E*^2 v))^(1/5) of a quartz-density
        /// sphere of diameter <paramref name="d"/> (m) on a rubber flat met at <paramref name="vn"/> m/s. 3 mm on Shore 40 at 0.1 m/s: 0.8 ms = 1.2 kHz;
        /// 12 mm: 310 Hz. A bright tick would need a contact a hundred times stiffer.
        /// </summary>
        public static float RubberClickHz(float d, float shoreA, float vn)
        {
            float E = RubberModulus(shoreA) / 0.75f, a = Math.Max(d, 1e-4f) * 0.5f, m = 2650f * 4.18879f * a * a * a;
            float tc = 2.87f * (float)Math.Pow(m * m / (a * E * E * Math.Max(vn, 1e-3f)), 0.2);
            return Math.Min(Math.Max(1f / tc, 150f), 2500f);
        }

        /// <summary>Stone knocking on stone (or steel): small ones high and short, big ones lower (10 mm: 3 kHz).</summary>
        public static float GrainHz(float d) => Math.Min(Math.Max(3000f * (float)Math.Sqrt(0.01f / Math.Max(d, 1e-4f)), 600f), 7500f);

        /// <summary>Share of separate clicks the ear hears as noise: none below ~600 a second, all above ~3000.</summary>
        public static float Blur(float rate) => Math.Min(Math.Max((rate - 600f) / 2400f, 0f), 1f);
    }
}
