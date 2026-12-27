using System;

namespace SimFlake.Audio
{
    /// <summary>
    /// The desert's wind, a gust function of time only (every listener and test gets the same), m/s at head height. Slow weather (minutes), gusts
    /// of 5-20 s that come up faster than they die, and flutter within them. Direction wanders +-35 degrees. Calm 2-3 m/s with gusts to 5-6 in
    /// clear weather, about half as much again under clouds (estimates, a quiet day in the Utah desert). There is no other wind in the
    /// sim: nothing is blown about by it.
    /// </summary>
    public static class WindModel
    {
        static float Hash(int i, int k) { uint h = (uint)i * 374761393u + (uint)k * 668265263u; h = (h ^ (h >> 13)) * 1274126177u; return ((h ^ (h >> 16)) & 0xFFFFFF) / 16777216f; }
        static float Smooth(double t, int k) { int i = (int)Math.Floor(t); float u = (float)(t - i); u = u * u * (3 - 2 * u); return Hash(i, k) + (Hash(i + 1, k) - Hash(i, k)) * u; }

        public static float Speed(double t, float strength = 1)
        {
            float slow = 0.75f + 0.5f * Smooth(t / 47, 1), gust = 0;
            for (int k = 0; k < 2; k++)                                      // two gusts in the air at a time, each ~14 s, up in 2-4 s, down in 6-9
            {
                double u = t / 14 + 0.5 * k; int i = (int)Math.Floor(u); float x = (float)(u - i), size = Hash(i, 10 + k); size = Math.Max(0, size - 0.35f) / 0.65f;
                gust += size * (x < 0.25f ? (float)(0.5 - 0.5 * Math.Cos(Math.PI * x / 0.25)) : (float)Math.Pow(1 - (x - 0.25f) / 0.75f, 1.6));
            }
            float flutter = 1 + 0.22f * (Smooth(t * 1.7, 3) - 0.5f) + 0.12f * (Smooth(t * 4.1, 4) - 0.5f);
            return strength * (2.0f * slow + 3.6f * gust) * flutter;
        }
        /// <summary>Where it blows from, degrees (compass, 0 = +z).</summary>
        public static float From(double t) => 230 + 70 * (Smooth(t / 31, 5) - 0.5f) + 24 * (Smooth(t / 5.3, 6) - 0.5f);
    }

    /// <summary>
    /// Wind in one ear: the air tumbling over the head (its noise is what one hears of wind, not the wind itself): mostly below 200 Hz, pressure as
    /// the speed squared (above 4 m/s only as the speed: it must stay a background), the pitch rising with it; a little rush over the ground and brush; above ~7 m/s a thin whistle at the helmet's rim. In the
    /// closed helmet only a dull shudder of the bowl gets through. Pressures at the ear, set low on purpose: ~30 dB in a breeze, ~38 in a gust, so
    /// that a rover (55-60) is never covered.
    /// </summary>
    public sealed class WindRecipe
    {
        readonly Noise rumble, rush, whistle;
        public WindRecipe(Synth s, int part)
        {
            rumble = s.AddNoise(part, 95, 0.35f, 240).Swell(0.55f, 2.6f); rush = s.AddNoise(part, 420, 0.35f, 850).Swell(0.35f, 1.7f); whistle = s.AddNoise(part, 900, 7f, 2200).Swell(0.6f, 1.1f);
            rumble.glide = rush.glide = 0.12f; whistle.glide = 0.25f;
        }
        /// <param name="u">m/s, the air past this head</param>
        /// <param name="shelter">0 open .. 1 indoors</param>
        public void Blow(float u, float helmet, float shelter)
        {
            u = Math.Max(u, 0); float open = 1 - Math.Min(Math.Max(shelter, 0), 1), p = (u < 4 ? u * u : 4 * u) / 9f * open, h = Math.Min(helmet / 0.6f, 1);       // 1 at 3 m/s
            rumble.Set(70 + 9 * u, Voice.WattsForSpl(31.5f - 4 * h) * p * p, 0.35f, (170 + 26 * u) * (1 - 0.25f * h));
            rush.Set(330 + 38 * u, Voice.WattsForSpl(27f - 7 * h) * p * p, 0.35f, (700 + 60 * u) * (1 - 0.35f * h));
            float over = Math.Max(0, u - 6.5f); whistle.Set(620 + 55 * u, open * Voice.WattsForSpl(17f) * over * over * Math.Min(1, 0.3f + h));
        }
    }
}
