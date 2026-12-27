using System;
using SimFlake.Audio;
using UnityEngine;

/// <summary>The boot recipe on every ground: walking, running, crouching and a landing, heard from the head (1.65 m up).</summary>
static class StepsRig
{
    static void Main(string[] a)
    {
        const int SR = 48000, B = 240;
        foreach (BootRecipe.Kind k in Enum.GetValues(typeof(BootRecipe.Kind)))
            foreach (var gait in new[] { "walk", "run", "crouch", "land" })
            {
                float grain = k == BootRecipe.Kind.Sand ? 0.0003f : k == BootRecipe.Kind.Gravel ? 0.012f : k == BootRecipe.Kind.Rock ? 0 : 0.003f, depth = k == BootRecipe.Kind.Sand ? 0.018f : 0.002f;
                float speed = gait == "walk" ? 1.4f : gait == "run" ? 3.2f : gait == "crouch" ? 0.7f : 0, T = gait == "walk" ? 0.55f : gait == "run" ? 0.36f : 0.75f;
                var m = new Mixer(); m.ear.hard = k == BootRecipe.Kind.Rock ? 1 : k == BootRecipe.Kind.Sand ? 0.15f : 0.6f;
                var e = new Emitter[2]; var r = new BootRecipe[2];
                for (int i = 0; i < 2; i++) { var s = new Synth(20 + i); r[i] = new BootRecipe(s, 0, i == 0 ? 0.98f : 1.03f); e[i] = new Emitter(s) { groundY = 0 }; m.Add(e[i]); }
                float sec = gait == "land" ? 1.6f : 5; int N = (int)(sec * SR / B); var L = new float[N * B]; var R = new float[N * B]; var l = new float[B]; var rr = new float[B]; int n = 0;
                for (int i = 0; i < N; i++)
                {
                    float t = i * B / (float)SR; m.ear.pos = new Vector3(0, 1.65f, speed * t);
                    if (gait == "land") { if (n < 2 && t >= 0.3f + 0.025f * n) { e[n].pos = new Vector3(n * 0.2f - 0.1f, 0.03f, 0.1f); e[n].Snap(); r[n].Step(k, grain, depth * 2, 2150, 2.8f, 0.5f, true); n++; } }
                    else if (t >= 0.2f + n * T) { int f = n & 1; e[f].pos = new Vector3(f == 0 ? -0.1f : 0.1f, 0.03f, speed * t + 0.25f); e[f].Snap(); r[f].Step(k, grain, depth, gait == "run" ? 2200 : 1180, gait == "walk" ? 0.4f : gait == "run" ? 1.05f : 0.22f, gait == "walk" ? 0.65f : gait == "run" ? 0.26f : 0.95f); n++; }
                    m.Render(l, rr, B, SR); l.CopyTo(L, i * B); rr.CopyTo(R, i * B);
                }
                Wav.Write(a[0] + $"/step_{k}_{gait}.wav".ToLowerInvariant(), L, R);
                double pk = 0; for (int i = 0; i + 2400 < L.Length; i += 480) pk = Math.Max(pk, Wav.Spl(Wav.Rms(L, i, i + 2400)));
                Console.WriteLine($"{k,-7} {gait,-7} loudest 50 ms {pk:0.0} dB SPL, cost {m.CostMs:0.0} ms/s");
            }
    }
}
