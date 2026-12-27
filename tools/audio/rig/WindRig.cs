using System;
using SimFlake.Audio;
using UnityEngine;

/// <summary>Wind at the two ears: 40 s standing, then running in the helmet; prints the speed.</summary>
static class WindRig
{
    static void Main(string[] a)
    {
        const int SR = 48000, B = 800; string d = a[0] + "/";
        foreach (var c in new[] { "stand", "run_helmet" })
        {
            var m = new Mixer(); var w = new WindRecipe[2]; var em = new Emitter[2];
            for (int i = 0; i < 2; i++) { var s = new Synth(90 + i); w[i] = new WindRecipe(s, 10); em[i] = new Emitter(s) { inside = true, insideL = i == 0 ? 1 : 0.12f, insideR = i == 0 ? 0.12f : 1 }; m.Add(em[i]); }
            int N = 40 * SR / B; var L = new float[N * B]; var R = new float[N * B]; var l = new float[B]; var r = new float[B]; float mn = 99, mx = 0, mean = 0;
            for (int i = 0; i < N; i++)
            {
                double t = 100 + i * (double)B / SR; float u = WindModel.Speed(t); mn = Math.Min(mn, u); mx = Math.Max(mx, u); mean += u / N; if (c != "stand") u = (float)Math.Sqrt(u * u + 3.2 * 3.2);
                float yaw = (WindModel.From(t) - 250) / 57.3f; w[0].Blow(u * (1 - 0.12f * (float)Math.Sin(yaw + 0.8)), c == "stand" ? 0 : 0.6f, 0); w[1].Blow(u * (1 + 0.12f * (float)Math.Sin(yaw + 0.8)), c == "stand" ? 0 : 0.6f, 0);
                m.Render(l, r, B, SR); l.CopyTo(L, i * B); r.CopyTo(R, i * B);
            }
            Wav.Write(d + $"wind_{c}.wav", L, R); double lo = 200, hi = 0; for (int i = 0; i + SR < L.Length; i += SR) { double x = Wav.Spl(Wav.Rms(L, i, i + SR)); lo = Math.Min(lo, x); hi = Math.Max(hi, x); }
            Console.WriteLine($"wind_{c}: wind {mn:0.0}..{mx:0.0} m/s (mean {mean:0.0}), left ear {lo:0.0}..{hi:0.0} dB SPL per second, {m.CostMs:0.0} ms/s");
        }
    }
}
