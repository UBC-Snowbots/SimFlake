using System;
using SimFlake.Audio;
using UnityEngine;

/// <summary>Breathing in the helmet (rest, a run, recovering), the suit moving, falls, the command device.</summary>
static class SuitRig
{
    const int SR = 48000, B = 240;
    static void Render(string path, Mixer m, float sec, Action<float> each, float t0 = 0)
    {
        int N = (int)(sec * SR / B); var L = new float[N * B]; var R = new float[N * B]; var l = new float[B]; var r = new float[B]; double pk = 0;
        for (int i = 0; i < N; i++) { each(t0 + i * B / (float)SR); m.Render(l, r, B, SR); l.CopyTo(L, i * B); r.CopyTo(R, i * B); }
        for (int i = 0; i + 12000 < L.Length; i += 2400) pk = Math.Max(pk, Wav.Spl(Wav.Rms(L, i, i + 12000)));
        Wav.Write(path, L, R); Console.WriteLine($"{System.IO.Path.GetFileName(path),-22} mean {Wav.Spl(Wav.Rms(L)):0.0}, loudest 0.25 s {pk:0.0} dB SPL, {m.CostMs:0.0} ms/s");
    }
    static void Main(string[] a)
    {
        string d = a[0] + "/";
        foreach (var x in new[] { 0f, 0.4f, 1f })
        {
            var m = new Mixer(); var s = new Synth(31); var b = new BreathRecipe(s, 8); m.Add(new Emitter(s) { inside = true }); float ph = 0, rate = (13 + 31 * (float)(Math.Sqrt(x) * x * 0.8 + 0.2 * x)) / 60;
            Render(d + $"breath_{x * 100:0}.wav", m, 12, t => { ph += rate * B / SR; ph -= (float)Math.Floor(ph); b.Breathe(ph, x, 1, true); });
        }
        foreach (var g in new[] { "walk", "run" })
        {
            var m = new Mixer(); m.ear.pos = new Vector3(0, 1.65f, 0); m.ear.hard = 0.5f; var s = new Synth(32); var b = new SuitRecipe(s, 8); m.Add(new Emitter(s) { pos = new Vector3(0, 1.2f, -0.05f), groundY = 0 });
            float T = g == "walk" ? 0.55f : 0.36f, w = g == "walk" ? 5f : 12f; int n = 0;
            Render(d + $"suit_{g}.wav", m, 5, t => { b.Move(t < 0.3f ? 0 : w * (0.6f + 0.4f * (float)Math.Abs(Math.Sin(Math.PI * t / T))), 1); if (t > 0.3f + n * T) { b.Jolt(g == "walk" ? 0.4f : 1.05f, 1); n++; } });
        }
        {
            var m = new Mixer(); m.ear.pos = new Vector3(0, 1.65f, 0); m.ear.hard = 0.5f; var s = new Synth(33); var b = new SuitRecipe(s, 8); m.Add(new Emitter(s) { pos = new Vector3(0, 0.2f, 1.5f), groundY = 0 }); int n = 0;
            var ev = new (float, Action)[] { (0.2f, () => b.Fall(60, false)), (0.3f, () => b.Fall(25, false)), (0.42f, () => b.Fall(6, false)), (1.2f, () => b.Fall(60, true)), (1.33f, () => b.Fall(20, true)), (2f, () => b.Pat(1)), (2.6f, () => b.Pat(2)), (3.2f, () => b.Knock(1)) };
            Render(d + "falls_pats.wav", m, 4, t => { while (n < ev.Length && t >= ev[n].Item1) ev[n++].Item2(); });
        }
        {
            var m = new Mixer(); m.ear.pos = new Vector3(0, 1.65f, 0); var s = new Synth(34); var b = new DeviceRecipe(s, 8); m.Add(new Emitter(s) { pos = new Vector3(0.1f, 1.35f, 0.25f) }); int n = 0;
            Render(d + "device.wav", m, 2.5f, t => { if (n == 0 && t > 0.2f) { b.Key(); n++; } if (n == 1 && t > 1f) { b.Key(); n++; } float u = t - 1.04f; b.Tone(u < 0 ? 0 : u < 0.07f ? 2350 : u < 0.09f ? 0 : u < 0.2f ? 2790 : 0, 44); });
        }
    }
}
