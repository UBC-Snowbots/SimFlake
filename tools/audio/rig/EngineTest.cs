using System;
using SimFlake.Audio;
using UnityEngine;

/// <summary>Checks of the engine itself: every voice radiates the power / energy it was asked for, the ear paths behave.</summary>
static class EngineTest
{
    const int SR = 48000; static int bad;
    static void Check(string what, double got, double want, double tol) { bool ok = Math.Abs(got - want) <= tol; if (!ok) bad++; Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {what}: {got:0.00} (want {want:0.00} +-{tol})"); }
    static float[] Mono(Synth s, float sec) { int n = (int)(sec * SR); var o = new float[n]; var b = new float[Synth.Block]; for (int i = 0; i < n; i += Synth.Block) { int m = Math.Min(Synth.Block, n - i); s.Render(b, m, SR); Array.Copy(b, 0, o, i, m); } return o; }
    static double Joules(float[] x) { double e = 0; foreach (var v in x) e += (double)v * v / SR; return e * 4 * Math.PI / Voice.RhoC; }

    static void Main(string[] a)
    {
        string d = a[0] + "/"; double spl = Wav.Spl(Voice.NoiseRms(1e-6f));
        { var s = new Synth(3); var v = s.AddOrders(0, 0.25f, 0.002f, 12, 0.5f, 24, 0.25f, 36, 0.1f, 11, 0.08f, 13, 0.07f); v.Set(45, 1e-6f); var x = Mono(s, 4); Wav.Write(d + "orders.wav", x); Check("orders dB", Wav.Spl(Wav.Rms(x, SR)), spl, 0.7); }
        foreach (var hz in new[] { 60f, 700f, 5000f }) { var s = new Synth(4); var v = s.AddNoise(0, hz, 0.8f, hz * 1.5f); v.Set(hz, 1e-6f); var x = Mono(s, 6); Wav.Write(d + $"noise{hz}.wav", x); Check($"noise {hz} dB", Wav.Spl(Wav.Rms(x, SR)), spl, 0.7); }
        { var s = new Synth(5); var v = s.AddBody(0, 0.2f, 170, 0.12f, 1, 520, 0.08f, 0.7f, 1450, 0.04f, 0.4f, 3100, 0.02f, 0.25f, 4870, 0.012f, 0.15f); for (int i = 0; i < 12; i++) v.Hit(1e-7f, i < 6 ? 0.0002f : 0.002f, 0.2f + 0.4f * i); var x = Mono(s, 6); Wav.Write(d + "body_hits.wav", x); Check("body hits uJ", Joules(x) * 1e6, 1.2, 0.15); }
        { var s = new Synth(5); var v = s.AddTrainBody(0, 0.1f, 24, 0.4f, 550, 0.006f, 1, 1500, 0.003f, 0.5f); v.Train(31, 1e-6f, 0.0008f); var x = Mono(s, 6); Wav.Write(d + "body_train.wav", x); Check("train dB", Wav.Spl(Wav.Rms(x, SR)), spl, 2.5); }
        foreach (var rate in new[] { 20f, 200f, 2000f }) { var s = new Synth(6); var v = s.AddGrains(0, 0.6f, 1.2f); v.Set(rate, 1e-6f, 900, 0.5f); var x = Mono(s, 10); Wav.Write(d + $"grains{rate}.wav", x); Check($"grains {rate}/s dB", Wav.Spl(Wav.Rms(x, SR)), rate < 30 ? spl - 1.8 : spl, 2); }
        { var s = new Synth(7); var v = s.AddGrains(0, 0.7f, 1f); v.Shower(1e-6f, 80, 0.12f, 1200); var x = Mono(s, 1); Wav.Write(d + "shower.wav", x); Check("shower uJ", Joules(x) * 1e6, 1, 0.5); }
        { var s = new Synth(8); var v = s.AddPuff(0, 0.7f); for (int i = 0; i < 8; i++) v.Blow(1e-6f, 0.02f, 0.08f, 900, 300, i * 0.6f); var x = Mono(s, 5); Wav.Write(d + "puff.wav", x); Check("puff uJ", Joules(x) * 1e6, 8, 2.2); }
        { var s = new Synth(9); var v = s.AddBlast(0); v.Fire(0.3f, 0.002f, 0.1f); var x = Mono(s, 0.3f); Wav.Write(d + "blast.wav", x); float pk = 0; foreach (var q in x) pk = Math.Max(pk, q); Check("blast peak Pa", pk, 0.3, 0.02); }
        {   // ears: a source passing by at 10 m/s, 2 m away, 0.3 m over hard ground; level, sides, cost
            var m = new Mixer(); m.ear.pos = new Vector3(0, 1.6f, 0); m.ear.hard = 1; var s = new Synth(10); var v = s.AddNoise(0, 1500, 0.4f); v.Set(1500, 1e-6f); var o = s.AddOrders(0, 0, 0, 1, 1); o.Set(1000, 1e-6f);
            var e = new Emitter(s) { groundY = 0 }; m.Add(e); int B = 240, N = SR * 6 / B; var L = new float[N * B]; var R = new float[N * B]; var l = new float[B]; var r = new float[B];
            for (int k = 0; k < N; k++) { e.pos = new Vector3(-30 + 10f * k * B / SR, 0.3f, 2); m.Render(l, r, B, SR); l.CopyTo(L, k * B); r.CopyTo(R, k * B); }
            Wav.Write(d + "passby.wav", L, R); int h = SR / 2;
            Check("left louder before (dB)", Wav.Spl(Wav.Rms(L, h * 4, h * 5)) - Wav.Spl(Wav.Rms(R, h * 4, h * 5)), 6, 5);
            Check("right louder after (dB)", Wav.Spl(Wav.Rms(R, h * 7, h * 8)) - Wav.Spl(Wav.Rms(L, h * 7, h * 8)), 6, 5);
            Console.WriteLine($"     cost of one source {m.CostMs:0.0} ms per second of sound");
        }
        {   // a room: RT60
            var m = new Mixer { roomRt60 = 1.2f, roomAbsorption = 150, roomSize = 12 }; m.ear.pos = new Vector3(0, 1.6f, 0); var s = new Synth(11); var v = s.AddPuff(0, 0.5f); v.Blow(1e-5f, 0.001f, 0.01f, 1000); var e = new Emitter(s) { pos = new Vector3(3, 1, 3), groundY = 0 }; m.Add(e);
            int n = SR * 2; var L = new float[n]; var R = new float[n]; m.Render(L, R, n, SR); Wav.Write(d + "room.wav", L, R);
            double d1 = Wav.Spl(Wav.Rms(L, SR / 5, SR / 5 + 4800)), d2 = Wav.Spl(Wav.Rms(L, SR / 5 + 19200, SR / 5 + 24000)); Check("room decay over 0.4 s (dB)", d1 - d2, 20, 8);
        }
        Console.WriteLine(bad == 0 ? "PASS" : $"{bad} FAILED"); Environment.Exit(bad == 0 ? 0 : 1);
    }
}
