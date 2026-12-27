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
        {   // through a body: a tone keeps its level on average over the pitches it slides through, a deep noise keeps its level (Colour, Rub)
            var modes = new[] { 165f, 0.03f, 0.5f, 440f, 0.012f, 0.8f, 900f, 0.006f, 1f, 1760f, 0.003f, 0.9f, 3500f, 0.0016f, 0.5f };
            var s = new Synth(12); var b = s.AddBody(0, 0.2f, modes); var v = s.AddOrders(0, 0, 0, 1, 1); s.Colour(v, b, 0.8f); var x = new float[SR * 8]; var blk = new float[Synth.Block];
            for (int k = 0; k + blk.Length <= x.Length; k += blk.Length) { v.Set(150 * (float)Math.Pow(33, k / (double)x.Length), 1e-6f); s.Render(blk, blk.Length, SR); blk.CopyTo(x, k); }
            Wav.Write(d + "colour.wav", x); Check("tone sweep through a body dB", Wav.Spl(Wav.Rms(x, 0)), spl, 1.5);
            foreach (var hz in new[] { 200f, 700f }) { s = new Synth(13); b = s.AddBody(0, 0.2f, modes); var q = s.AddNoise(0, hz, 0.5f, 2.2f * hz); s.Rub(q, b, 0.5f); q.Set(hz, 1e-6f); x = Mono(s, 6); Wav.Write(d + $"rub{hz}.wav", x); Check($"noise {hz} rubbing a body dB", Wav.Spl(Wav.Rms(x, SR)), spl, 1.5); }
        }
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
        {   // walking past a hum at 1.4 m/s with the positions stepping 60 times a second: how much flutter (sidebands at 60 Hz)?
            var m = new Mixer(); m.ear.pos = new Vector3(0, 1.6f, 0); var s = new Synth(12); var v = s.AddOrders(0, 0, 0, 1, 1); v.Set(2000, 1e-6f); var e = new Emitter(s); m.Add(e);
            int B = 800, N = 180; var L = new float[N * B]; var l = new float[B]; var r = new float[B];
            for (int k = 0; k < N; k++) { e.pos = new Vector3(2f + 1.4f * k * B / SR, 1.6f, 0); m.Render(l, r, B, SR); l.CopyTo(L, k * B); }
            double Line(double f) { double c = 0, q = 0; int a0 = SR, n = L.Length - a0; for (int i = 0; i < n; i++) { double w = 0.5 - 0.5 * Math.Cos(2 * Math.PI * i / n), p = 2 * Math.PI * f * i / SR; c += L[a0 + i] * Math.Cos(p) * w; q += L[a0 + i] * Math.Sin(p) * w; } return 10 * Math.Log10(c * c + q * q + 1e-30); }
            double f0 = 2000 * (1 - 1.4 / 343); Check("walking: 60 Hz flutter below the tone (dB)", Line(f0) - Math.Max(Line(f0 + 60), Line(f0 - 60)), 45, 15);
        }
        {   // a camera cut (3 m and a half turn) and a pause while a hum plays: no click (highest step between samples, against the hum's own)
            foreach (var what in new[] { "cut", "pause" })
            {
                var m = new Mixer(); m.ear.pos = new Vector3(0, 1.6f, 0); var s = new Synth(13); var v = s.AddOrders(0, 0, 0, 1, 1); v.Set(150, 1e-5f); m.Add(new Emitter(s) { pos = new Vector3(1.5f, 1, 1) });
                int n = SR; var L = new float[n]; var R = new float[n]; var l = new float[480]; var r = new float[480];
                for (int o = 0; o < n; o += 480) { if (o == SR / 2) { if (what == "cut") { m.ear.pos = new Vector3(-0.7f, 1.6f, -1); m.ear.right = Vector3.left; } else m.paused = true; } if (o == SR * 3 / 4) m.paused = false; m.Render(l, r, 480, SR); l.CopyTo(L, o); r.CopyTo(R, o); }
                Wav.Write(d + what + ".wav", L, R); double hf = 0, own = 0;
                for (int i = SR / 4; i < n - 3; i++) { double q = Math.Abs(L[i + 3] - 3 * L[i + 2] + 3 * L[i + 1] - L[i]); if (i < SR / 2 - 480) own = Math.Max(own, Math.Abs(L[i])); else hf = Math.Max(hf, q); }
                Check($"{what}: click (dB below the hum)", -20 * Math.Log10(hf / own + 1e-9), 70, 25);
            }
        }
        Console.WriteLine(bad == 0 ? "PASS" : $"{bad} FAILED"); Environment.Exit(bad == 0 ? 0 : 1);
    }
}
