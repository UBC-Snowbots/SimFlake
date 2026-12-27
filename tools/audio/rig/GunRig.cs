using System;
using SimFlake.Audio;
using UnityEngine;

/// <summary>Shots (outdoors with echoes, in a hall, from afar, in the helmet) through the output limiter, every action, things landing.</summary>
static class GunRig
{
    const int SR = 48000, B = 240;
    static void Render(string path, Mixer m, float sec, Action<float> each)
    {
        int N = (int)(sec * SR / B); var L = new float[N * B]; var R = new float[N * B]; var l = new float[B]; var r = new float[B]; double pk = 0; var x = new float[2 * B]; var lim = new Limiter(); double red = 0;
        double under = 0;
        for (int i = 0; i < N; i++)
        {
            each(i * B / (float)SR); m.Render(l, r, B, SR);
            for (int k = 0; k < B; k++) { x[2 * k] = l[k] / 0.4f; x[2 * k + 1] = r[k] / 0.4f; }
            lim.Process(x, B, 2, SR); if (lim.LastReductionDb < -1) under += B / (double)SR;
            for (int k = 0; k < B; k++) { L[i * B + k] = x[2 * k] * 0.4f; R[i * B + k] = x[2 * k + 1] * 0.4f; }
        }
        red = lim.MaxReductionDb;
        for (int i = 0; i + 2400 < L.Length; i += 480) pk = Math.Max(pk, Wav.Spl(Wav.Rms(L, i, i + 2400)));
        double t60 = 0; for (int i = 0; i + 960 < L.Length; i += 960) if (Wav.Spl(Wav.Rms(L, i, i + 960)) > 50) t60 = i / (double)SR;
        Wav.Write(path, L, R); Console.WriteLine($"{System.IO.Path.GetFileName(path),-24} loudest 50 ms {pk:0.0} dB SPL, over 50 dB until {t60:0.00} s, limiter {red:0.0} dB (over 1 dB for {under * 1000:0} ms), {m.CostMs:0.0} ms/s");
    }
    static void Main(string[] a)
    {
        string d = a[0] + "/";
        foreach (var gun in new[] { "12ga", "45" })
            foreach (var where in new[] { "open", "hall", "far60" })
            {
                var m = new Mixer(); m.ear.pos = new Vector3(0, 1.65f, 0); m.ear.hard = 0.5f; if (where != "far60") m.ear.helmet = 0.6f;
                if (where == "hall") { m.roomRt60 = 1.9f; m.roomAbsorption = 450; m.roomSize = 20; m.ear.hard = 1; }
                float r = where == "far60" ? 60 : gun == "45" ? 0.55f : 0.75f; var s = new Synth(40); var shot = new ShotRecipe(s, 9); m.Add(new Emitter(s) { pos = new Vector3(0.12f, 1.5f, r), groundY = 0 });
                float st = gun == "45" ? 0.55f : 1; var echoes = new (Puff, Synth, Emitter, float)[4]; float[] ds = { 38, 72, 121, 205 }, az = { 60, -40, 150, -110 };
                for (int i = 0; i < 4; i++) { var es = new Synth(50 + i); var p = es.AddPuff(9, 0.4f); var em = new Emitter(es) { pos = new Vector3(ds[i] * (float)Math.Sin(az[i] / 57.3), 4, ds[i] * (float)Math.Cos(az[i] / 57.3)) }; echoes[i] = (p, es, em, ds[i]); if (where != "hall") m.Add(em); else if (i == 0) { em.pos = new Vector3(3, 5, 4); m.Add(em); } }
                bool done = false;
                Render(d + $"shot_{gun}_{where}.wav", m, 3.5f, t =>
                {
                    if (done || t < 0.1f) return; done = true;
                    if (gun == "45") shot.Pistol(r, 0.006f, 0.021f); else shot.Shotgun(r);
                    if (where != "hall") { foreach (var (p, es, em, dd) in echoes) ShotRecipe.Echo(p, st, r, dd, 0.5f, dd / 343f); ShotRecipe.Roll(echoes[0].Item1, st, r, 38); }
                    else ShotRecipe.Hall(echoes[0].Item1, st, 6);
                });
            }
        {
            var m = new Mixer(); m.ear.pos = new Vector3(0, 1.65f, 0); m.ear.hard = 0.5f; var gs = new GunRecipe[3]; for (int i = 0; i < 3; i++) { var s = new Synth(60 + i); gs[i] = new GunRecipe(s, 9, (GunRecipe.Gun)i); m.Add(new Emitter(s) { pos = new Vector3(0.1f, 1.35f, 0.35f), groundY = 0 }); }
            var ev = new Action[] { gs[0].BreakOpen, gs[0].EjectPop, gs[0].ShellIn, gs[0].BreakClose, gs[1].RackBack, gs[1].RackForward, gs[1].TubeLoad }; int n = 0;
            Render(d + "act_shotguns.wav", m, 7 * 0.6f, t => { if (n < ev.Length && t >= 0.1f + 0.6f * n) ev[n++](); });
            ev = new Action[] { gs[2].SlideBack, () => gs[2].SlideHome(1), gs[2].SlideLock, gs[2].MagOut, gs[2].MagIn, gs[2].HammerCock, gs[2].HammerDrop, () => gs[2].Click(), () => gs[2].SlideHome(0.3f) }; n = 0;
            Render(d + "act_pistol.wav", m, 9 * 0.5f, t => { if (n < ev.Length && t >= 0.1f + 0.5f * n) ev[n++](); });
        }
        {
            var m = new Mixer(); m.ear.pos = new Vector3(0, 1.65f, 0); m.ear.hard = 0.6f; var ds = new DropRecipe[3]; for (int i = 0; i < 3; i++) { var s = new Synth(70 + i); ds[i] = new DropRecipe(s, 9, i); m.Add(new Emitter(s) { pos = new Vector3(0.5f, 0.02f, 0.3f), groundY = 0 }); } int n = 0;
            Render(d + "drops.wav", m, 9 * 0.45f, t => { if (n < 9 && t >= 0.1f + 0.45f * n) { ds[n / 3].Land(3.5f, new[] { 1f, 0.7f, 0.1f }[n % 3]); n++; } });
        }
        {
            var m = new Mixer(); m.ear.pos = new Vector3(0, 1.65f, 0); m.ear.hard = 0.6f; var s = new Synth(80); var im = new ImpactRecipe(s, 9); var s2 = new Synth(81); var pop = new PopRecipe(s2, 4); m.Add(new Emitter(s) { pos = new Vector3(1, 0.5f, 5), groundY = 0 }); m.Add(new Emitter(s2) { pos = new Vector3(-1, 0.5f, 3), groundY = 0 }); int n = 0;
            Render(d + "impacts_pop.wav", m, 4, t => { if (n < 4 && t >= 0.1f + 0.5f * n) { for (int i = 0; i < (n == 3 ? 2 : 6); i++) im.Hit((ImpactRecipe.On)n, 76, 0.008f * i * i * 0.1f); n++; } if (n == 4 && t > 2.4f) { pop.Pop(1); n++; } });
        }
    }
}
