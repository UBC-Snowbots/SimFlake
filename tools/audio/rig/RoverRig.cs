using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using SimFlake.Audio;
using UnityEngine;

/// <summary>
/// Replays a recorded drive through the rover's sound recipes (RoverVoices.cs) and the mixer, without Unity: change a recipe, hear the same
/// drive again in seconds. The drive: a player run with --audio-record dir --audio-wheel-trace file.
///   TRACE=file tools/audio/rig/run.sh out tools/audio/rig/RoverRig.cs rover_sim/Assets/Scripts/Audio/RoverVoices.cs rover_sim/Assets/Scripts/Audio/GrainPitch.cs
/// Writes mix.wav and stem_*.wav like the recorder (copy its segments.csv next to them for seg.py, spec.py). HARD = ground reflection (0..1).
/// </summary>
static class RoverRig
{
    static float P(string s) => float.Parse(s, CultureInfo.InvariantCulture);
    // the two drives' numbers, as in Robots/Drivetrain/Motors (the rig can't load assets)
    static MotorData Motor(string name) => name.StartsWith("ES_")
        ? new MotorData { fastDecay = true, coastAtZero = true, polePairs = 1, segments = 5, supplyV = 12, ohm = 2.4f, kt = 0.007f, noLoadA = 0.45f, mH = 0.8f, pwmHz = 1000, ratio = 100, efficiency = 0.7f, backlashDeg = 2.5f, peakTorque = 2.45f, emNoise = 5e-7f, mechNoise = 8e-7f, gearNoise = 4e-6f, ringTeeth = 46, planets = 3, stages = new[] { 1 + 46f / 17, 1 + 46f / 11, 1 + 46f / 11 } }
        : new MotorData { brushless = true, polePairs = 8, supplyV = 24, ohm = 0.233f, kt = 0.0282f, noLoadA = 0.363f, mH = 0.15f, pwmHz = 25000, ratio = 26, efficiency = 0.81f, backlashDeg = 0.8f, peakTorque = 11.3f, emNoise = 2e-6f, mechNoise = 1.5e-8f, gearNoise = 5e-7f, ringTeeth = 60, planets = 3, stages = new[] { 6f, 1 + 60f / 18 } };

    static void Main(string[] a)
    {
        string dir = a[0] + "/", file = Environment.GetEnvironmentVariable("TRACE"); float hard = P(Environment.GetEnvironmentVariable("HARD") ?? "0.8"), from = P(Environment.GetEnvironmentVariable("T0") ?? "0"), to = P(Environment.GetEnvironmentVariable("T1") ?? "1000");
        var mix = new Mixer(); mix.ear.hard = hard; var wheels = new Dictionary<int, (WheelVoices v, Emitter e, Synth s)>(); FrameVoices frame = null; Emitter fe = null;
        float t0 = -1, tNow = -1, roll = 0; long done = 0; bool nan = false; const int SR = 48000; var L = new List<float>(); var R = new List<float>(); var st = new List<float>[11]; for (int i = 0; i < 11; i++) st[i] = new List<float>();
        Vector3 mic = Vector3.zero; var wd = new Dictionary<int, (string m, WheelData d)>(); var last = new Dictionary<int, float>(); var clock = new System.Diagnostics.Stopwatch();
        void Upto(float t)
        {
            int n = (int)((t - t0) * (double)SR) - (int)done; if (n <= 0) return; done += n; var l = new float[n]; var r = new float[n]; var s = new float[11][]; for (int i = 0; i < 11; i++) s[i] = new float[n];
            clock.Start(); mix.Render(l, r, n, SR, s); clock.Stop(); if (!nan) for (int k = 0; k < 5; k++) if (Array.Exists(s[k], float.IsNaN)) { nan = true; Console.WriteLine($"NaN in part {k} at {tNow - t0} s"); foreach (var w in wheels) foreach (var v in w.Value.s.voices) Console.WriteLine($" wheel {w.Key} {v.kind} {v.part}: " + string.Join(" ", v.p)); break; }
            L.AddRange(l); R.AddRange(r); for (int i = 0; i < 11; i++) st[i].AddRange(s[i]);
        }
        foreach (var line in File.ReadLines(file))
        {
            var f = line.Split(' '); int id = int.Parse(f[1]);
            if (f[0] == "M") { wd[id] = (f[2], new WheelData { radius = P(f[3]), width = P(f[4]), mass = P(f[5]), shoreA = P(f[6]), rubber = P(f[7]), lugHeight = P(f[8]), lugs = int.Parse(f[9]) }); continue; }
            float t = P(f[2]); if (t < from) continue; if (t > to) break;
            if (t0 < 0) t0 = t;
            if (t > tNow + 1e-4f) { Upto(t); tNow = t; }
            switch (f[0])
            {
                case "W":
                {
                    if (!wheels.TryGetValue(id, out var w))
                    {
                        var s = new Synth(id + 1); var x = wd[id]; bool has = x.m != "-";
                        w = (new WheelVoices(s, has, has ? Motor(x.m) : default, x.d, id + 1), new Emitter(s), s); wheels[id] = w; mix.Add(w.e);
                    }
                    w.e.pos = new Vector3(P(f[3]), P(f[4]), P(f[5])); w.e.groundY = w.e.pos.y - wd[id].d.radius;
                    var g = new GroundData { grain = P(f[20]), clod = P(f[21]), rollNoise = P(f[22]) * 1e-6f, slipNoise = P(f[23]) * 1e-6f, grip = P(f[24]), deformable = f[25] == "1" };
                    w.v.Step(new WheelState { speed = P(f[6]), torque = P(f[7]), current = P(f[8]), volts = P(f[9]), coasting = f[10] == "1", grounded = f[11] == "1", v = P(f[12]), slip = P(f[13]), side = P(f[14]), load = P(f[15]), rollW = P(f[16]), slipW = P(f[17]), sink = P(f[18]), patch = P(f[19]), ground = g }, 0.005f);
                    last[id] = t; if (id == 0 || id == 6) foreach (var q in last) if (t - q.Value > 0.1f && wheels.ContainsKey(q.Key)) mix.Remove(wheels[q.Key].e);     // another rover was swapped in
                    roll += w.v.Watts[WheelVoices.Tyres]; break;
                }
                case "K": wheels[id].v.Knock(P(f[3])); break;
                case "I": wheels[id].v.Impact(P(f[3]), f[4] == "1"); break;
                case "S": frame?.Shock(P(f[3]) * 1e-6f, P(f[4]), P(f[5])); break;
                case "H": frame?.Hit(P(f[3]), P(f[4])); break;
                case "F":
                {
                    if (frame == null) { var s = new Synth(99); frame = new FrameVoices(s, P(f[12]), 1); fe = new Emitter(s); mix.Add(fe); }
                    fe.pos = new Vector3(P(f[3]), P(f[4]), P(f[5])); fe.groundY = fe.pos.y - 0.4f; var right = new Vector3(P(f[6]), 0, P(f[8])).normalized;
                    var m = fe.pos + right * 3 + Vector3.up * 1.2f; mic = mic == Vector3.zero ? m : mic + (m - mic) * 0.02f; var look = (fe.pos - mic).normalized;
                    mix.ear.pos = mic; mix.ear.right = Vector3.Cross(Vector3.up, look).normalized;
                    frame.Step(P(f[9]), P(f[10]), P(f[11]), roll, 0.005f); roll = 0; break;
                }
            }
        }
        var lim = new float[0];
        Wav.Write(dir + "mix.wav", L.ToArray(), R.ToArray());
        string[] names = { "motors", "gearboxes", "tyres", "slip", "impacts" }; for (int i = 0; i < 5; i++) Wav.Write(dir + "stem_" + names[i] + ".wav", st[i].ToArray());
        float peak = 0; foreach (var x in L) peak = Math.Max(peak, Math.Abs(x)); foreach (var x in R) peak = Math.Max(peak, Math.Abs(x));
        Console.WriteLine($"{L.Count / (float)SR:0.0} s, {wheels.Count} wheels, cost {clock.Elapsed.TotalMilliseconds / (L.Count / (double)SR):0.0} ms per second of sound (all), peak {20 * Math.Log10(peak / 0.4):0.0} dBFS before the limiter");
    }
}
