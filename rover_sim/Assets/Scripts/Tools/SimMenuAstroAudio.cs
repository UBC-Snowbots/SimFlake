using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using SimFlake.Audio;
using UnityEngine;

/// <summary>
/// <c>--astro-audio &lt;dir&gt;</c> (any world, made for <c>--world SoilYard</c>, whose lanes are five grounds; -batchmode -nographics is enough): what an
/// astronaut hears of themselves, rendered offline by the same mixer, limiter and ears as in the game. On each ground: walk, run, jump and
/// land; then crouching, catching breath, both guns' every action and shots, a hall, falling over. One WAV per piece, the level of every part in the log,
/// and PASS / FAIL on what must hold (each heard, footsteps differ by ground, no NaN, no clipping, silence is silent). Under a minute.
/// </summary>
public partial class SimMenu
{
    IEnumerator AstroAudio(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        Time.captureDeltaTime = 1f / 60f;
        for (int i = 0; i < 60; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[AstroAudio] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true; yield return null;
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        SimAudio.Surroundings(true);
        var tape = new GameObject("Astro audio tape").AddComponent<AstroAudioTape>(); tape.dir = dir; tape.body = a;
        int fails = 0; void Check(bool ok, string what) { if (!ok) fails++; Debug.Log($"[AstroAudio] {(ok ? "PASS" : "FAIL")} {what}"); }
        double cpu0 = Time.realtimeSinceStartupAsDouble;

        // one spot on every kind of ground in this world, near the start, with a few metres of the same ahead
        var spots = new Dictionary<BootRecipe.Kind, (Vector3 p, float yaw)>(); Vector3 c0 = a.transform.position;
        for (int ring = 0; ring < 24 && spots.Count < 5; ring++)
            for (int k = 0; k < 16; k++)
            {
                float ang = k * Mathf.PI / 8; Vector3 p = c0 + new Vector3(Mathf.Sin(ang), 0, Mathf.Cos(ang)) * ring * 3f; float y = SimAudio.GroundY(p + Vector3.up * 3f); if (float.IsNaN(y)) continue; p.y = y;
                var g = SimAudio.GroundAt(p); if (g == null) continue; var kind = FootstepSound.KindOf(g); if (spots.ContainsKey(kind)) continue;
                for (int d = 0; d < 8; d++)
                {
                    Vector3 f = Quaternion.Euler(0, d * 45, 0) * Vector3.forward; bool same = true;
                    for (float s = 2; s <= 14 && same; s += 2) { var q = SimAudio.GroundAt(p + f * s + Vector3.up); same = q != null && FootstepSound.KindOf(q) == kind && !Physics.Raycast(p + Vector3.up, f, s, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore); }
                    if (same) { spots[kind] = (p, d * 45); break; }
                }
            }
        Debug.Log($"[AstroAudio] grounds: {string.Join(", ", spots.Select(s => $"{s.Key} at {s.Value.p:F0}"))}");
        // standing still first: breath, wind, nothing else
        a.scriptMove = Vector2.zero; yield return Wait(1.5f); tape.Begin("rest"); yield return Wait(8f); var rest = tape.End();
        Check(rest.Db(SimAudio.Part.Astronaut) > 15 && rest.Db(SimAudio.Part.Astronaut) < 40, $"breath at rest {rest.Db(SimAudio.Part.Astronaut):0.0} dB SPL");
        Check(rest.Db(SimAudio.Part.Footsteps) < 10, $"no footsteps standing still ({rest.Db(SimAudio.Part.Footsteps):0.0} dB)");
        var walkHz = new Dictionary<string, float>();
        foreach (var kv in spots)
        {
            string g = kv.Key.ToString().ToLowerInvariant(); a.Teleport(kv.Value.p + Vector3.up * 0.05f, kv.Value.yaw); yield return Wait(0.5f);
            tape.Begin("walk_" + g); a.scriptMove = Vector2.up; yield return Wait(3f); var w = tape.End();
            tape.Begin("run_" + g); a.scriptRun = true; yield return Wait(1.8f); var r = tape.End(); a.scriptMove = Vector2.zero; a.scriptRun = false; yield return Wait(0.5f);
            tape.Begin("jump_" + g); a.scriptJump = true; yield return Wait(1.6f); var j = tape.End();
            const SimAudio.Part F = SimAudio.Part.Footsteps; walkHz[g] = w.Bright(F);
            Check(w.steps >= 3 && r.steps >= 3 && j.steps >= 1, $"{g}: steps {w.steps} walking, {r.steps} running, {j.steps} landing");
            Check(r.PerStep(F) > w.PerStep(F) + 2.5f && j.Loudest(F) > w.Loudest(F) + 3, $"{g}: energy per step walk {w.PerStep(F):0.0}, run {r.PerStep(F):0.0} dB; loudest 50 ms walk {w.Loudest(F):0.0}, run {r.Loudest(F):0.0}, land {j.Loudest(F):0.0} dB SPL, brightness {w.Bright(F):0} Hz");
        }
        if (spots.Count >= 3) Check(walkHz.Values.Max() > 1.5f * walkHz.Values.Min(), $"grounds sound different: brightness {string.Join(", ", walkHz.Select(k => $"{k.Key} {k.Value:0}"))} Hz");

        tape.Begin("crouch"); a.scriptCrouch = true; a.scriptMove = Vector2.up; yield return Wait(2f); tape.End(); a.scriptCrouch = false; a.scriptMove = Vector2.zero;
        // out of breath: run on the spot's length back and forth, then stand and listen to it calm down
        float ran = 0; Vector3 was = a.transform.position;
        a.scriptMove = Vector2.up; a.scriptRun = true;
        for (int i = 0; i < 12; i++) { yield return Wait(i % 2 == 0 ? 1.6f : 1f); a.scriptYawRate = i % 2 == 0 ? 180 : 0; ran += Vector3.Distance(was, a.transform.position); was = a.transform.position; }
        float worked = a.Exertion;
        a.scriptMove = Vector2.zero; a.scriptRun = false; yield return Wait(0.6f);
        tape.Begin("out_of_breath"); yield return Wait(4f); var hard = tape.End();
        Check(hard.Db(SimAudio.Part.Astronaut) > rest.Db(SimAudio.Part.Astronaut) + 6, $"after a sprint the breath is {hard.Db(SimAudio.Part.Astronaut):0.0} dB (rest {rest.Db(SimAudio.Part.Astronaut):0.0}), exertion {worked:0.00}, ran {ran:0} m");
        // things in the hand
        tape.Begin("items"); for (int i = 0; i < Mathf.Min(3, a.Hotbar.items.Count); i++) { a.Hotbar.Select(i); yield return Wait(0.7f); }
        int dev = a.Hotbar.items.FindIndex(it => it is CommandDeviceItem);
        if (dev >= 0) { a.Hotbar.Select(dev); yield return Wait(0.6f); foreach (char ch in "go") { a.Hotbar.Typed(ch, Time.unscaledTime); yield return Wait(0.2f); } a.Hotbar.Current.Primary(); yield return Wait(0.6f); }
        var it2 = tape.End(); Check(it2.Loudest(SimAudio.Part.Astronaut) > 30, $"items and command device, loudest {it2.Loudest(SimAudio.Part.Astronaut):0.0} dB");

        // the guns, really fired and reloaded; then every sound by name
        const SimAudio.Part G = SimAudio.Part.Guns; a.scriptPitch = -5f;
        foreach (var (label, name) in new[] { (ShotgunItem.Label, "double"), (ShotgunItem.PumpLabel, "pump"), (PistolItem.Label, "pistol") })
        {
            GiveGun(a, label); yield return Wait(0.8f);
            if (a.Hotbar.Current is PistolItem p1 && p1.Safe) { p1.ToggleSafety(); yield return Wait(0.5f); }
            tape.Begin("shot_" + name); a.Hotbar.Current.Primary(); yield return Wait(2.6f); var s = tape.End();
            Check(s.Loudest(G) > 68 && s.Loudest(G) < 84, $"{name}: shot loudest 50 ms {s.Loudest(G):0.0} dB SPL, over 45 dB for {s.Above(G, 45):0.00} s, limiter {s.limiter:0.0} dB");
        }
        Vector3 hand = a.Look.position + a.Look.forward * 0.4f - Vector3.up * 0.25f + a.Look.right * 0.1f, foot = a.transform.position + a.transform.forward * 0.5f;
        var acts = new (string, Action)[] { ("break_open", () => GunSounds.BreakOpen(hand)), ("eject", () => GunSounds.EjectPop(hand)), ("shell_in", () => GunSounds.ShellIn(hand)), ("break_close", () => GunSounds.BreakClose(hand)),
            ("rack_back", () => GunSounds.RackBack(hand)), ("rack_forward", () => GunSounds.RackForward(hand)), ("tube_load", () => GunSounds.TubeLoad(hand)), ("slide_back", () => GunSounds.SlideBack(hand)),
            ("slide_home", () => GunSounds.SlideHome(hand, 4)), ("slide_lock", () => GunSounds.SlideLock(hand)), ("mag_out", () => GunSounds.MagOut(hand)), ("mag_in", () => GunSounds.MagIn(hand)), ("hammer_cock", () => GunSounds.HammerCock(hand)),
            ("hammer_drop", () => GunSounds.HammerDrop(hand)), ("safety", () => GunSounds.SafetyClick(hand)), ("dry_fire", () => GunSounds.DryFire(hand)), ("hull_lands", () => GunSounds.Land(0, foot, 3)), ("brass_lands", () => GunSounds.Land(1, foot, 3)), ("magazine_lands", () => GunSounds.Land(2, foot, 3)) };
        tape.Begin("gun_actions"); var levels = new List<string>(); bool all = true;
        foreach (var (name, act) in acts) { tape.Mark(G); act(); yield return Wait(0.42f); float l = tape.MarkLoudest(); all &= l > 25; levels.Add($"{name} {l:0}"); }
        tape.End(); Check(all, "every gun action heard, loudest 50 ms (dB SPL): " + string.Join(", ", levels));

        // third person, 4 m behind: the same body from outside
        a.SetView(AstronautController.ViewMode.ThirdPerson); tape.outside = ViewCamera()?.transform; yield return Wait(0.3f);
        tape.Begin("third_person"); a.scriptMove = Vector2.up; yield return Wait(2f); a.scriptRun = true; yield return Wait(1.5f); a.scriptMove = Vector2.zero; a.scriptRun = false; yield return Wait(0.5f); var third = tape.End();
        Check(third.Db(SimAudio.Part.Astronaut) < 45, $"third person: suit and breath {third.Db(SimAudio.Part.Astronaut):0.0} dB, footsteps {third.Db(SimAudio.Part.Footsteps):0.0} dB");
        var health = a.GetComponent<ActorHealth>();
        if (health != null) { tape.Begin("fall_over"); a.GoLimp(); yield return Wait(2.2f); var f = tape.End(); a.GetUp(); var snd = FindObjectOfType<AstronautSound>(); Check(snd != null && snd.Falls > 0, $"fell over: {(snd != null ? snd.Falls : 0)} impacts, loudest {f.Loudest(SimAudio.Part.Astronaut):0.0} dB SPL"); }

        Check(!tape.bad, "no NaN"); Check(tape.clipped == 0, $"{tape.clipped} samples clipped after the limiter");
        Debug.Log($"[AstroAudio] {tape.seconds:0.0} s of sound, {SimAudio.Mixer.Count} sources, {tape.CostMs:0.0} ms of CPU per second of sound (all sources, both ears, stems); test took {Time.realtimeSinceStartupAsDouble - cpu0:0} s");
        Debug.Log($"[AstroAudio] {(fails == 0 ? "PASS" : "FAIL")} ({fails} failed) -> {dir}");
        Application.Quit(fails == 0 ? 0 : 1);
    }

    /// <summary><c>--astro-live &lt;dir&gt;</c> (a normal windowed run, with <c>--audio-listen &lt;dir&gt;</c>, 40 s in real time): the live path. Walks, cuts the view (V, Tab),
    /// pauses, slows down, moves the volume sliders, taps left and right; marks.txt says at which second of listen.wav what happened
    /// (<c>tools/audio/live_check.py</c> judges it).</summary>
    IEnumerator AstroLive(string dir)
    {
        // silent until the caller (tools/audio/live.sh) has seen that this run has no stream at the sound server and says so with a file "go"
        SimAudio.Muted = true; System.IO.Directory.CreateDirectory(dir); string go = System.IO.Path.Combine(dir, "go"); float w0 = Time.realtimeSinceStartup;
        Debug.Log("[AstroLive] silent, waiting for go"); while (!System.IO.File.Exists(go)) { if (Time.realtimeSinceStartup - w0 > 240) { Debug.LogError("[AstroLive] no go"); Application.Quit(1); yield break; } yield return null; }
        for (int i = 0; i < 90; i++) yield return null;
        if (!ListenerCapture.Silent) { Debug.LogError("[AstroLive] the listener's output is not zeroed: not playing"); Application.Quit(1); yield break; }
        SimAudio.Muted = false; int f0 = Time.frameCount; float rt0 = Time.realtimeSinceStartup;
        CycleControl(); var a = Actor.Current as AstronautController; if (a == null) { Debug.LogError("[AstroLive] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true; var marks = new System.Text.StringBuilder(); float yaw = 0;
        void Mark(string what) { string s = FormattableString.Invariant($"{ListenerCapture.Seconds:0.000} {what}"); marks.AppendLine(s); Debug.Log("[AstroLive] " + s); }
        IEnumerator Real(float s) { float t = Time.unscaledTime; while (Time.unscaledTime - t < s) { a.scriptYawRate = yaw; yield return null; } }
        yield return Real(2.5f);
        Mark("rest"); yield return Real(3);
        Mark("walk"); a.scriptMove = Vector2.up; yield return Real(4);
        Mark("run"); a.scriptRun = true; yield return Real(3); a.scriptRun = false;
        for (int i = 0; i < 4; i++) { Mark("cut_v"); a.SetView(i % 2 == 0 ? AstronautController.ViewMode.ThirdPerson : AstronautController.ViewMode.FirstPerson); yield return Real(0.8f); }
        Mark("cut_tab"); ReleaseToRover(); yield return Real(1); Mark("cut_tab"); ControlActor(a); a.scripted = true; yield return Real(1);
        Mark("walk2"); yield return Real(2);
        Mark("pause"); Time.timeScale = 0; yield return Real(1.5f);
        Mark("resume"); Time.timeScale = 1; yield return Real(1.5f);
        Mark("slow"); Time.timeScale = 0.3f; yield return Real(3); Time.timeScale = 1; Mark("normal"); yield return Real(1);
        var all = new[] { SimAudio.Part.Footsteps, SimAudio.Part.Astronaut, SimAudio.Part.Wind };
        foreach (var p in all) { for (int q = 0; q < SimAudio.PartCount; q++) SimAudio.SetVolume((SimAudio.Part)q, q == (int)p ? 1 : 0); Mark("only_" + p.ToString().ToLowerInvariant()); yield return Real(2.5f); }
        foreach (var q in all) SimAudio.SetVolume(q, 0); Mark("none"); yield return Real(1.5f);
        a.scriptMove = Vector2.zero; yield return Real(0.8f);
        Mark("left"); SimAudio.SetVolume(SimAudio.Part.Guns, 1); GunSounds.RackForward(a.Look.position - a.Look.right * 1.5f); yield return Real(0.8f);
        Mark("right"); GunSounds.RackForward(a.Look.position + a.Look.right * 1.5f); yield return Real(0.8f);
        SimAudio.ResetVolumes(); SimAudio.Muted = true; Mark("mute"); yield return Real(1); SimAudio.Muted = false; Mark("unmute"); yield return Real(1);
        Screen.SetResolution(1280, 720, false); yield return Real(0.5f); SetOpen(true); tab = Array.FindIndex(Tabs, t => t.StartsWith("AUDIO")); yield return Real(0.5f); yield return Grab(dir, "audio_tab"); scroll = new Vector2(0, 520); yield return Real(0.3f); yield return Grab(dir, "audio_tab_2"); SetOpen(false);
        Mark("end"); yield return Real(0.3f);
        Debug.Log($"[AstroLive] recorded {ListenerCapture.Seconds:0.0} s in {Time.realtimeSinceStartup:0.0} s since the start");
        Debug.Log($"[AstroLive] {(Time.frameCount - f0) / (Time.realtimeSinceStartup - rt0):0} frames per second, engine {SimAudio.Mixer.CostMs:0} ms per second, audio sources playing in Unity: {FindObjectsOfType<AudioSource>().Count(s => s.isPlaying)}");
        System.IO.File.WriteAllText(System.IO.Path.Combine(dir, "marks.txt"), marks.ToString()); Application.Quit(0);
    }
}
