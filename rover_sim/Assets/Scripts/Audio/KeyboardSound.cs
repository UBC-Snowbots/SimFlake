using System.Collections.Generic;
using UnityEngine;
using static SimAudio;

/// <summary>
/// A keyboard's switches (part Props), from <see cref="KeyboardKey"/> events. Every sound is a mechanical event's energy times
/// an acoustic efficiency (on the <see cref="KeySwitchSpec"/>), rung through the resonances that event excites:
///   - Click / UpClick (click-jacket switches): the leaf's stored energy (from the force curve) through the click modes
///     (bright, ~0.5 ms: the jacket hitting the housing);
///   - BottomOut: 1/2 m v^2 of the key and what pushed it, through the stem-on-housing modes, the keycap's cavity (lower for
///     wider caps), the case; plus a little spring ping and, on 2u+ keys, the stabiliser wire rattling;
///   - TopOut: the spring throwing the stem back into the top housing (1/2 m v^2 of the key), same modes.
/// The source moves to the key that fired (like footsteps).
/// </summary>
public class KeyboardSound : SoundEmitter
{
    KeySwitchSpec spec;
    ProcSynth.Ring click, ping;
    readonly ProcSynth.Ring[] stem = new ProcSynth.Ring[3], stab = new ProcSynth.Ring[3];

    // keycap cavity + case resonance per size class (1-1.5u, 1.75-2.75u, spacebar). Estimates: published spectra of typing
    // put 1u bottom-outs around 1.5-3 kHz and spacebars a few hundred Hz lower ("thock")
    static readonly (float capHz, float capMs, float caseHz, float caseMs)[] SizeClass =
        { (1650f, 3.5f, 430f, 9f), (1150f, 4.5f, 400f, 10f), (560f, 7f, 360f, 12f) };

    public static int Class(float widthU) => widthU >= 6f ? 2 : widthU >= 1.75f ? 1 : 0;

    void Init(KeySwitchSpec s)
    {
        spec = s;
        int p = (int)Part.Props;
        click = synth.AddRing(p, Modes(s.clickModes, 4));
        for (int c = 0; c < 3; c++)
        {
            var sc = SizeClass[c];
            var m = new List<float>();
            for (int i = 0; i < Mathf.Min(2, s.stemModes.Length); i++) m.AddRange(new[] { s.stemModes[i].x, s.stemModes[i].y * 0.001f, s.stemModes[i].z });
            m.AddRange(new[] { sc.capHz, sc.capMs * 0.001f, 0.9f, sc.caseHz, sc.caseMs * 0.001f, 0.3f });   // hollow ABS cap rings (clack)
            stem[c] = synth.AddRing(p, m.ToArray());
            // stabiliser wire in its housings: a rattle a bit lower than a click
            stab[c] = synth.AddRing(p, 950f * (c == 2 ? 0.8f : 1f), 0.004f, 1f, 2100f, 0.002f, 0.6f, 4400f, 0.001f, 0.35f);
        }
        ping = synth.AddRing(p, s.springMode.x, s.springMode.y * 0.001f, 1f, s.springMode.x * 1.83f, s.springMode.y * 0.0004f, 0.3f);
    }

    static float[] Modes(Vector3[] modes, int max)
    {
        var m = new List<float>();
        for (int i = 0; i < Mathf.Min(max, modes.Length); i++) m.AddRange(new[] { modes[i].x, modes[i].y * 0.001f, modes[i].z });
        return m.ToArray();
    }

    public void Switch(KeyboardKey k, KeyboardKey.SwitchEvent e, float joules)
    {
        if (spec == null) Init(k.Spec);
        transform.position = k.transform.position;
        float jitter = 0.75f + 0.5f * Random.value;   // no two strokes alike (where the finger lands, keycap fit)
        int c = Class(k.Def.w);
        switch (e)
        {
            case KeyboardKey.SwitchEvent.Click:
            case KeyboardKey.SwitchEvent.UpClick:
                click.HitEnergy(joules * spec.clickEfficiency * jitter);
                break;
            case KeyboardKey.SwitchEvent.BottomOut:
            case KeyboardKey.SwitchEvent.TopOut:
            {
                float eff = e == KeyboardKey.SwitchEvent.BottomOut ? spec.bottomOutEfficiency : spec.topOutEfficiency;
                float s = joules * eff * jitter;
                float stabShare = k.Def.stabilised ? spec.stabiliserRattle : 0f;
                stem[c].HitEnergy(s * (1f - stabShare - spec.springPing));
                if (stabShare > 0) stab[c].HitEnergy(s * stabShare, 0.0004f);
                ping.HitEnergy(s * spec.springPing);
                break;
            }
        }
    }
}
