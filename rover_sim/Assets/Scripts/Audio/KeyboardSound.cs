using System.Linq;
using SimFlake.Audio;
using UnityEngine;
using static SimAudio;

/// <summary>
/// A keyboard's switches (part Props), from <see cref="KeyboardKey"/> events: each event's energy (jacket spring, 1/2 m v² of the key and what pushed it) times its acoustic
/// efficiency (<see cref="KeySwitchSpec"/>), rung through what that event hits (<see cref="KeyboardVoices"/>). Every key has its own place on the plate and its own cap: its own sound,
/// always the same one but for a little scatter. The source moves to the key that fired.
/// </summary>
public class KeyboardSound : SoundSource
{
    KeySwitchSpec spec; KeyboardVoices v;

    /// <summary>1 - 1.5u, 1.75 - 2.75u, the space bar.</summary>
    public static int Class(float widthU) => widthU >= 6f ? 2 : widthU >= 1.75f ? 1 : 0;

    static float[] Modes(Vector3[] m) => m.Take(4).SelectMany(q => new[] { q.x, q.y * 0.001f, q.z }).ToArray();

    public void Switch(KeyboardKey k, KeyboardKey.SwitchEvent e, float joules)
    {
        if (v == null) { spec = k.Spec; v = new KeyboardVoices(synth, (int)Part.Props, Modes(spec.clickModes), Modes(spec.stemModes), spec.springMode.x, spec.springMode.y, k.Board.mounted); }
        // no finger puts more into a key; its physics can (a client's keys, frozen in a session, let go when it ends: 121 dB)
        joules = Mathf.Min(joules, 5e-3f);
        transform.position = k.transform.position;
        float x = Mathf.Repeat(k.Def.x * 0.618f + k.Def.y * 0.382f + 0.1f, 1), along = Mathf.Clamp01(k.Def.x / 22f);
        switch (e)
        {
            case KeyboardKey.SwitchEvent.Click: v.Click(joules * spec.clickEfficiency, x, along, false); break;
            case KeyboardKey.SwitchEvent.UpClick: v.Click(joules * spec.clickEfficiency, x, along, true); break;
            case KeyboardKey.SwitchEvent.BottomOut: v.Land(joules * spec.bottomOutEfficiency, x, along, Class(k.Def.w), k.Def.stabilised, true, spec.springPing, spec.stabiliserRattle); break;
            case KeyboardKey.SwitchEvent.TopOut: v.Land(joules * spec.topOutEfficiency, x, along, Class(k.Def.w), k.Def.stabilised, false, spec.springPing, spec.stabiliserRattle); break;
        }
    }
}
