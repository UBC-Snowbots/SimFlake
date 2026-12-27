using UnityEngine;

/// <summary>
/// Esc menu, AUDIO tab: master volume, mute and one volume per part of the sound model (<see cref="SimAudio"/>).
/// 100 % = the level the physics gives; the parts are mixed as they would be in real life. Runtime only, like the rest of the menu.
/// </summary>
public partial class SimMenu
{
    void DrawAudio()
    {
        Section("AUDIO");
        if (!SimAudio.Live)
        {
            Hint("No sound in this run (-batchmode or --no-audio).");
            return;
        }
        Row("MASTER", 230);
        SimAudio.Master = Slider(SimAudio.Master, 0f, 4f, "{0:P0}", 380);
        EndRow();
        Row("MUTE", 230);
        bool mute = Seg(SimAudio.Muted ? 1 : 0, new[] { "OFF", "ON" }) == 1;
        if (mute != SimAudio.Muted) SimAudio.Muted = mute;
        EndRow();
        Hint("Every sound is made from the simulation as it happens, there are no recordings: motor current, gear teeth, tread, ground, slip, impacts, " +
             "how you walk. 100 % on every part = the balance the physics gives (only shots are pressed down to what speakers can play).");

        Parts("ROVER AND ARM", RoverParts);
        Parts("ASTRONAUT", AstronautParts);
        Parts("WORLD", WorldParts);
        GUILayout.Space(6);
        Row("");
        if (GUILayout.Button("RESET ALL TO 100 %", sSegOff, GUILayout.Width(220), GUILayout.Height(28))) { SimAudio.ResetVolumes(); Toast("AUDIO VOLUMES RESET"); }
        EndRow();

        Section("STATUS");
        GUILayout.Label($"{SoundEmitter.All.Count + SoundSource.All.Count} sound sources  ·  {AudioSettings.outputSampleRate / 1000f:0.#} kHz  ·  pitch x{ProcSynth.PitchScale:0.00} " +
                        "(follows the simulation speed)", sLabel);
        float red = SimAudioOutput.ReductionDb;
        GUILayout.Label(red < -0.1f ? $"LIMITER: {red:0.0} dB (the mix is over full scale: turn MASTER down)" : "LIMITER: idle (no clipping)", sLabel);
        GUILayout.Label($"SOUND ENGINE: {SimAudio.Mixer.CostMs:0} ms of CPU per second" + (SimAudio.Mixer.roomRt60 > 0.05f ? $"  ·  indoors, reverberation {SimAudio.Mixer.roomRt60:0.0} s" : "  ·  outdoors"), sLabel);
        Hint("You hear with the view camera's two ears: quieter with distance (1/r), later (343 m/s), a reflection off the ground, the hall round you, " +
             "duller inside the helmet (first person). Paused = silent.");
    }

    static readonly SimAudio.Part[] RoverParts = { SimAudio.Part.Motors, SimAudio.Part.Gearboxes, SimAudio.Part.Tyres, SimAudio.Part.Slip, SimAudio.Part.Impacts, SimAudio.Part.Arm };
    static readonly SimAudio.Part[] AstronautParts = { SimAudio.Part.Footsteps, SimAudio.Part.Astronaut, SimAudio.Part.Guns };
    static readonly SimAudio.Part[] WorldParts = { SimAudio.Part.Props, SimAudio.Part.Wind };

    void Parts(string title, SimAudio.Part[] parts)
    {
        Section(title);
        foreach (var p in parts)
        {
            if (p == SimAudio.Part.Guns && !ActorItem.AnySecretCarried) continue;          // the guns are a secret until someone carries one
            Row(SimAudio.PartNames[(int)p], 230);
            SimAudio.SetVolume(p, Slider(SimAudio.GetVolume(p), 0f, 4f, "{0:P0}", 380));
            EndRow();
            Hint(SimAudio.PartHints[(int)p]);
            GUILayout.Space(2);
        }
    }
}
