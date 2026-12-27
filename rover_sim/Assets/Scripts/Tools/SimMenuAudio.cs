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
        Hint("Every sound is generated from the simulation: motor current and speed, gear ratios and teeth, tread, ground, slip and " +
             "impacts set pitch and level. 100 % on every part = as loud as the physics makes it (at the right balance between parts).");

        Section("PARTS OF THE SOUND");
        for (int i = 0; i < SimAudio.PartCount; i++)
        {
            var p = (SimAudio.Part)i;
            Row(SimAudio.PartNames[i], 230);
            SimAudio.SetVolume(p, Slider(SimAudio.GetVolume(p), 0f, 4f, "{0:P0}", 380));
            EndRow();
            Hint(SimAudio.PartHints[i]);
            GUILayout.Space(2);
        }
        GUILayout.Space(6);
        Row("");
        if (GUILayout.Button("RESET ALL TO 100 %", sSegOff, GUILayout.Width(220), GUILayout.Height(28))) { SimAudio.ResetVolumes(); Toast("AUDIO VOLUMES RESET"); }
        EndRow();

        Section("STATUS");
        GUILayout.Label($"{SoundEmitter.All.Count + SoundSource.All.Count} sound sources  ·  {AudioSettings.outputSampleRate / 1000f:0.#} kHz  ·  pitch x{ProcSynth.PitchScale:0.00} " +
                        "(follows the simulation speed)", sLabel);
        float red = SimAudioOutput.ReductionDb;
        GUILayout.Label(red < -0.1f ? $"LIMITER: {red:0.0} dB (the mix is over full scale: turn MASTER down)" : "LIMITER: idle (no clipping)", sLabel);
        Hint("Sources: one per wheel (motor, gearhead, tyre), one per rover frame, one per arm axis, one per astronaut. " +
             "They are heard from the view camera, quieter with distance (1/r).");
    }
}
