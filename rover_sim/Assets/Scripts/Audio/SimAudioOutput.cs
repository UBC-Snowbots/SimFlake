using System;
using UnityEngine;

/// <summary>
/// What the player hears: renders <see cref="SimAudio.Mixer"/> on the AudioListener (every <see cref="SoundSource"/>, for its two
/// ears), then keeps the whole mix from clipping with a look-ahead peak limiter. It only acts on
/// rare peaks (a wheel landing next to the camera, a crash); the rest of the time its gain is 1 and the sound is the
/// physics unchanged. Sits on the AudioListener's object (<see cref="Ensure"/>; <see cref="SimAudioDriver"/> adds it), and
/// <see cref="AudioRecorder"/> runs the same <see cref="Limiter"/> over its offline mix.
/// </summary>
public class SimAudioOutput : MonoBehaviour
{
    /// <summary>Gain reduction in the last audio buffer (dB, 0 = not limiting), for the AUDIO tab.</summary>
    public static volatile float ReductionDb;
    readonly Limiter lim = new Limiter();
    int sr;
    float[] l = new float[0], r = new float[0];
    float play = 1;

    public static void Ensure(GameObject listener)
    {
        if (listener != null && listener.GetComponent<SimAudioOutput>() == null) listener.AddComponent<SimAudioOutput>();
    }

    void Awake() => sr = AudioSettings.outputSampleRate;

    void OnAudioFilterRead(float[] data, int channels)
    {
        int n = data.Length / channels;
        if (l.Length < n) { l = new float[n]; r = new float[n]; }
        // paused: whatever Unity itself still plays (SoundEmitters: at pitch 0 their noises hum at 20 Hz) stops like the mixer
        float to = SimAudio.Mixer.paused ? 0 : 1;
        if (play < 1 || to < 1) for (int i = 0, j = 0; i < n; i++) { play += Math.Max(-0.004f, Math.Min(0.004f, to - play)); for (int c = 0; c < channels; c++) data[j++] *= play; }
        if (SimAudio.Master > 0)         // (muted: the mixer fades out and rests)
        {
            SimAudio.Mixer.Render(l, r, n, sr);
            float g = 1f / Math.Max(SimAudio.FullScalePa, 1e-4f);
            if (channels == 1) for (int i = 0; i < n; i++) data[i] += 0.7071f * (l[i] + r[i]) * g;
            else for (int i = 0, j = 0; i < n; i++, j += channels) { data[j] += l[i] * g; data[j + 1] += r[i] * g; }
        }
        lim.Process(data, n, channels, sr);
        ReductionDb = lim.LastReductionDb;
    }
}
