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

    public static void Ensure(GameObject listener)
    {
        if (listener != null && listener.GetComponent<SimAudioOutput>() == null) listener.AddComponent<SimAudioOutput>();
    }

    void Awake() => sr = AudioSettings.outputSampleRate;

    void OnAudioFilterRead(float[] data, int channels)
    {
        int n = data.Length / channels;
        if (l.Length < n) { l = new float[n]; r = new float[n]; }
        if (!SimAudio.Muted && SimAudio.Master > 0)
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

/// <summary>Look-ahead peak limiter on interleaved samples (full scale = 1), linked across channels.</summary>
public sealed class Limiter
{
    public float ceiling = 0.89f;        // -1 dBFS
    public float lookahead = 0.0015f;    // s: the gain is down before the peak comes out
    public float release = 0.25f;        // s: back to unity, slow enough not to pump on a crunching gravel bed
    float g = 1f, holdG = 1f;
    int holdN, pos, L = -1, ch;
    float[] delay = new float[0];
    public float LastReductionDb { get; private set; }
    /// <summary>Largest gain reduction since the start (dB).</summary>
    public float MaxReductionDb { get; private set; }

    public void Process(float[] x, int frames, int channels, int sampleRate)
    {
        if (L < 0 || channels != ch)
        {
            ch = channels; L = Math.Max(1, (int)(lookahead * sampleRate));
            delay = new float[L * ch]; pos = 0;
        }
        float att = 1f - (float)Math.Exp(-4.0 / L), rel = 1f - (float)Math.Exp(-1.0 / (release * sampleRate));
        float minG = 1f;
        for (int i = 0, j = 0; i < frames; i++, j += ch)
        {
            float peak = 0;
            for (int c = 0; c < ch; c++) { float a = Math.Abs(x[j + c]); if (a > peak) peak = a; }
            if (float.IsNaN(peak)) { for (int c = 0; c < ch; c++) x[j + c] = 0; peak = 0; }
            float need = peak > ceiling ? ceiling / peak : 1f;
            // hold the lowest gain needed for the look-ahead window, so it is reached before that sample comes out
            if (need <= holdG) { holdG = need; holdN = L; }
            else if (--holdN <= 0) holdG = need;
            g += (holdG - g) * (holdG < g ? att : rel);
            if (g < minG) minG = g;
            int d = pos * ch;
            for (int c = 0; c < ch; c++)
            {
                float y = delay[d + c] * g;
                delay[d + c] = x[j + c];
                x[j + c] = y > ceiling ? ceiling : y < -ceiling ? -ceiling : y;   // a peak the ramp didn't quite catch
            }
            pos = pos + 1 == L ? 0 : pos + 1;
        }
        LastReductionDb = 20f * (float)Math.Log10(Math.Max(minG, 1e-6f));
        if (LastReductionDb < MaxReductionDb) MaxReductionDb = LastReductionDb;
    }
}
