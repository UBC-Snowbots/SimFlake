using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// One 3D sound source: a <see cref="ProcSynth"/> played through a Unity AudioSource. Unity does the positioning
/// (panning, inverse-distance rolloff from 1 m: the synth's levels are pressures at 1 m, so the rolloff is physical).
///
/// How procedural audio gets spatialised: the AudioSource loops a clip of constant 1.0, Unity pans and attenuates it,
/// and <see cref="OnAudioFilterRead"/> multiplies that by the synthesised signal. With <see cref="SimAudio.Offline"/>
/// there is no AudioSource; <see cref="AudioRecorder"/> calls <see cref="RenderOffline"/> instead.
/// Subclasses update the synth's targets from the physics (main thread).
/// </summary>
public abstract class SoundEmitter : MonoBehaviour
{
    public static readonly List<SoundEmitter> All = new List<SoundEmitter>();
    static int seeds = 1;
    static AudioClip ones;

    protected ProcSynth synth;
    public ProcSynth Synth => synth;
    AudioSource source;
    float[] mono = new float[0];
    int sampleRate;
    volatile float gain = 1f;   // 1 / full scale, read on the audio thread

    public static T Create<T>(Transform parent, Vector3 worldPos, string name) where T : SoundEmitter
    {
        var go = new GameObject(name);
        go.transform.SetParent(parent, false);
        go.transform.position = worldPos;
        return go.AddComponent<T>();
    }

    protected virtual void Awake()
    {
        synth = new ProcSynth(seeds++);
        sampleRate = SimAudio.SampleRate;
        if (!SimAudio.Live) return;
        if (ones == null)
        {
            int n = sampleRate;
            ones = AudioClip.Create("SimFlake ones", n, 1, sampleRate, false);
            var d = new float[n];
            for (int i = 0; i < n; i++) d[i] = 1f;
            ones.SetData(d, 0);
        }
        source = gameObject.AddComponent<AudioSource>();
        source.clip = ones;
        source.loop = true;
        source.playOnAwake = false;
        source.spatialBlend = 1f;
        source.rolloffMode = AudioRolloffMode.Logarithmic;   // gain = minDistance / distance: 1/r, as in free field
        source.minDistance = 1f;
        source.maxDistance = 2000f;
        source.dopplerLevel = 0f;
        source.spread = 0f;
        source.priority = 64;
        source.Play();
    }

    protected virtual void OnEnable() => All.Add(this);
    protected virtual void OnDisable() => All.Remove(this);

    void Update() => gain = 1f / Mathf.Max(SimAudio.FullScalePa, 1e-4f);

    void OnAudioFilterRead(float[] data, int channels)
    {
        if (synth == null) return;
        if (!synth.Audible()) { System.Array.Clear(data, 0, data.Length); return; }   // muted / volume 0: skip the synth
        int n = data.Length / channels;
        if (mono.Length < n) mono = new float[n];
        synth.Render(mono, n, sampleRate);
        float g = gain;
        // no clipping here: this is the level at 1 m, before Unity's distance rolloff (Unity mixes in float, values
        // over 1 are fine). Clipping it here squashed every loud wheel even from 10 m away. The whole mix goes through
        // SimAudioLimiter on the listener instead. The clamp only catches a runaway (NaN, a resonator gone unstable).
        for (int i = 0, j = 0; i < n; i++)
        {
            float v = mono[i] * g;
            if (!(v > -64f && v < 64f)) v = 0;
            for (int c = 0; c < channels; c++, j++) data[j] *= v;
        }
    }

    /// <summary>Recorder: <paramref name="n"/> samples (Pa at 1 m) into <paramref name="mix"/>, and per part into <paramref name="stems"/>.</summary>
    public void RenderOffline(float[] mix, int n, int sr, float[][] stems) => synth.Render(mix, n, sr, stems);
}
