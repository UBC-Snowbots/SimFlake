using System;
using System.Collections.Generic;
using SimFlake.Audio;
using UnityEngine;

/// <summary>
/// One sound source in the world: a <see cref="Synth"/> (its voices, set by the physics) at this transform. It has no AudioSource:
/// <see cref="SimAudio.Mixer"/> renders every source for the listener's two ears (distance, delay, head, ground reflection, room),
/// live on the AudioListener (<see cref="SimAudioOutput"/>) or offline in <see cref="AudioRecorder"/>.
/// </summary>
public abstract class SoundSource : MonoBehaviour
{
    public static readonly List<SoundSource> All = new List<SoundSource>();
    static int seeds = 1;

    protected Synth synth;
    public Synth Synth => synth;
    public Emitter Emitter { get; private set; }
    /// <summary>Made on every machine from its own events (footsteps, one-shots): a multiplayer host doesn't send it.</summary>
    public virtual bool Local => false;

    /// <summary>Make a source at <paramref name="worldPos"/>, moving with <paramref name="parent"/>.</summary>
    public static T Create<T>(Transform parent, Vector3 worldPos, string name) where T : SoundSource
    {
        var go = new GameObject(name);
        go.transform.SetParent(parent, false);
        go.transform.position = worldPos;
        return go.AddComponent<T>();
    }

    protected virtual void Awake() { synth = new Synth(seeds++); Emitter = new Emitter(synth) { pos = transform.position }; }
    protected virtual void OnEnable() { All.Add(this); Emitter.pos = transform.position; Emitter.Snap(); SimAudio.Mixer.Add(Emitter); }
    protected virtual void OnDisable() { All.Remove(this); SimAudio.Mixer.Remove(Emitter); }

    /// <summary>Main thread, once a frame (or recorder step): where it is now.</summary>
    internal void Sync() => Emitter.pos = transform.position;
}

/// <summary>A source for one-shot sounds (<see cref="SimAudio.OneShot"/>).</summary>
public class OneShotSource : SoundSource { public override bool Local => true; }
