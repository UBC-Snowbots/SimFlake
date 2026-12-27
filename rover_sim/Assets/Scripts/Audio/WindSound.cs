using SimFlake.Audio;
using UnityEngine;

/// <summary>
/// The wind in the listener's ears (part Wind): two sources inside the head, one per ear, from <see cref="WindModel"/> and how fast the
/// listener moves through it. More in the ear it blows into, dull in the closed helmet, silent indoors
/// (<see cref="Mixer.roomRt60"/> &gt; 0) and on the title. Clouds bring half as much wind again (<see cref="SkyEnvironment"/>).
/// </summary>
public class WindSound : MonoBehaviour
{
    readonly SoundSource[] src = new SoundSource[2]; readonly WindRecipe[] wind = new WindRecipe[2];
    Vector3 lastEar, vel; float shelter = -1, strength = 1, look; bool title;
    /// <summary>m/s past the ears now, 0 indoors.</summary>
    public float AirSpeed { get; private set; }

    void Awake()
    {
        for (int i = 0; i < 2; i++)
        {
            src[i] = SoundSource.Create<OneShotSource>(transform, Vector3.zero, i == 0 ? "Sound (wind, left ear)" : "Sound (wind, right ear)");
            src[i].Emitter.inside = true; wind[i] = new WindRecipe(src[i].Synth, (int)SimAudio.Part.Wind);
            // low turbulence reaches both ears a little
            src[i].Emitter.insideL = i == 0 ? 1f : 0.12f; src[i].Emitter.insideR = i == 0 ? 0.12f : 1f;
        }
    }

    void LateUpdate()
    {
        float dt = Time.deltaTime; if (dt <= 0) return;
        if (Time.unscaledTime > look)
        {
            look = Time.unscaledTime + 1f; var sky = FindObjectOfType<SkyEnvironment>();
            strength = sky != null && sky.weather == SkyEnvironment.Weather.Cloudy ? 1.5f : 1f; title = FindObjectOfType<TitleScreen>() != null;
        }
        var ear = SimAudio.Mixer.ear;
        Vector3 v = (ear.pos - lastEar) / dt; lastEar = ear.pos;
        // your own speed only counts in your own head: a camera flying after someone feels no wind
        if (!(Actor.Current is AstronautController a) || a.view != AstronautController.ViewMode.FirstPerson) v = Vector3.zero;
        if (v.sqrMagnitude < 30f * 30f) vel = Vector3.Lerp(vel, v, 1 - Mathf.Exp(-dt / 0.25f));      // (a camera cut is no wind)
        float room = title || SimAudio.Mixer.roomRt60 > 0.05f ? 1 : 0;
        shelter = shelter < 0 ? room : Mathf.MoveTowards(shelter, room, dt / 0.8f);
        double t = Time.timeAsDouble;
        Vector3 blow = Quaternion.Euler(0, WindModel.From(t) + 180, 0) * Vector3.forward * WindModel.Speed(t, strength), air = blow - vel;
        float u = air.magnitude; AirSpeed = u * (1 - shelter);
        // the ear turned into it gets the most, the one in the head's lee the least
        float side = u > 0.1f ? Vector3.Dot(-air / u, ear.right) : 0;
        wind[0].Blow(u * (1 - 0.14f * side), ear.helmet, shelter); wind[1].Blow(u * (1 + 0.14f * side), ear.helmet, shelter);
    }
}
