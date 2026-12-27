using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Dust off the wheels on dry ground, for the eye only: nothing reads it, and the sensor cameras don't see it (ROS pictures stay as they were).
/// What raises it is the power the tread spends sliding over the soil (the soil model's pull times the slip speed) and, a little, plain rolling
/// speed; how much of it is fines depends on the ground (bentonite crust and hardpack are powder when broken, wash sand hardly has any).
/// All amounts are ESTIMATES by eye. One particle system for all wheels; standing still it costs one look at each wheel.
/// Esc > CAMERA > WHEEL DUST, or <c>--wheel-dust off|low|high</c>.
/// </summary>
[AddComponentMenu(""), DefaultExecutionOrder(900)]
public class WheelDust : MonoBehaviour
{
    /// <summary>0 off, 1 low, 2 high.</summary>
    public static int Level = 1;
    /// <summary>What it cost (Stopwatch ticks, frames counted) and how many puffs went up (tests).</summary>
    public static long Ticks; public static int Frames, Puffs;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Create()
    {
        if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) return;
        var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, "--wheel-dust");
        if (i >= 0 && i + 1 < a.Length) Level = a[i + 1] == "off" ? 0 : a[i + 1] == "high" ? 2 : 1;
        var go = new GameObject("Wheel dust") { hideFlags = HideFlags.DontSave };
        DontDestroyOnLoad(go);
        go.AddComponent<WheelDust>();
    }

    sealed class Source { public DriveWheel w; public float due; }
    readonly List<Source> sources = new List<Source>();
    ParticleSystem ps; Renderer drawn; Camera view; Color light = Color.white; float lookAgain;

    void OnEnable() { DriveWheel.Stepped += Know; Camera.onPreCull += OnlyForTheView; }
    void OnDisable() { DriveWheel.Stepped -= Know; Camera.onPreCull -= OnlyForTheView; }

    void Know(DriveWheel w)
    {
        for (int i = 0; i < sources.Count; i++) if (ReferenceEquals(sources[i].w, w)) return;
        sources.Add(new Source { w = w });
    }

    void OnlyForTheView(Camera c) { if (drawn != null) drawn.forceRenderingOff = c != view; }

    /// <summary>Share of the ground that is loose fines once a tread has broken it, 0..1 (ESTIMATES).</summary>
    static float Fines(GroundSpec g)
    {
        if (g == null) return 0;
        if (!g.deformable) return 0.1f;                         // rock: only what lies on it
        if (g.cohesion >= 2) return g.crustStrength > 30 ? 0.7f : 1f;      // hardpack; clay crust
        return g.cohesion < 0.6f ? 0.45f : 0.4f;                // gravel, talus; sand
    }

    void LateUpdate()
    {
        if (Level == 0) return;
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        if (Time.unscaledTime >= lookAgain)
        {
            lookAgain = Time.unscaledTime + 0.5f;
            view = SimMenu.ViewCam; light = DamageEffects.SceneLight();
        }
        float dt = Mathf.Min(Time.deltaTime, 0.05f), amount = Level == 1 ? 2.4f : 6.5f;
        for (int i = sources.Count - 1; i >= 0; i--)
        {
            var s = sources[i]; var w = s.w;
            if (w == null) { sources.RemoveAt(i); continue; }
            ref readonly var soil = ref w.Soil;
            if (!soil.handled || !soil.grounded || w.Detached || !w.isActiveAndEnabled) { s.due = 0; continue; }
            float tread = w.Speed * w.Radius, along = Vector3.Dot(w.Body.velocity, w.Contact.forward);
            float slip = Mathf.Abs(Mathf.Abs(tread) - Mathf.Abs(along)), scrub = Mathf.Abs(w.Contact.lateralVelocity);
            float power = Mathf.Abs(soil.traction) * slip + 0.4f * soil.load * scrub;      // W into the soil
            if (power < 1.5f && Mathf.Abs(tread) < 0.25f) { s.due = 0; continue; }
            float rate = amount * Fines(soil.ground) * Mathf.Min(16f, 0.3f * power + 3.5f * Mathf.Abs(tread));
            s.due += rate * dt * UnityEngine.Random.Range(0.4f, 1.6f);
            while (s.due >= 1) { s.due -= 1; Puff(w, soil, tread, power); }
        }
        Ticks += System.Diagnostics.Stopwatch.GetTimestamp() - t0; Frames++;
    }

    void Puff(DriveWheel w, in WheelSoilModel.Result soil, float tread, float power)
    {
        if (ps == null)
        {
            ps = DamageEffects.DustSystem("Wheel dust", transform, 700);
            drawn = ps.GetComponent<Renderer>();
        }
        var grains = SoilGrains.Get();
        Color c = grains != null ? grains.ColourOf(soil.ground, soil.point) : new Color(0.55f, 0.47f, 0.36f);
        // fines in the air scatter the sun: paler than the ground they come from (whose texture is grey: its tan comes from the terrain's tint map)
        c = Color.Lerp(c, new Color(0.88f, 0.79f, 0.66f), 0.75f) * light;
        float r() => UnityEngine.Random.value - 0.5f;
        float strength = Mathf.Clamp01(power / 40f);
        Vector3 back = -Mathf.Sign(tread) * w.Contact.forward, side = w.AxisWorld;
        // off the back of the contact, carried up a little by the tread
        Vector3 p = soil.point + back * (0.5f * soil.patchLength + 0.02f) + side * (r() * soil.patchWidth) + Vector3.up * 0.015f;
        Vector3 v = back * (Mathf.Min(Mathf.Abs(tread), 2f) * UnityEngine.Random.Range(0.25f, 0.7f)) + side * (r() * 0.4f) + Vector3.up * UnityEngine.Random.Range(0.12f, 0.3f + 0.4f * strength);
        ps.Emit(new ParticleSystem.EmitParams
        {
            position = p, velocity = v, startSize = UnityEngine.Random.Range(0.16f, 0.34f) * (0.8f + 0.6f * strength), startLifetime = UnityEngine.Random.Range(1.2f, 2.6f),
            rotation = UnityEngine.Random.Range(0, 360f), startColor = new Color(c.r, c.g, c.b, UnityEngine.Random.Range(0.26f, 0.42f) * (0.7f + 0.8f * strength)),
        }, 1);
        if (!ps.isPlaying) ps.Play();
        Puffs++;
    }
}
