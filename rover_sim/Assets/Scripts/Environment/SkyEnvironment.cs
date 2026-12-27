using UnityEngine;
using UnityEngine.Rendering;

/// <summary>
/// Time of day and weather for a scene with the mountain skybox (Shaders/MountainSkybox). The two are independent.
/// Change them in the inspector (also during Play), from the SimFlake > Environment menu, or in a player build with
/// --time-of-day sunrise|midday|sunset|night and --weather clear|cloudy.
///
/// skyMaterial is the scene's base look (mountain colours, cloud scale, seed). This works on a copy of it, so the
/// asset never changes; it also drives the sun light, ambient light, fog and the reflection cubemap.
/// </summary>
[ExecuteAlways]
public class SkyEnvironment : MonoBehaviour
{
    public enum TimeOfDay { Sunrise, Midday, Sunset, Night }
    public enum Weather { Clear, Cloudy }

    public TimeOfDay timeOfDay = TimeOfDay.Sunset;
    public Weather weather = Weather.Clear;
    [Tooltip("The scene's mountain sky material. Left unchanged; a copy gets the time-of-day settings.")]
    public Material skyMaterial;
    [Tooltip("Directional light used as the sun (moon at night). Found automatically if empty.")]
    public Light sun;
    [Tooltip("Haze density on a clear day. Cloudy days are hazier.")]
    public float baseFogDensity = 0.002f;

    struct Look
    {
        public float elevation, bearing;             // sun/moon: degrees above horizon, compass bearing (0 = +z north)
        public Color lightColor; public float lightIntensity;
        public Color ambientSky, ambientEquator, ambientGround, fog;
        public Color zenith, horizon, below, sunColor, disc, cloudLit, cloudShadow, landTint;
        public float sunGlow, sunSize, stars, alpenglow;
    }

    static Look Get(TimeOfDay t)
    {
        switch (t)
        {
            case TimeOfDay.Sunrise: return new Look
            {
                elevation = 8, bearing = 80,
                lightColor = new Color(1f, 0.78f, 0.58f), lightIntensity = 1.0f,
                ambientSky = new Color(0.45f, 0.47f, 0.58f), ambientEquator = new Color(0.60f, 0.50f, 0.43f), ambientGround = new Color(0.20f, 0.17f, 0.14f),
                fog = new Color(0.84f, 0.72f, 0.64f),
                zenith = new Color(0.24f, 0.38f, 0.64f), horizon = new Color(0.98f, 0.76f, 0.58f), below = new Color(0.40f, 0.33f, 0.29f),
                sunColor = new Color(1f, 0.78f, 0.52f), disc = new Color(2f, 1.85f, 1.5f), sunGlow = 1.0f, sunSize = 0.0004f, alpenglow = 1f,
                cloudLit = new Color(1f, 0.80f, 0.66f), cloudShadow = new Color(0.48f, 0.44f, 0.56f), landTint = new Color(1f, 0.93f, 0.88f),
            };
            case TimeOfDay.Midday: return new Look
            {
                elevation = 55, bearing = 190,
                lightColor = new Color(1f, 0.96f, 0.90f), lightIntensity = 1.05f,
                ambientSky = new Color(0.42f, 0.49f, 0.62f), ambientEquator = new Color(0.50f, 0.46f, 0.42f), ambientGround = new Color(0.26f, 0.20f, 0.15f),
                fog = new Color(0.78f, 0.77f, 0.75f),
                zenith = new Color(0.16f, 0.36f, 0.68f), horizon = new Color(0.80f, 0.80f, 0.78f), below = new Color(0.45f, 0.38f, 0.31f),
                sunColor = new Color(1f, 0.95f, 0.86f), disc = new Color(2f, 1.95f, 1.8f), sunGlow = 0.6f, sunSize = 0.0004f, alpenglow = 0.2f,
                cloudLit = new Color(0.98f, 0.97f, 0.95f), cloudShadow = new Color(0.66f, 0.68f, 0.76f), landTint = Color.white,
            };
            case TimeOfDay.Night: return new Look
            {
                elevation = 35, bearing = 150, // the light is the moon
                lightColor = new Color(0.62f, 0.70f, 0.95f), lightIntensity = 0.32f, // dim, but the course stays visible to cameras
                ambientSky = new Color(0.09f, 0.11f, 0.19f), ambientEquator = new Color(0.07f, 0.08f, 0.12f), ambientGround = new Color(0.03f, 0.03f, 0.04f),
                fog = new Color(0.04f, 0.05f, 0.09f),
                zenith = new Color(0.008f, 0.012f, 0.035f), horizon = new Color(0.05f, 0.07f, 0.13f), below = new Color(0.03f, 0.03f, 0.04f),
                sunColor = new Color(0.55f, 0.62f, 0.85f), disc = new Color(1.5f, 1.55f, 1.7f), sunGlow = 0.25f, sunSize = 0.0007f, stars = 1f,
                cloudLit = new Color(0.16f, 0.18f, 0.25f), cloudShadow = new Color(0.05f, 0.06f, 0.09f), landTint = new Color(0.10f, 0.12f, 0.18f),
            };
            default: return new Look // sunset
            {
                elevation = 7, bearing = 250,
                lightColor = new Color(1f, 0.70f, 0.45f), lightIntensity = 1.15f,
                ambientSky = new Color(0.42f, 0.42f, 0.52f), ambientEquator = new Color(0.55f, 0.43f, 0.36f), ambientGround = new Color(0.20f, 0.16f, 0.13f),
                fog = new Color(0.80f, 0.62f, 0.50f),
                zenith = new Color(0.20f, 0.30f, 0.55f), horizon = new Color(0.95f, 0.66f, 0.45f), below = new Color(0.36f, 0.30f, 0.27f),
                sunColor = new Color(1f, 0.72f, 0.42f), disc = new Color(2f, 1.84f, 1.5f), sunGlow = 1.1f, sunSize = 0.0004f, alpenglow = 1f,
                cloudLit = new Color(1f, 0.70f, 0.52f), cloudShadow = new Color(0.42f, 0.36f, 0.48f), landTint = new Color(1f, 0.90f, 0.85f),
            };
        }
    }

    static Color Grey(Color c, float amount, float scale = 1f)
    {
        float l = c.r * 0.3f + c.g * 0.55f + c.b * 0.15f;
        return Color.Lerp(c, new Color(l, l, l * 1.03f), amount) * scale;
    }

    Material instance;
    Cubemap reflection;

    /// <summary>Time of day picked on the title screen for the world being started: that world's SkyEnvironment takes it
    /// when it wakes (over its own and --time-of-day). Cleared once the world has loaded, used or not (worlds without a sky).</summary>
    public static TimeOfDay? Pending;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void HookSceneLoads() =>
        UnityEngine.SceneManagement.SceneManager.sceneLoaded += (scene, mode) => { if (FindObjectOfType<TitleScreen>() == null) Pending = null; };

    void Awake()
    {
        if (!Application.isEditor) ReadCommandLine();
        if (Pending.HasValue) timeOfDay = Pending.Value;
    }

    void OnEnable() => Apply();

    void OnDisable()
    {
        // hand the scene back its plain sky material, then free the copies
        if (skyMaterial && RenderSettings.skybox == instance) RenderSettings.skybox = skyMaterial;
        if (instance) DestroyImmediate(instance);
        if (reflection) DestroyImmediate(reflection);
    }

#if UNITY_EDITOR
    // OnValidate can't render, so apply right after it
    void OnValidate() => UnityEditor.EditorApplication.delayCall += () => { if (this && isActiveAndEnabled) Apply(); };
#endif

    void ReadCommandLine()
    {
        var a = System.Environment.GetCommandLineArgs();
        for (int i = 0; i < a.Length - 1; i++)
        {
            if (a[i] == "--time-of-day" && System.Enum.TryParse(a[i + 1], true, out TimeOfDay t)) timeOfDay = t;
            if (a[i] == "--weather" && System.Enum.TryParse(a[i + 1], true, out Weather w)) weather = w;
        }
    }

    /// <summary>Sets time of day and weather and applies them.</summary>
    public void Set(TimeOfDay t, Weather w) { timeOfDay = t; weather = w; Apply(); }

    /// <summary>Everything the scene shows for a time of day and weather, clouds worked in: what a change goes through.</summary>
    struct Shown
    {
        public Color zenith, horizon, below, sunColor, disc, landTint, cloudLit, cloudShadow;
        public float sunGlow, sunSize, stars, glow, cover, overcast;
        public Color light; public float intensity, shadow, elevation, bearing;
        public Color ambientSky, ambientEquator, ambientGround, fog; public float fogDensity, reflections;
        public bool night;
    }

    Shown Resolve(TimeOfDay time, bool cloudy)
    {
        var look = Get(time);
        return new Shown
        {
            zenith = cloudy ? Grey(look.zenith, 0.6f, 1.1f) : look.zenith,
            horizon = cloudy ? Grey(look.horizon, 0.6f, 0.95f) : look.horizon,
            below = look.below, sunColor = look.sunColor, disc = look.disc,
            sunGlow = look.sunGlow, sunSize = look.sunSize, stars = look.stars,
            glow = look.alpenglow * (cloudy ? 0.3f : 1f),
            landTint = cloudy ? Grey(look.landTint, 0.3f, 0.85f) : look.landTint,
            cloudLit = cloudy ? Grey(look.cloudLit, 0.6f, 0.85f) : look.cloudLit,
            cloudShadow = cloudy ? Grey(look.cloudShadow, 0.5f, 0.8f) : look.cloudShadow,
            cover = cloudy ? 0.85f : 0.15f, overcast = cloudy ? 0.75f : 0f,
            light = cloudy ? Grey(look.lightColor, 0.5f) : look.lightColor,
            intensity = look.lightIntensity * (cloudy ? 0.45f : 1f),
            shadow = cloudy ? 0.35f : 0.85f, elevation = look.elevation, bearing = look.bearing,
            // Overcast light is flatter: less sun, a little more (grey) sky.
            ambientSky = cloudy ? Grey(look.ambientSky, 0.6f, 1.1f) : look.ambientSky,
            ambientEquator = cloudy ? Grey(look.ambientEquator, 0.6f, 1.05f) : look.ambientEquator,
            ambientGround = cloudy ? Grey(look.ambientGround, 0.5f) : look.ambientGround,
            fogDensity = baseFogDensity * (cloudy ? 1.8f : 1f),
            fog = cloudy ? Grey(look.fog, 0.6f, 0.9f) : look.fog,
            reflections = time == TimeOfDay.Night ? 0.3f : 0.6f, night = time == TimeOfDay.Night,
        };
    }

    // ---- a change of time or weather while someone watches: a second or so instead of a cut (Blend)
    Shown shown, from; float blendT = 1, blendTime = 1; int blendFrames;

    /// <summary>Like <see cref="Set"/>, but the light, sky and haze go over to the new ones in this many seconds: the sun moves along the sky,
    /// into and out of the night it sets (or the moon does) and the other one rises. Can be changed again half way.
    /// <see cref="timeOfDay"/> and <see cref="weather"/> are the new ones at once.</summary>
    public void Blend(TimeOfDay t, Weather w, float seconds)
    {
        if (!Application.isPlaying || seconds <= 0 || !isActiveAndEnabled) { Set(t, w); return; }
        timeOfDay = t; weather = w;
        from = shown; blendT = 0; blendTime = seconds; blendFrames = 0;
    }

    /// <summary>The end of a <see cref="Blend"/> now.</summary>
    public void FinishBlend() { if (blendT < 1) Apply(); }

    void Update()
    {
        if (blendT >= 1 || !Application.isPlaying) return;
        blendT += Ease.Dt / blendTime;
        if (blendT >= 1) { Apply(); return; }
        var to = Resolve(timeOfDay, weather == Weather.Cloudy);
        Show(Mix(from, to, blendT));
        // the sky in the shiny things: a few times on the way (six small cube faces)
        if (++blendFrames % 8 == 0) UpdateReflections();
    }

    static Shown Mix(in Shown a, in Shown b, float t)
    {
        float k = Ease.InOut(t);
        Color C(Color x, Color y) => Color.Lerp(x, y, k);
        float F(float x, float y) => Mathf.Lerp(x, y, k);
        var m = new Shown
        {
            zenith = C(a.zenith, b.zenith), horizon = C(a.horizon, b.horizon), below = C(a.below, b.below), sunColor = C(a.sunColor, b.sunColor),
            disc = C(a.disc, b.disc), landTint = C(a.landTint, b.landTint), cloudLit = C(a.cloudLit, b.cloudLit), cloudShadow = C(a.cloudShadow, b.cloudShadow),
            sunGlow = F(a.sunGlow, b.sunGlow), sunSize = F(a.sunSize, b.sunSize), stars = a.stars < b.stars ? F(a.stars, b.stars) * k : F(a.stars, b.stars) * (1 - k),
            glow = F(a.glow, b.glow), cover = F(a.cover, b.cover), overcast = F(a.overcast, b.overcast),
            light = C(a.light, b.light), intensity = F(a.intensity, b.intensity), shadow = F(a.shadow, b.shadow),
            elevation = F(a.elevation, b.elevation), bearing = F(a.bearing, b.bearing),
            ambientSky = C(a.ambientSky, b.ambientSky), ambientEquator = C(a.ambientEquator, b.ambientEquator), ambientGround = C(a.ambientGround, b.ambientGround),
            fog = C(a.fog, b.fog), fogDensity = F(a.fogDensity, b.fogDensity), reflections = F(a.reflections, b.reflections), night = b.night,
        };
        if (a.night != b.night)
        {
            // sun and moon share one light: the old one sets, the light goes round below the horizon, the new one rises
            const float Low = -5f;
            m.elevation = t < 0.4f ? Mathf.Lerp(a.elevation, Low, Ease.InOut(t / 0.4f)) : t < 0.5f ? Low : Mathf.Lerp(Low, b.elevation, Ease.Out((t - 0.5f) / 0.5f));
            m.bearing = Mathf.Lerp(a.bearing, b.bearing, Ease.InOut((t - 0.4f) / 0.1f));
            m.light = t < 0.45f ? a.light : b.light;
            m.intensity = t < 0.45f ? a.intensity * (1 - Ease.InOut(t / 0.38f)) : b.intensity * Ease.InOut((t - 0.55f) / 0.45f);
            m.disc = t < 0.45f ? a.disc : b.disc; m.sunSize = t < 0.45f ? a.sunSize : b.sunSize;
        }
        return m;
    }

    public void Apply()
    {
        blendT = 1;
        Show(Resolve(timeOfDay, weather == Weather.Cloudy));
        UpdateReflections();
    }

    void Show(in Shown v)
    {
        shown = v;
        // --- sky material
        if (skyMaterial)
        {
            if (!instance || instance.shader != skyMaterial.shader)
            {
                if (instance) DestroyImmediate(instance);
                instance = new Material(skyMaterial) { name = skyMaterial.name + " (time of day)", hideFlags = HideFlags.DontSave };
            }
            else instance.CopyPropertiesFromMaterial(skyMaterial);
            instance.SetColor("_ZenithColor", v.zenith);
            instance.SetColor("_HorizonColor", v.horizon);
            instance.SetColor("_GroundColor", v.below);
            instance.SetColor("_SunColor", v.sunColor);
            instance.SetColor("_DiscColor", v.disc);
            instance.SetFloat("_SunGlow", v.sunGlow);
            instance.SetFloat("_SunSize", v.sunSize);
            instance.SetFloat("_StarIntensity", v.stars);
            instance.SetFloat("_GlowAmount", v.glow);
            instance.SetColor("_LandTint", v.landTint);
            instance.SetColor("_CloudLit", v.cloudLit);
            instance.SetColor("_CloudShadow", v.cloudShadow);
            instance.SetFloat("_CloudCover", v.cover);
            instance.SetFloat("_Overcast", v.overcast);
            RenderSettings.skybox = instance;
        }

        // --- sun (or moon)
        if (!sun) sun = RenderSettings.sun;
        if (!sun) foreach (var l in FindObjectsOfType<Light>()) if (l.type == LightType.Directional) { sun = l; break; }
        if (sun)
        {
            float el = v.elevation * Mathf.Deg2Rad, br = v.bearing * Mathf.Deg2Rad;
            var toSun = new Vector3(Mathf.Cos(el) * Mathf.Sin(br), Mathf.Sin(el), Mathf.Cos(el) * Mathf.Cos(br));
            sun.transform.rotation = Quaternion.LookRotation(-toSun);
            sun.color = v.light;
            sun.intensity = v.intensity;
            sun.shadows = LightShadows.Soft;
            sun.shadowStrength = v.shadow;
            RenderSettings.sun = sun;
        }

        // --- ambient light and haze
        RenderSettings.ambientMode = AmbientMode.Trilight;
        RenderSettings.ambientSkyColor = v.ambientSky;
        RenderSettings.ambientEquatorColor = v.ambientEquator;
        RenderSettings.ambientGroundColor = v.ambientGround;
        RenderSettings.fog = true;
        RenderSettings.fogMode = FogMode.ExponentialSquared;
        RenderSettings.fogDensity = v.fogDensity;
        RenderSettings.fogColor = v.fog;
    }

    /// <summary>Renders the sky into the reflection cubemap so shiny things reflect the current sky.</summary>
    void UpdateReflections()
    {
        if (!reflection) reflection = new Cubemap(64, TextureFormat.RGBA32, true) { name = "Sky reflection", hideFlags = HideFlags.DontSave };
        var go = new GameObject("sky reflection camera") { hideFlags = HideFlags.HideAndDontSave };
        var cam = go.AddComponent<Camera>();
        cam.enabled = false;
        cam.cullingMask = 0;
        cam.clearFlags = CameraClearFlags.Skybox;
        bool ok = cam.RenderToCubemap(reflection);
        DestroyImmediate(go);
        if (!ok) return; // no GPU (batchmode -nographics): keep whatever reflections the scene had
        RenderSettings.defaultReflectionMode = DefaultReflectionMode.Custom;
        RenderSettings.customReflection = reflection;
        RenderSettings.reflectionIntensity = shown.reflections;
    }
}
