using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Effects for gunfire and damage, all made in code: particle systems (sparks, smoke, fire, muzzle flash, dust), pellet
/// marks (small dark quads stuck to what was hit) and the sounds (gunshot, metal tink, the pop of a part dying),
/// synthesised once into AudioClips. Materials: Resources/Effects/ParticleAdditive + ParticleAlpha (legacy particle
/// shaders; being in Resources keeps the shaders in player builds), the soft round texture is generated here.
/// </summary>
public static class DamageEffects
{
    static Material additive, alpha, smokeMat, markMat;
    static Texture2D soft, cloud, hole;

    // A puff of smoke: a few octaves of value noise under a soft round falloff (a plain disc reads as a blob).
    static Texture2D Cloud()
    {
        if (cloud != null) return cloud;
        const int n = 128;
        cloud = new Texture2D(n, n, TextureFormat.RGBA32, true) { wrapMode = TextureWrapMode.Clamp, hideFlags = HideFlags.HideAndDontSave };
        var rng = new System.Random(11);
        var lattice = new float[33 * 33];
        for (int i = 0; i < lattice.Length; i++) lattice[i] = (float)rng.NextDouble();
        float Noise(float x, float y)
        {
            int xi = (int)x, yi = (int)y; float fx = x - xi, fy = y - yi;
            fx = fx * fx * (3 - 2 * fx); fy = fy * fy * (3 - 2 * fy);
            float L(int a, int b) => lattice[(b % 32) * 33 + (a % 32)];
            return Mathf.Lerp(Mathf.Lerp(L(xi, yi), L(xi + 1, yi), fx), Mathf.Lerp(L(xi, yi + 1), L(xi + 1, yi + 1), fx), fy);
        }
        var px = new Color[n * n];
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++)
        {
            float u = (x + 0.5f) / n, v = (y + 0.5f) / n;
            float f = 0, amp = 0.5f, fr = 4;
            for (int o = 0; o < 4; o++) { f += amp * Noise(u * fr + o * 7.3f, v * fr + o * 3.1f); amp *= 0.5f; fr *= 2; }
            float dx = u * 2 - 1, dy = v * 2 - 1, r = Mathf.Sqrt(dx * dx + dy * dy);
            float edge = Mathf.Clamp01(1 - r); edge = edge * edge * (3 - 2 * edge);
            float a = Mathf.Clamp01((f - 0.3f) * 2.2f) * edge;
            float shade = 0.75f + 0.25f * f;   // lumpy light and dark
            px[y * n + x] = new Color(shade, shade, shade, a);
        }
        cloud.SetPixels(px); cloud.Apply(true);
        return cloud;
    }

    static Texture2D Soft()
    {
        if (soft != null) return soft;
        const int n = 64;
        soft = new Texture2D(n, n, TextureFormat.RGBA32, false) { wrapMode = TextureWrapMode.Clamp, hideFlags = HideFlags.HideAndDontSave };
        var px = new Color[n * n];
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++)
        {
            float dx = (x + 0.5f) / n * 2 - 1, dy = (y + 0.5f) / n * 2 - 1;
            float r = Mathf.Sqrt(dx * dx + dy * dy);
            float a = Mathf.Clamp01(1 - r); a = a * a * (3 - 2 * a);
            px[y * n + x] = new Color(1, 1, 1, a);
        }
        soft.SetPixels(px); soft.Apply();
        return soft;
    }

    static Texture2D Hole()
    {
        if (hole != null) return hole;
        const int n = 32;
        hole = new Texture2D(n, n, TextureFormat.RGBA32, false) { wrapMode = TextureWrapMode.Clamp, hideFlags = HideFlags.HideAndDontSave };
        var px = new Color[n * n];
        var rng = new System.Random(7);
        for (int y = 0; y < n; y++) for (int x = 0; x < n; x++)
        {
            float dx = (x + 0.5f) / n * 2 - 1, dy = (y + 0.5f) / n * 2 - 1;
            float r = Mathf.Sqrt(dx * dx + dy * dy) * (0.9f + 0.2f * (float)rng.NextDouble());
            // dark centre, bright scuffed ring (bare metal / scorched paint), fading out
            Color c = r < 0.35f ? new Color(0.03f, 0.03f, 0.03f, 1) : r < 0.55f ? new Color(0.55f, 0.52f, 0.48f, 0.9f) : new Color(0.12f, 0.1f, 0.09f, Mathf.Clamp01((1 - r) * 2.2f));
            px[y * n + x] = c;
        }
        hole.SetPixels(px); hole.Apply();
        return hole;
    }

    static Material Load(string res, string shader)
    {
        var m = Resources.Load<Material>(res);
        m = m != null ? new Material(m) : new Material(Shader.Find(shader) ?? Shader.Find("Sprites/Default"));
        m.mainTexture = Soft();
        m.hideFlags = HideFlags.HideAndDontSave;
        return m;
    }
    static Material Additive => additive != null ? additive : additive = Load("Effects/ParticleAdditive", "Legacy Shaders/Particles/Additive");
    static Material Alpha => alpha != null ? alpha : alpha = Load("Effects/ParticleAlpha", "Legacy Shaders/Particles/Alpha Blended");
    static Material SmokeMat
    {
        get
        {
            if (smokeMat != null) return smokeMat;
            smokeMat = Load("Effects/ParticleAlpha", "Legacy Shaders/Particles/Alpha Blended");
            smokeMat.mainTexture = Cloud();
            return smokeMat;
        }
    }
    static Material MarkMat
    {
        get
        {
            if (markMat != null) return markMat;
            markMat = Load("Effects/ParticleAlpha", "Legacy Shaders/Particles/Alpha Blended");
            markMat.mainTexture = Hole();
            if (markMat.HasProperty("_TintColor")) markMat.SetColor("_TintColor", new Color(0.5f, 0.5f, 0.5f, 0.5f));   // x2 in the shader = as drawn
            markMat.renderQueue = 2460;   // after opaque geometry
            return markMat;
        }
    }

    // ------------------------------------------------------------------ particle systems

    static ParticleSystem NewSystem(string name, Vector3 pos, Quaternion rot, Transform parent, Material mat, bool loop)
    {
        var go = new GameObject(name);
        if (parent != null) go.transform.SetParent(parent, false);
        go.transform.SetPositionAndRotation(pos, rot);
        var ps = go.AddComponent<ParticleSystem>();
        ps.Stop(true, ParticleSystemStopBehavior.StopEmittingAndClear);
        var main = ps.main;
        main.loop = loop;
        main.playOnAwake = false;
        main.simulationSpace = ParticleSystemSimulationSpace.World;
        main.scalingMode = ParticleSystemScalingMode.Shape;   // a part's scale (a camera is a 3 cm scaled cube) must not shrink the smoke
        main.stopAction = loop ? ParticleSystemStopAction.None : ParticleSystemStopAction.Destroy;
        main.maxParticles = 500;
        var em = ps.emission; em.rateOverTime = 0;
        var r = go.GetComponent<ParticleSystemRenderer>();
        r.sharedMaterial = mat;
        r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        r.receiveShadows = false;
        return ps;
    }

    static ParticleSystem.MinMaxGradient Grad(Color a, Color b, float fadeIn = 0f)
    {
        var g = new Gradient();
        g.SetKeys(new[] { new GradientColorKey(a, 0), new GradientColorKey(b, 1) },
                  fadeIn > 0 ? new[] { new GradientAlphaKey(0, 0), new GradientAlphaKey(a.a, fadeIn), new GradientAlphaKey(a.a * 0.6f, 0.5f), new GradientAlphaKey(0, 1) }
                             : new[] { new GradientAlphaKey(a.a, 0), new GradientAlphaKey(b.a, 0.6f), new GradientAlphaKey(0, 1) });
        return new ParticleSystem.MinMaxGradient(g);
    }

    static void SparkLook(ParticleSystem ps, float speed)
    {
        var main = ps.main;
        main.startLifetime = new ParticleSystem.MinMaxCurve(0.15f, 0.55f);
        main.startSpeed = new ParticleSystem.MinMaxCurve(speed * 0.4f, speed);
        main.startSize = new ParticleSystem.MinMaxCurve(0.006f, 0.014f);
        main.startColor = new ParticleSystem.MinMaxGradient(new Color(1f, 0.85f, 0.45f), new Color(1f, 0.55f, 0.15f));
        main.gravityModifier = 1f;
        var col = ps.colorOverLifetime; col.enabled = true; col.color = Grad(new Color(1, 0.9f, 0.6f, 1), new Color(1, 0.3f, 0.05f, 0.6f));
        var r = ps.GetComponent<ParticleSystemRenderer>();
        r.renderMode = ParticleSystemRenderMode.Stretch;
        r.velocityScale = 0.04f; r.lengthScale = 1.5f;
        var shape = ps.shape; shape.shapeType = ParticleSystemShapeType.Cone; shape.angle = 55; shape.radius = 0.005f;
        var c = ps.collision; c.enabled = true; c.type = ParticleSystemCollisionType.World; c.bounce = 0.35f; c.dampen = 0.4f; c.lifetimeLoss = 0.3f;
        c.quality = ParticleSystemCollisionQuality.Low;
    }

    /// <summary>A shower of sparks, mostly along <paramref name="dir"/> (pellet hit on metal).</summary>
    public static void Sparks(Vector3 p, Vector3 dir, int count)
    {
        var ps = NewSystem("Sparks", p, Quaternion.LookRotation(dir.sqrMagnitude > 1e-6f ? dir : Vector3.up), null, Additive, false);
        SparkLook(ps, 5f);
        ps.Emit(count);
        ps.Play();
        Tink(p);
    }

    /// <summary>Dust thrown up where a pellet hits the ground.</summary>
    public static void Dust(Vector3 p, Vector3 normal, Color c)
    {
        var ps = NewSystem("Dust", p, Quaternion.LookRotation(normal), null, SmokeMat, false);
        var main = ps.main;
        main.startLifetime = new ParticleSystem.MinMaxCurve(0.6f, 1.4f);
        main.startSpeed = new ParticleSystem.MinMaxCurve(0.3f, 1.6f);
        main.startSize = new ParticleSystem.MinMaxCurve(0.05f, 0.14f);
        c.a = 0.7f; main.startColor = c;
        main.gravityModifier = 0.25f;
        var shape = ps.shape; shape.shapeType = ParticleSystemShapeType.Cone; shape.angle = 30; shape.radius = 0.01f;
        var sz = ps.sizeOverLifetime; sz.enabled = true; sz.size = new ParticleSystem.MinMaxCurve(1, AnimationCurve.Linear(0, 0.6f, 1, 2.2f));
        var col = ps.colorOverLifetime; col.enabled = true; col.color = Grad(c, new Color(c.r, c.g, c.b, 0));
        var vl = ps.limitVelocityOverLifetime; vl.enabled = true; vl.drag = 3f;
        ps.Emit(Random.Range(5, 9));
        ps.Play();
    }

    /// <summary>A part dying: a flash with a short light, a burst of sparks and a puff of smoke.</summary>
    public static void Burst(Vector3 p, float size)
    {
        var flash = NewSystem("Burst flash", p, Quaternion.identity, null, Additive, false);
        var fm = flash.main;
        fm.startLifetime = 0.12f; fm.startSpeed = 0; fm.startSize = new ParticleSystem.MinMaxCurve(size * 1.5f, size * 2.5f);
        fm.startColor = new Color(1f, 0.75f, 0.4f);
        var col = flash.colorOverLifetime; col.enabled = true; col.color = Grad(new Color(1, 0.8f, 0.5f, 1), new Color(1, 0.3f, 0.1f, 0));
        AddLight(flash, new Color(1f, 0.6f, 0.3f), 4f, 6f);
        flash.Emit(3); flash.Play();

        var sp = NewSystem("Burst sparks", p, Quaternion.LookRotation(Vector3.up), null, Additive, false);
        SparkLook(sp, 6f);
        var sh = sp.shape; sh.angle = 80;
        sp.Emit(40); sp.Play();

        var sm = NewSystem("Burst smoke", p, Quaternion.LookRotation(Vector3.up), null, SmokeMat, false);
        SmokeLook(sm, size * 1.5f, true);
        var m = sm.main; m.startSpeed = new ParticleSystem.MinMaxCurve(0.3f, 1.2f);
        sm.Emit(12); sm.Play();
        Pop(p);
    }

    static void AddLight(ParticleSystem ps, Color c, float range, float intensity)
    {
        var lg = new GameObject("light").AddComponent<Light>();
        lg.transform.SetParent(ps.transform, false);
        lg.type = LightType.Point; lg.color = c; lg.range = range; lg.intensity = intensity; lg.shadows = LightShadows.None;
        lg.gameObject.SetActive(false);   // a template only
        var l = ps.lights; l.enabled = true; l.light = lg; l.ratio = 1f; l.maxLights = 2; l.useParticleColor = false;
        l.sizeAffectsRange = false; l.alphaAffectsIntensity = true;
    }

    static void SmokeLook(ParticleSystem ps, float size, bool dark)
    {
        var main = ps.main;
        main.startLifetime = new ParticleSystem.MinMaxCurve(3f, 5f);
        main.startSpeed = new ParticleSystem.MinMaxCurve(0.2f, 0.45f);
        main.startSize = new ParticleSystem.MinMaxCurve(size * 0.35f, size * 0.7f);
        main.startRotation = new ParticleSystem.MinMaxCurve(0, Mathf.PI * 2);
        main.gravityModifier = -0.04f;   // warm: rises
        Color a = dark ? new Color(0.17f, 0.16f, 0.15f, 0.6f) : new Color(0.5f, 0.49f, 0.47f, 0.3f);
        Color b = dark ? new Color(0.3f, 0.29f, 0.28f, 0f) : new Color(0.6f, 0.6f, 0.58f, 0f);
        var col = ps.colorOverLifetime; col.enabled = true; col.color = Grad(a, b, 0.08f);
        var sz = ps.sizeOverLifetime; sz.enabled = true; sz.size = new ParticleSystem.MinMaxCurve(1, AnimationCurve.EaseInOut(0, 0.4f, 1, 3.2f));
        var rot = ps.rotationOverLifetime; rot.enabled = true; rot.z = new ParticleSystem.MinMaxCurve(-0.6f, 0.6f);
        var noise = ps.noise; noise.enabled = true; noise.strength = 0.25f; noise.frequency = 0.6f; noise.quality = ParticleSystemNoiseQuality.Low;
        var shape = ps.shape; shape.shapeType = ParticleSystemShapeType.Sphere; shape.radius = Mathf.Max(0.01f, size * 0.15f);
    }

    /// <summary>Smoke rising from a damaged / destroyed part until it is repaired (destroy the returned object).</summary>
    public static GameObject Smoke(Transform parent, Vector3 local, float size, bool dark = false)
    {
        var ps = NewSystem("Smoke", parent.TransformPoint(local), Quaternion.LookRotation(Vector3.up), parent, SmokeMat, true);
        SmokeLook(ps, size, dark);
        var em = ps.emission; em.rateOverTime = dark ? 22f : 8f;   // overlapping puffs read as one plume
        ps.Play();
        return ps.gameObject;
    }

    /// <summary>Electrical sparks spitting out now and then (a shorted board) until repaired.</summary>
    public static GameObject SparkFountain(Transform parent, Vector3 local, float intensity)
    {
        var ps = NewSystem("Shorting", parent.TransformPoint(local), Quaternion.LookRotation(Vector3.up), parent, Additive, true);
        SparkLook(ps, 3.5f);
        var em = ps.emission;
        em.SetBursts(new[] { new ParticleSystem.Burst(0f, (short)(4 * intensity), (short)(14 * intensity), 1000, 0.35f) { probability = 0.45f } });
        ps.Play();
        return ps.gameObject;
    }

    /// <summary>Small flames with a flickering light (the electronics bay burning).</summary>
    public static GameObject Fire(Transform parent, Vector3 local, float size)
    {
        var ps = NewSystem("Fire", parent.TransformPoint(local), Quaternion.LookRotation(Vector3.up), parent, Additive, true);
        var main = ps.main;
        main.startLifetime = new ParticleSystem.MinMaxCurve(0.35f, 0.7f);
        main.startSpeed = new ParticleSystem.MinMaxCurve(0.2f, 0.6f);
        main.startSize = new ParticleSystem.MinMaxCurve(size * 0.4f, size);
        main.startRotation = new ParticleSystem.MinMaxCurve(0, Mathf.PI * 2);
        main.gravityModifier = -0.15f;
        var col = ps.colorOverLifetime; col.enabled = true; col.color = Grad(new Color(1f, 0.75f, 0.3f, 0.9f), new Color(0.8f, 0.15f, 0.02f, 0f), 0.1f);
        var sz = ps.sizeOverLifetime; sz.enabled = true; sz.size = new ParticleSystem.MinMaxCurve(1, AnimationCurve.Linear(0, 1, 1, 0.2f));
        var shape = ps.shape; shape.shapeType = ParticleSystemShapeType.Sphere; shape.radius = size * 0.4f;
        var em = ps.emission; em.rateOverTime = 30f;
        AddLight(ps, new Color(1f, 0.55f, 0.2f), 3f, 1.2f);
        var l = ps.lights; l.ratio = 0.1f; l.maxLights = 1;
        ps.Play();
        return ps.gameObject;
    }

    /// <summary>Muzzle flash, blast smoke and a short light at the muzzle (<paramref name="size"/>: 1 = a 12 gauge, less for a pistol).</summary>
    public static void Muzzle(Vector3 p, Vector3 dir, float size = 1f)
    {
        var rot = Quaternion.LookRotation(dir);
        var flash = NewSystem("Muzzle flash", p, rot, null, Additive, false);
        var fm = flash.main;
        fm.startLifetime = new ParticleSystem.MinMaxCurve(0.03f, 0.06f);
        fm.startSpeed = new ParticleSystem.MinMaxCurve(4f, 14f);
        fm.startSize = new ParticleSystem.MinMaxCurve(0.06f * size, 0.16f * size);
        fm.startColor = new Color(1f, 0.8f, 0.45f);
        var sh = flash.shape; sh.shapeType = ParticleSystemShapeType.Cone; sh.angle = 12; sh.radius = 0.008f;
        var col = flash.colorOverLifetime; col.enabled = true; col.color = Grad(new Color(1, 0.9f, 0.6f, 1), new Color(1, 0.4f, 0.1f, 0));
        AddLight(flash, new Color(1f, 0.75f, 0.45f), 6f * size, 5f);
        var l = flash.lights; l.ratio = 0.2f; l.maxLights = 1;
        flash.Emit(Mathf.Max(4, Mathf.RoundToInt(14 * size))); flash.Play();

        var smoke = NewSystem("Muzzle smoke", p, rot, null, SmokeMat, false);
        SmokeLook(smoke, 0.18f * size, false);
        var sm = smoke.main; sm.startSpeed = new ParticleSystem.MinMaxCurve(0.5f, 2.5f); sm.startLifetime = new ParticleSystem.MinMaxCurve(0.8f, 1.8f);
        var vl = smoke.limitVelocityOverLifetime; vl.enabled = true; vl.drag = 2.5f;
        var ss = smoke.shape; ss.shapeType = ParticleSystemShapeType.Cone; ss.angle = 15; ss.radius = 0.01f;
        smoke.Emit(Mathf.Max(3, Mathf.RoundToInt(10 * size))); smoke.Play();
    }

    // ------------------------------------------------------------------ pellet marks

    const int MaxMarks = 400;
    static readonly Queue<GameObject> marks = new Queue<GameObject>();

    /// <summary>A pellet hole stuck to <paramref name="parent"/> (moves with it; the oldest go when there are too many).</summary>
    public static void Mark(Vector3 p, Vector3 normal, Transform parent)
    {
        if (normal.sqrMagnitude < 1e-6f) return;
        var q = GameObject.CreatePrimitive(PrimitiveType.Quad);
        q.name = "Pellet mark";
        Object.Destroy(q.GetComponent<Collider>());
        var r = q.GetComponent<Renderer>();
        r.sharedMaterial = MarkMat;
        r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        q.transform.SetPositionAndRotation(p + normal * 0.0015f, Quaternion.LookRotation(-normal) * Quaternion.Euler(0, 0, Random.Range(0, 360f)));
        float s = Random.Range(0.012f, 0.02f);
        q.transform.localScale = new Vector3(s, s, s);
        if (parent != null) q.transform.SetParent(parent, true);
        marks.Enqueue(q);
        while (marks.Count > MaxMarks) { var o = marks.Dequeue(); if (o != null) Object.Destroy(o); }
    }

    /// <summary>Remove the pellet marks on <paramref name="t"/> (repair).</summary>
    public static void ClearMarks(Transform t)
    {
        if (t == null) return;
        foreach (Transform c in t) if (c != null && c.name == "Pellet mark") Object.Destroy(c.gameObject);
    }

    // ------------------------------------------------------------------ sounds (synthesised once)

    static AudioClip shotClip, tinkClip, popClip;
    const int Rate = 48000;

    static float Gain => Application.isBatchMode || SimAudio.Muted ? 0 : SimAudio.Master;

    /// <summary>Play a one-shot clip at a point (3D, real distance rolloff).</summary>
    public static void Play(AudioClip clip, Vector3 p, float volume, float pitch = 1f, float minDistance = 2f)
    {
        float g = Gain * volume;
        if (clip == null || g <= 0) return;
        var go = new GameObject("One-shot " + clip.name);
        go.transform.position = p;
        var src = go.AddComponent<AudioSource>();
        src.clip = clip; src.volume = Mathf.Clamp01(g); src.pitch = pitch;
        src.spatialBlend = 1f; src.rolloffMode = AudioRolloffMode.Logarithmic; src.minDistance = minDistance; src.maxDistance = 800f;
        src.dopplerLevel = 0;
        src.Play();
        Object.Destroy(go, clip.length / Mathf.Max(pitch, 0.1f) + 0.2f);
    }

    static AudioClip Make(string name, float seconds, System.Func<int, float, System.Random, float> f)
    {
        int n = Mathf.CeilToInt(seconds * Rate);
        var data = new float[n];
        var rng = new System.Random(name.GetHashCode());
        float peak = 1e-6f;
        for (int i = 0; i < n; i++) { data[i] = f(i, i / (float)Rate, rng); peak = Mathf.Max(peak, Mathf.Abs(data[i])); }
        for (int i = 0; i < n; i++) data[i] *= 0.95f / peak;
        var c = AudioClip.Create(name, n, 1, Rate, false);
        c.SetData(data, 0);
        return c;
    }

    static float N(System.Random r) => (float)(r.NextDouble() * 2 - 1);

    /// <summary>12-gauge report: a sharp crack (the muzzle blast N-wave), a low boom, a rough decaying roar and a late
    /// slap back off the terrain.</summary>
    public static AudioClip ShotClip
    {
        get
        {
            if (shotClip != null) return shotClip;
            float lp1 = 0, lp2 = 0, lpEcho = 0;
            shotClip = Make("shotgun", 1.6f, (i, t, r) =>
            {
                float crack = t < 0.0025f ? (t < 0.00125f ? 1f : -1f) * (1 - t / 0.0025f) : 0;
                float n = N(r);
                lp1 += (n - lp1) * 0.35f;                  // ~3 kHz
                lp2 += (n - lp2) * 0.04f;                  // ~300 Hz
                float roar = lp1 * Mathf.Exp(-t / 0.05f) * 0.9f + lp2 * Mathf.Exp(-t / 0.25f) * 2.2f;
                float boom = Mathf.Sin(2 * Mathf.PI * (75f - 20f * t) * t) * Mathf.Exp(-t / 0.12f) * 0.8f;
                float te = t - 0.35f;
                lpEcho += (n - lpEcho) * 0.02f;
                float echo = te > 0 ? lpEcho * Mathf.Exp(-te / 0.3f) * 1.6f * Mathf.Min(1, te / 0.03f) : 0;
                return crack * 1.2f + roar + boom + echo;
            });
            return shotClip;
        }
    }

    static AudioClip TinkClip => tinkClip != null ? tinkClip : tinkClip = Make("tink", 0.12f, (i, t, r) =>
        (Mathf.Sin(2 * Mathf.PI * 3100 * t) + 0.6f * Mathf.Sin(2 * Mathf.PI * 4870 * t) + 0.3f * N(r) * Mathf.Exp(-t / 0.003f)) * Mathf.Exp(-t / 0.025f));

    static AudioClip PopClip
    {
        get
        {
            if (popClip != null) return popClip;
            float lp = 0;
            popClip = Make("pop", 0.9f, (i, t, r) =>
            {
                float n = N(r); lp += (n - lp) * 0.08f;
                float crackle = r.NextDouble() < 0.004 * Mathf.Exp(-t / 0.4f) ? N(r) * 3f : 0;   // electrical crackle
                return lp * 3f * Mathf.Exp(-t / 0.08f) + crackle + n * 0.3f * Mathf.Exp(-t / 0.3f);
            });
            return popClip;
        }
    }

    public static void Tink(Vector3 p) => Play(TinkClip, p, 0.35f, Random.Range(0.75f, 1.3f), 1f);
    public static void Pop(Vector3 p) => Play(PopClip, p, 0.8f, Random.Range(0.9f, 1.1f), 1.5f);
    public static void Shot(Vector3 p) => Play(ShotClip, p, 1f, Random.Range(0.96f, 1.04f), 4f);
    /// <summary>Hammer falling on an empty chamber.</summary>
    public static void Click(Vector3 p) => Play(TinkClip, p, 0.22f, Random.Range(1.9f, 2.1f), 1f);
}
