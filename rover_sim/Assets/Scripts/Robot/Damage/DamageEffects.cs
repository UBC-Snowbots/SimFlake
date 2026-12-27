using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Effects for gunfire and damage, all made in code: particle systems (sparks, smoke, fire, dust: DamageParticles.cs; muzzle flash here), pellet
/// marks (small dark quads stuck to what was hit); the sounds that go with them are GunSounds'. Materials: Resources/Effects/ParticleAdditive + ParticleAlpha (legacy particle
/// shaders; being in Resources keeps the shaders in player builds), the soft round texture is generated here.
/// </summary>
public static partial class DamageEffects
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

    /// <summary>What comes out of a muzzle (<paramref name="size"/>: 1 = a 12 gauge, less for a pistol): the ball of burning gas at the
    /// muzzle, gone in two or three frames, and a tongue ahead of it; a few grains of powder still burning (they fly metres and
    /// go out); the smoke, thrown out fast and stopped by the air within a metre (~8/s drag), where it spreads, thins and
    /// drifts up. Sizes and times are estimates from high-speed pictures of short 12 gauge barrels.</summary>
    public static void Muzzle(Vector3 p, Vector3 dir, float size = 1f)
    {
        var rot = Quaternion.LookRotation(dir);
        // the tongue: jets of gas, each a streak
        var flash = NewSystem("Muzzle flash", p, rot, null, Additive, false);
        var fm = flash.main;
        fm.startLifetime = new ParticleSystem.MinMaxCurve(0.025f, 0.055f);
        fm.startSpeed = new ParticleSystem.MinMaxCurve(4f, 16f);
        fm.startSize = new ParticleSystem.MinMaxCurve(0.05f * size, 0.13f * size);
        fm.startRotation = new ParticleSystem.MinMaxCurve(0, Mathf.PI * 2);
        fm.startColor = new Color(1f, 0.8f, 0.45f);
        var sh = flash.shape; sh.shapeType = ParticleSystemShapeType.Cone; sh.angle = 11; sh.radius = 0.008f;
        var warm = Grad(new Color(1, 0.9f, 0.6f, 1), new Color(1, 0.4f, 0.1f, 0));
        var col = flash.colorOverLifetime; col.enabled = true; col.color = warm;
        AddLight(flash, new Color(1f, 0.75f, 0.45f), 6f * size, 5f);
        var l = flash.lights; l.ratio = 0.2f; l.maxLights = 1;
        flash.Emit(Mathf.Max(5, Mathf.RoundToInt(16 * size)));
        // the ball: a few big soft puffs of light right at the muzzle, growing as they go out
        var ball = new ParticleSystem.EmitParams { applyShapeToPosition = false };
        for (int i = 0; i < 3; i++)
        {
            ball.position = p + dir * (0.03f + 0.05f * i) * size;
            ball.velocity = dir * (1.5f + 1.5f * i);
            ball.startSize = (0.24f - 0.05f * i) * size * Random.Range(0.85f, 1.15f);
            ball.startLifetime = 0.035f + 0.008f * i;
            ball.startColor = new Color(1f, 0.86f, 0.6f, 0.9f);
            flash.Emit(ball, 1);
        }
        var fs = flash.sizeOverLifetime; fs.enabled = true; fs.size = new ParticleSystem.MinMaxCurve(1, AnimationCurve.EaseInOut(0, 0.6f, 1, 1.35f));
        flash.Play();

        if (size > 0.8f) EmitSparks(p, dir, Random.Range(7, 13), 11f, 14f);      // powder still burning

        var smoke = NewSystem("Muzzle smoke", p, rot, null, SmokeMat, false);
        SmokeLook(smoke, 0.4f * size, false);
        var sc = smoke.colorOverLifetime; sc.color = Grad(new Color(0.66f, 0.65f, 0.63f, 0.34f), new Color(0.72f, 0.72f, 0.7f, 0f), 0.02f);
        var sm = smoke.main; sm.startSpeed = new ParticleSystem.MinMaxCurve(1.5f, 8f); sm.startLifetime = new ParticleSystem.MinMaxCurve(0.9f, 2.2f);
        var vl = smoke.limitVelocityOverLifetime; vl.enabled = true; vl.limit = 0.12f; vl.dampen = 0.14f; vl.drag = 2.5f;
        var ss = smoke.shape; ss.shapeType = ParticleSystemShapeType.Cone; ss.angle = 11; ss.radius = 0.01f;
        smoke.Emit(Mathf.Max(5, Mathf.RoundToInt(15 * size))); smoke.Play();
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

    // ------------------------------------------------------------------ sounds (GunSounds.cs)

    public static void Tink(Vector3 p) => GunSounds.Tink(p);
    public static void Pop(Vector3 p) => GunSounds.Pop(p);
    public static void Shot(Vector3 p) => GunSounds.ShotgunShot(p);
    /// <summary>Hammer falling on an empty chamber.</summary>
    public static void Click(Vector3 p) => GunSounds.DryFire(p);
}
