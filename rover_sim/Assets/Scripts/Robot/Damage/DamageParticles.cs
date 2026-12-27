using UnityEngine;

/// <summary>
/// How the sparks, dust, smoke and flames move. Single shots (a pellet on metal, dust, a part dying) go into a few shared systems made
/// once, so a shotgun blast makes no objects. Plumes, shorts and flames belong to the part they come from.
///
/// The motion: hot steel grains cool from yellow-white to dark red, slow down in the air and skip over the ground; what a pellet throws up is
/// a fine cloud that stops within a few decimetres and hangs, plus grit that flies on and falls; smoke leaves fast, loses its lift as it
/// mixes with cold air, spreads with the root of its age and drifts off with a light wind. Numbers are ESTIMATES by eye against slow-motion footage's
/// general look, none of it is fed back into the physics.
/// </summary>
public static partial class DamageEffects
{
    static ParticleSystem sparkPool, dustPool, gritPool, flashPool, puffPool, chipPool;
    static Material flameMat, gritMat;

    /// <summary>Which way the smoke drifts (m/s2 of push on it): the same for every plume.</summary>
    static readonly Vector3 Wind = new Vector3(0.10f, 0, 0.045f);

    // flames: licks with ragged edges, not discs
    static Material FlameMat
    {
        get
        {
            if (flameMat != null) return flameMat;
            flameMat = Load("Effects/ParticleAdditive", "Legacy Shaders/Particles/Additive");
            flameMat.mainTexture = Cloud();
            return flameMat;
        }
    }

    static ParticleSystem Pool(ref ParticleSystem ps, string name, Material mat, int max)
    {
        if (ps != null) return ps;
        ps = NewSystem(name, Vector3.zero, Quaternion.identity, null, mat, true);
        ps.gameObject.hideFlags = HideFlags.DontSave;
        var main = ps.main; main.maxParticles = max; main.startSpeed = 0;
        var shape = ps.shape; shape.enabled = false;
        // a frustum check against a system's bounds is one thing, a paused cloud that jumps when you look round again another
        main.cullingMode = ParticleSystemCullingMode.AlwaysSimulate;
        return ps;
    }

    static AnimationCurve Curve(params float[] tv)
    {
        var k = new Keyframe[tv.Length / 2];
        for (int i = 0; i < k.Length; i++) k[i] = new Keyframe(tv[2 * i], tv[2 * i + 1]);
        var c = new AnimationCurve(k);
        for (int i = 0; i < k.Length; i++) c.SmoothTangents(i, 0);
        return c;
    }

    static Gradient Fade(Color a, Color b, Color c, params float[] alpha)
    {
        var g = new Gradient();
        var al = new GradientAlphaKey[alpha.Length / 2];
        for (int i = 0; i < al.Length; i++) al[i] = new GradientAlphaKey(alpha[2 * i + 1], alpha[2 * i]);
        g.SetKeys(new[] { new GradientColorKey(a, 0), new GradientColorKey(b, 0.4f), new GradientColorKey(c, 1) }, al);
        return g;
    }

    /// <summary>What a lit white thing would look like in this scene now: the particles aren't lit, so dust would glow at night.</summary>
    public static Color SceneLight()
    {
        Color a = RenderSettings.ambientMode == UnityEngine.Rendering.AmbientMode.Trilight ? 0.5f * (RenderSettings.ambientSkyColor + RenderSettings.ambientEquatorColor)
                : RenderSettings.ambientMode == UnityEngine.Rendering.AmbientMode.Flat ? RenderSettings.ambientLight
                : new Color(RenderSettings.ambientProbe[0, 0], RenderSettings.ambientProbe[1, 0], RenderSettings.ambientProbe[2, 0]);
        var sun = RenderSettings.sun;
        if (sun != null && sun.isActiveAndEnabled) a += sun.color * (sun.intensity * 0.7f * Mathf.Clamp01(-sun.transform.forward.y * 1.5f + 0.1f));
        return new Color(Mathf.Clamp(a.r, 0.03f, 1.1f), Mathf.Clamp(a.g, 0.03f, 1.1f), Mathf.Clamp(a.b, 0.03f, 1.1f), 1);
    }

    /// <summary>A system of hanging dust to emit into (<see cref="WheelDust"/>).</summary>
    public static ParticleSystem DustSystem(string name, Transform parent, int max)
    {
        ParticleSystem ps = null;
        Pool(ref ps, name, SmokeMat, max);
        ps.transform.SetParent(parent, false);
        HangingLook(ps, 2.2f, 0.10f, Fade(Color.white, Color.white, Color.white, 0, 0, 0.08f, 1, 0.35f, 0.6f, 0.7f, 0.2f, 1, 0), 1f);
        return ps;
    }

    /// <summary>A direction within <paramref name="spread"/> degrees of <paramref name="axis"/>, denser towards it.</summary>
    static Vector3 Around(Vector3 axis, float spread)
    {
        var q = axis.sqrMagnitude > 1e-6f ? Quaternion.LookRotation(axis) : Quaternion.LookRotation(Vector3.up);
        return q * (Quaternion.Euler(0, 0, Random.value * 360) * Quaternion.Euler(spread * Mathf.Sqrt(Random.value) * Random.Range(0.6f, 1f), 0, 0) * Vector3.forward);
    }

    // ------------------------------------------------------------------ sparks

    static void SparkMotion(ParticleSystem ps)
    {
        var main = ps.main; main.gravityModifier = 1f;
        // cooling: yellow-white, orange, dark red; the light goes with the fourth power of the temperature, so it dies away late and quickly
        var col = ps.colorOverLifetime; col.enabled = true;
        col.color = Fade(new Color(1f, 0.93f, 0.72f), new Color(1f, 0.62f, 0.2f), new Color(0.75f, 0.12f, 0.02f), 0, 1, 0.55f, 0.9f, 0.85f, 0.45f, 1, 0);
        var sz = ps.sizeOverLifetime; sz.enabled = true; sz.size = new ParticleSystem.MinMaxCurve(1, Curve(0, 1, 0.6f, 0.8f, 1, 0.35f));
        var lim = ps.limitVelocityOverLifetime; lim.enabled = true; lim.limit = 1000; lim.drag = 1.6f; lim.multiplyDragByParticleSize = false; lim.multiplyDragByParticleVelocity = true;
        var r = ps.GetComponent<ParticleSystemRenderer>();
        r.renderMode = ParticleSystemRenderMode.Stretch; r.velocityScale = 0.035f; r.lengthScale = 1.4f;       // a streak = 1/30 s of flight, like a camera's shutter
        var c = ps.collision; c.enabled = true; c.type = ParticleSystemCollisionType.World; c.quality = ParticleSystemCollisionQuality.Low;
        c.bounce = new ParticleSystem.MinMaxCurve(0.25f, 0.6f); c.dampen = new ParticleSystem.MinMaxCurve(0.1f, 0.4f); c.lifetimeLoss = 0.25f; c.radiusScale = 0.2f;
    }

    static void EmitSparks(Vector3 p, Vector3 dir, int count, float speed, float spread)
    {
        bool made = sparkPool == null;
        var ps = Pool(ref sparkPool, "Sparks", Additive, 600);
        if (made) SparkMotion(ps);
        for (int i = 0; i < count; i++)
        {
            // many slow ones close by, a few fast ones that draw the long lines
            float fast = Random.value; fast *= fast;
            var e = new ParticleSystem.EmitParams { position = p, velocity = Around(dir, spread) * (speed * Mathf.Lerp(0.25f, 1.5f, fast)) };
            e.startSize = Random.Range(0.007f, 0.016f);
            e.startLifetime = Random.Range(0.12f, 0.45f) + 0.35f * fast;
            e.startColor = Color.white;
            ps.Emit(e, 1);
        }
        ps.Play();
    }

    /// <summary>A shower of sparks, mostly along <paramref name="dir"/> (pellet hit on metal).</summary>
    public static void Sparks(Vector3 p, Vector3 dir, int count)
    {
        EmitSparks(p, dir, count, 5f, 55);
        if (GunSounds.Shooting) GunSounds.PelletHit(p, SimFlake.Audio.ImpactRecipe.On.Metal); else Tink(p);
    }

    // ------------------------------------------------------------------ dust

    static void HangingLook(ParticleSystem ps, float drag, float lift, Gradient fade, float grow, float liftLeft = 0.12f, float wind = 0.3f)
    {
        var col = ps.colorOverLifetime; col.enabled = true; col.color = fade;
        // a puff spreads with the root of its age: quickly at first
        var sz = ps.sizeOverLifetime; sz.enabled = true; sz.size = new ParticleSystem.MinMaxCurve(grow, Curve(0, 0.22f, 0.12f, 0.5f, 0.4f, 0.76f, 1, 1));
        var lim = ps.limitVelocityOverLifetime; lim.enabled = true; lim.limit = 1000; lim.drag = drag; lim.multiplyDragByParticleSize = false;
        lim.multiplyDragByParticleVelocity = true;      // without it Unity's drag is a constant braking, stronger than the lift: smoke stood still in a ball
        var f = ps.forceOverLifetime; f.enabled = true; f.space = ParticleSystemSimulationSpace.World;
        var none = AnimationCurve.Constant(0, 1, 1);
        f.x = new ParticleSystem.MinMaxCurve(Wind.x * drag * wind, Curve(0, 0, 0.35f, 0.6f, 1, 1)); f.z = new ParticleSystem.MinMaxCurve(Wind.z * drag * wind, Curve(0, 0, 0.35f, 0.6f, 1, 1));
        f.y = new ParticleSystem.MinMaxCurve(lift, Curve(0, 1, 0.3f, Mathf.Lerp(liftLeft, 1, 0.38f), 1, liftLeft));
        var rot = ps.rotationOverLifetime; rot.enabled = true; rot.z = new ParticleSystem.MinMaxCurve(-0.5f, 0.5f);
        var noise = ps.noise; noise.enabled = true; noise.quality = ParticleSystemNoiseQuality.Medium; noise.octaveCount = 1; noise.damping = true;
        noise.frequency = 0.9f; noise.scrollSpeed = 0.25f; noise.strength = new ParticleSystem.MinMaxCurve(0.22f, Curve(0, 0.2f, 0.3f, 1, 1, 0.8f));
    }

    static void EmitGrit(ref ParticleSystem pool, string name, Vector3 p, Vector3 n, Color c, int count, float speed, float spread, float size)
    {
        bool made = pool == null;
        var ps = Pool(ref pool, name, Alpha, 300);
        if (made)
        {
            var main = ps.main; main.gravityModifier = 1f;
            var lim = ps.limitVelocityOverLifetime; lim.enabled = true; lim.limit = 1000; lim.drag = 0.15f; lim.multiplyDragByParticleSize = false; lim.multiplyDragByParticleVelocity = true;
            var col = ps.colorOverLifetime; col.enabled = true; col.color = Fade(Color.white, Color.white, Color.white, 0, 1, 0.8f, 1, 1, 0);
            var hit = ps.collision; hit.enabled = true; hit.type = ParticleSystemCollisionType.World; hit.quality = ParticleSystemCollisionQuality.Low;
            hit.bounce = new ParticleSystem.MinMaxCurve(0.1f, 0.35f); hit.dampen = new ParticleSystem.MinMaxCurve(0.4f, 0.7f); hit.radiusScale = 0.4f;
            var rot = ps.rotationOverLifetime; rot.enabled = true; rot.z = new ParticleSystem.MinMaxCurve(-9f, 9f);
        }
        for (int i = 0; i < count; i++)
        {
            float shade = Random.Range(0.45f, 0.8f), fast = Random.value; fast *= fast;
            var e = new ParticleSystem.EmitParams { position = p, velocity = Around(n, spread) * (speed * Mathf.Lerp(0.35f, 1.3f, fast)) };
            e.startSize = size * Random.Range(0.5f, 1.4f); e.startLifetime = Random.Range(0.6f, 1.3f); e.rotation = Random.Range(0, 360f);
            e.startColor = new Color(c.r * shade, c.g * shade, c.b * shade, 1);
            ps.Emit(e, 1);
        }
        ps.Play();
    }

    /// <summary>Dust thrown up where a pellet hits the ground: a quick jet of fines that stops and hangs, and grit that flies on.</summary>
    public static void Dust(Vector3 p, Vector3 normal, Color c)
    {
        if (GunSounds.Shooting) GunSounds.PelletHit(p, c.r > 0.8f ? SimFlake.Audio.ImpactRecipe.On.Suit : GunSounds.GroundOf(p));       // (suit fabric is the light one)
        bool made = dustPool == null, grit = c.r < 0.8f;       // no grit off a suit's cloth (its colour comes in near white)
        var ps = Pool(ref dustPool, "Dust", SmokeMat, 500);
        if (made) HangingLook(ps, 4.5f, 0.12f, Fade(Color.white, Color.white, Color.white, 0, 0, 0.04f, 0.85f, 0.3f, 0.5f, 0.65f, 0.2f, 1, 0), 1f);
        c *= SceneLight();
        int count = Random.Range(5, 9);
        for (int i = 0; i < count; i++)
        {
            // the core goes up in a narrow jet, the skirt spreads low over the ground
            bool core = i < count * 0.6f; float s = Random.Range(0.88f, 1.06f);
            var e = new ParticleSystem.EmitParams { position = p + normal * 0.01f };
            e.velocity = Around(normal, core ? 18 : 70) * (core ? Random.Range(0.8f, 3.2f) : Random.Range(0.3f, 1.1f));
            e.startSize = core ? Random.Range(0.14f, 0.26f) : Random.Range(0.2f, 0.34f);
            e.startLifetime = Random.Range(0.9f, 2.0f); e.rotation = Random.Range(0, 360f);
            e.startColor = new Color(c.r * s, c.g * s, c.b * s, 0.6f);
            ps.Emit(e, 1);
        }
        ps.Play();
        if (grit) EmitGrit(ref gritPool, "Grit", p + normal * 0.01f, normal, c, 5, 2.6f, 38, 0.011f);
    }

    // ------------------------------------------------------------------ a part dies

    /// <summary>A part dying: a flash with a short light, a burst of sparks, chips of it flying off and a ball of smoke that rolls up.</summary>
    public static void Burst(Vector3 p, float size)
    {
        bool made = flashPool == null;
        var flash = Pool(ref flashPool, "Burst flash", Additive, 24);
        if (made)
        {
            var col = flash.colorOverLifetime; col.enabled = true;
            col.color = Fade(new Color(1, 0.95f, 0.8f), new Color(1, 0.6f, 0.25f), new Color(0.9f, 0.2f, 0.05f), 0, 1, 0.3f, 0.7f, 1, 0);
            var sz = flash.sizeOverLifetime; sz.enabled = true; sz.size = new ParticleSystem.MinMaxCurve(1, Curve(0, 0.5f, 0.25f, 1, 1, 0.8f));
            AddLight(flash, new Color(1f, 0.6f, 0.3f), 4f, 6f);
        }
        for (int i = 0; i < 3; i++)
            flash.Emit(new ParticleSystem.EmitParams { position = p + Random.insideUnitSphere * size * 0.15f, startSize = size * Random.Range(1.4f, 2.4f), startLifetime = 0.09f + 0.04f * i, startColor = new Color(1f, 0.75f, 0.4f) }, 1);
        flash.Play();

        EmitSparks(p, Vector3.up, 40, 5.5f, 105);
        EmitGrit(ref chipPool, "Chips", p, Vector3.up, new Color(0.16f, 0.16f, 0.17f), 9, 3.2f, 80, 0.014f + 0.012f * size);

        made = puffPool == null;
        var ps = Pool(ref puffPool, "Burst smoke", SmokeMat, 200);
        if (made) HangingLook(ps, 2.6f, 1.7f, Fade(new Color(0.75f, 0.7f, 0.66f), Color.white, new Color(1.6f, 1.6f, 1.6f), 0, 0, 0.03f, 1, 0.25f, 0.7f, 0.6f, 0.28f, 1, 0), 1f, 0.35f, 0.8f);
        Color lit = SceneLight();
        for (int i = 0; i < 14; i++)
        {
            Vector3 d = Random.onUnitSphere; d.y = Mathf.Abs(d.y) * 0.8f + 0.1f; float g = Random.Range(0.13f, 0.22f);
            ps.Emit(new ParticleSystem.EmitParams
            {
                position = p + d * size * 0.1f, velocity = d * Random.Range(0.6f, 2.6f) * Mathf.Lerp(0.7f, 1.3f, size), startSize = size * Random.Range(1.5f, 2.8f),
                startLifetime = Random.Range(1.8f, 3.6f), rotation = Random.Range(0, 360f), startColor = new Color(g * lit.r, g * 0.97f * lit.g, g * 0.93f * lit.b, 0.62f),
            }, 1);
        }
        ps.Play();
        Pop(p);
    }

    // ------------------------------------------------------------------ until it is repaired

    /// <summary>Smoke rising from a damaged / destroyed part until it is repaired (destroy the returned object).</summary>
    public static GameObject Smoke(Transform parent, Vector3 local, float size, bool dark = false)
    {
        var ps = NewSystem("Smoke", parent.TransformPoint(local), Quaternion.LookRotation(Vector3.up), parent, SmokeMat, true);
        var main = ps.main;
        main.startLifetime = new ParticleSystem.MinMaxCurve(dark ? 3.4f : 2.6f, dark ? 5.2f : 4.2f);
        main.startSpeed = new ParticleSystem.MinMaxCurve(0.35f, 0.7f);
        main.startSize = new ParticleSystem.MinMaxCurve(size * 1.5f, size * 2.5f);              // when fully grown
        main.startRotation = new ParticleSystem.MinMaxCurve(0, Mathf.PI * 2);
        float g = dark ? 0.15f : 0.62f; Color lit = SceneLight();
        main.startColor = new ParticleSystem.MinMaxGradient(new Color(g * lit.r, g * 0.97f * lit.g, g * 0.94f * lit.b, dark ? 0.46f : 0.36f), new Color(g * 1.35f * lit.r, g * 1.3f * lit.g, g * 1.26f * lit.b, dark ? 0.32f : 0.24f));
        // thin where it leaves the part, thick a little above, then the long thinning out
        HangingLook(ps, 1.3f, 1.25f, Fade(Color.white, new Color(1.1f, 1.1f, 1.1f), new Color(1.5f, 1.5f, 1.5f), 0, 0, 0.07f, 1, 0.3f, 0.72f, 0.65f, 0.28f, 1, 0), 1f, 0.45f, 1.1f);
        var shape = ps.shape; shape.shapeType = ParticleSystemShapeType.Cone; shape.angle = 9; shape.radius = Mathf.Max(0.01f, size * 0.12f);
        // it comes in breaths, not like a tap
        var em = ps.emission; em.rateOverTime = new ParticleSystem.MinMaxCurve(dark ? 24f : 9f, Curve(0, 0.75f, 0.2f, 1.1f, 0.45f, 0.7f, 0.7f, 1.15f, 1, 0.75f));
        ps.Play();
        return ps.gameObject;
    }

    /// <summary>Electrical sparks spitting out now and then (a shorted board) until repaired.</summary>
    public static GameObject SparkFountain(Transform parent, Vector3 local, float intensity)
    {
        var ps = NewSystem("Shorting", parent.TransformPoint(local), Quaternion.LookRotation(Vector3.up), parent, Additive, true);
        var main = ps.main; main.duration = 1.7f;
        main.startLifetime = new ParticleSystem.MinMaxCurve(0.15f, 0.6f);
        main.startSpeed = new ParticleSystem.MinMaxCurve(0.8f, 4.2f);
        main.startSize = new ParticleSystem.MinMaxCurve(0.007f, 0.015f);
        SparkMotion(ps);
        var shape = ps.shape; shape.shapeType = ParticleSystemShapeType.Cone; shape.angle = 50; shape.radius = 0.005f;
        // a short stutters: a spit, two more right after it, a pause
        ParticleSystem.Burst B(float at, float n, float p) => new ParticleSystem.Burst(at, (short)Mathf.Max(1, 0.3f * n * intensity), (short)(n * intensity), 1, 0.1f) { probability = p };
        var em = ps.emission; em.SetBursts(new[] { B(0.05f, 14, 0.75f), B(0.13f, 7, 0.6f), B(0.19f, 10, 0.5f), B(0.85f, 5, 0.35f), B(1.2f, 12, 0.4f), B(1.26f, 6, 0.4f) });
        ps.Play();
        return ps.gameObject;
    }

    /// <summary>Small flames with a flickering light (the electronics bay burning).</summary>
    public static GameObject Fire(Transform parent, Vector3 local, float size)
    {
        var ps = NewSystem("Fire", parent.TransformPoint(local), Quaternion.LookRotation(Vector3.up), parent, FlameMat, true);
        var main = ps.main;
        main.startLifetime = new ParticleSystem.MinMaxCurve(0.35f, 0.8f);
        main.startSpeed = new ParticleSystem.MinMaxCurve(0.1f, 0.35f);
        main.startSize = new ParticleSystem.MinMaxCurve(size * 0.55f, size * 1.15f);
        main.startRotation = new ParticleSystem.MinMaxCurve(0, Mathf.PI * 2);
        var col = ps.colorOverLifetime; col.enabled = true;
        col.color = Fade(new Color(1f, 0.82f, 0.42f), new Color(1f, 0.5f, 0.12f), new Color(0.65f, 0.1f, 0.01f), 0, 0, 0.12f, 1, 0.45f, 0.75f, 1, 0);
        // licks speed up as they rise and are drawn out thin
        var f = ps.forceOverLifetime; f.enabled = true; f.space = ParticleSystemSimulationSpace.World;
        f.x = Wind.x * 2; f.z = Wind.z * 2; f.y = new ParticleSystem.MinMaxCurve(1.6f, 2.8f);
        var sz = ps.sizeOverLifetime; sz.enabled = true; sz.size = new ParticleSystem.MinMaxCurve(1, Curve(0, 0.6f, 0.2f, 1, 0.6f, 0.62f, 1, 0.15f));
        var noise = ps.noise; noise.enabled = true; noise.quality = ParticleSystemNoiseQuality.Medium; noise.strength = 0.35f; noise.frequency = 2.2f; noise.scrollSpeed = 1.2f; noise.damping = true;
        var shape = ps.shape; shape.shapeType = ParticleSystemShapeType.Cone; shape.angle = 4; shape.radius = size * 0.32f;
        var em = ps.emission; em.rateOverTime = 38f;
        AddLight(ps, new Color(1f, 0.55f, 0.2f), 3f, 1.2f);
        var l = ps.lights; l.ratio = 0.1f; l.maxLights = 1;
        // now and then an ember goes up with the smoke
        var em2 = NewSystem("Embers", ps.transform.position, Quaternion.LookRotation(Vector3.up), ps.transform, Additive, true);
        var m2 = em2.main; m2.startLifetime = new ParticleSystem.MinMaxCurve(0.8f, 1.8f); m2.startSpeed = new ParticleSystem.MinMaxCurve(0.4f, 1.1f); m2.startSize = new ParticleSystem.MinMaxCurve(0.006f, 0.013f);
        var c2 = em2.colorOverLifetime; c2.enabled = true; c2.color = Fade(new Color(1f, 0.8f, 0.4f), new Color(1f, 0.45f, 0.1f), new Color(0.6f, 0.08f, 0.01f), 0, 1, 0.6f, 0.8f, 1, 0);
        var f2 = em2.forceOverLifetime; f2.enabled = true; f2.space = ParticleSystemSimulationSpace.World; f2.x = Wind.x * 3; f2.z = Wind.z * 3; f2.y = 0.5f;
        var n2 = em2.noise; n2.enabled = true; n2.quality = ParticleSystemNoiseQuality.Medium; n2.strength = 0.6f; n2.frequency = 1.5f; n2.scrollSpeed = 0.6f;
        var s2 = em2.shape; s2.shapeType = ParticleSystemShapeType.Cone; s2.angle = 15; s2.radius = size * 0.25f;
        var e2 = em2.emission; e2.rateOverTime = 3.5f;
        em2.Play();
        ps.Play();
        return ps.gameObject;
    }
}
