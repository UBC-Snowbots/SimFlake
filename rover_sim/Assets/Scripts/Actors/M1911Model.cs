using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The model of a Colt M1911A1 (.45 ACP, US GI pattern: parkerized, brown grips, spur hammer, short grip-safety tang, arched
/// mainspring housing, small fixed sights), built from its size at run time (boxes, cylinders and extruded profiles, like
/// <see cref="MossbergModel"/>). Every part that moves is its own child, so <see cref="PistolItem"/> can work them one by one.
/// Frame: origin = the middle of the right hand's grip on the stocks, +z = muzzle, +y = up (along the bore's vertical plane).
///
/// Sizes: overall 216 mm (8.5"), barrel 127 mm (5"), sight radius 165 mm (6.5"), height 140 mm (5.5"), slide 23 mm wide,
/// 1.1 kg with an empty magazine (2.44 lb, the 1940 field manual), 7-round magazine; published numbers. Estimated (sized from
/// photos and the cartridge, not published): slide stroke 42 mm (a 32.4 mm cartridge has to clear the breech face, plus the
/// hammer's over-travel), the bore 58 mm above the middle of the grip, the 18 deg grip angle, every small part.
///
/// Children: "Slide" (moves back by the item: sights, ejection port, extractor, breech face, the round held on the breech face:
/// "Breech round"), "Barrel" (pivots at the bushing: drops its rear 1.5 mm to unlock), "Hammer", "Trigger", "Thumb safety",
/// "Slide stop", "Mag catch", "Magazine" (seated: <see cref="MagSeat"/>), "Muzzle".
/// </summary>
public static class M1911Model
{
    public const float Mass = 1.105f, MagMass = 0.07f, RoundMass = 0.0211f, CaseMass = 0.0065f;
    public const int MagCapacity = 7;

    // ---- geometry (gun frame, m)
    public const float Bore = 0.058f;
    public const float SlideTop = 0.070f, SlideBottom = 0.044f, SlideHalf = 0.0116f, SlideRear = -0.038f, SlideFront = 0.152f;
    /// <summary>The breech face with the slide forward; the chamber starts here.</summary>
    public const float Breech = 0.026f, MuzzleZ = 0.154f;
    /// <summary>Slide travel to the frame (estimate), and where the slide stop catches it.</summary>
    public const float Stroke = 0.042f, LockBack = 0.038f;
    public const float FrontSightZ = 0.143f, RearSightZ = -0.022f, SightHeight = 0.0045f, SightLine = SlideTop + SightHeight;
    /// <summary>Grip (and magazine) leans back this much from the vertical.</summary>
    public const float GripAngle = 18f;
    /// <summary>The magazine seated: its top (the feed lips' middle) and its rotation (its +y up the magazine, +z forward).</summary>
    public static readonly Vector3 MagSeat = new Vector3(0, 0.038f, 0.006f);
    public static Quaternion MagSeatRot => Quaternion.Euler(GripAngle, 0, 0);
    /// <summary>Magazine body: 15 x 35.5 mm, 110 mm long, a 3 mm floorplate.</summary>
    public const float MagLength = 0.113f, MagDepth = 0.0355f, MagWidth = 0.015f;
    public static readonly Vector3 HammerPivot = new Vector3(0, 0.040f, -0.044f);
    /// <summary>Hammer angles about x (deg): down (on the firing pin), cocked (held by the sear).</summary>
    public const float HammerDown = 6f, HammerCockedDeg = -62f;
    public static readonly Vector3 SafetyPivot = new Vector3(-SlideHalf - 0.0006f, 0.045f, -0.040f);
    public const float SafetyOnDeg = -11f;
    public static readonly Vector3 StopPivot = new Vector3(-SlideHalf - 0.0006f, 0.037f, 0.050f);
    public const float StopUpDeg = 6.5f;
    public static readonly Vector3 CatchPos = new Vector3(-0.0108f, 0.022f, 0.012f);
    public static readonly Vector3 BarrelPivot = new Vector3(0, Bore, 0.140f);
    /// <summary>Where the right hand's grip point goes (the middle of the stocks), and the support hand's.</summary>
    public static readonly Vector3 GripRight = new Vector3(0.006f, -0.016f, -0.014f), GripLeft = new Vector3(-0.024f, -0.008f, 0.004f);

    // ---- .45 ACP: case 22.8 mm, 12.0 mm; bullet 11.48 mm (.452") round nose, 32.4 mm overall
    public const float CaseLength = 0.0228f, CaseDia = 0.0120f, BulletDia = 0.01148f, CartridgeLength = 0.0324f;

    static readonly Dictionary<string, Material> mats = new Dictionary<string, Material>();

    static Material M(string key, Color c, float smooth, float metal)
    {
        if (mats.TryGetValue(key, out var m) && m != null) return m;
        var template = ActorItem.PuppetTemplate;
        if (template == null) { var a = Object.FindObjectOfType<AstronautController>(); if (a != null) template = a.suitLight; }
        m = template != null ? new Material(template) : new Material(Shader.Find("Standard"));
        m.name = "M1911 " + key;
        m.color = c; m.SetFloat("_Glossiness", smooth); m.SetFloat("_Metallic", metal);
        m.mainTexture = null;
        return mats[key] = m;
    }

    static Material Park => M("parkerized", new Color(0.25f, 0.26f, 0.245f), 0.24f, 0.4f);
    static Material Dark => M("dark", new Color(0.05f, 0.05f, 0.055f), 0.15f, 0.2f);
    static Material Steel => M("steel", new Color(0.42f, 0.43f, 0.44f), 0.55f, 0.9f);
    static Material Blued => M("blued", new Color(0.09f, 0.095f, 0.1f), 0.5f, 0.8f);
    static Material Grips => M("grips", new Color(0.3f, 0.15f, 0.07f), 0.4f, 0f);
    public static Material Brass => M("brass", new Color(0.8f, 0.62f, 0.27f), 0.72f, 1f);
    static Material Copper => M("bullet", new Color(0.72f, 0.42f, 0.24f), 0.62f, 1f);

    static GameObject Part(Transform parent, string name, Vector3 pos, Vector3 size, Material m, PrimitiveType type = PrimitiveType.Cube, Vector3? euler = null)
    {
        var g = GameObject.CreatePrimitive(type);
        g.name = name;
        Object.Destroy(g.GetComponent<Collider>());
        g.transform.SetParent(parent, false);
        g.transform.localPosition = pos;
        g.transform.localScale = size;
        if (euler.HasValue) g.transform.localRotation = Quaternion.Euler(euler.Value);
        g.GetComponent<Renderer>().sharedMaterial = m;
        return g;
    }

    /// <summary>A box from corner (x0, y0, z0) to (x1, y1, z1).</summary>
    static GameObject Block(Transform parent, string name, float x0, float x1, float y0, float y1, float z0, float z1, Material m)
        => Part(parent, name, new Vector3((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), new Vector3(x1 - x0, y1 - y0, z1 - z0), m);

    /// <summary>A cylinder along z from z0 to z1.</summary>
    static GameObject Rod(Transform parent, string name, float x, float y, float z0, float z1, float d, Material m)
        => Part(parent, name, new Vector3(x, y, (z0 + z1) / 2), new Vector3(d, (z1 - z0) / 2, d), m, PrimitiveType.Cylinder, new Vector3(90, 0, 0));

    /// <summary>A cylinder along x (pins, buttons, screws).</summary>
    static GameObject Pin(Transform parent, string name, Vector3 at, float d, float len, Material m)
        => Part(parent, name, at, new Vector3(d, len / 2, d), m, PrimitiveType.Cylinder, new Vector3(0, 0, 90));

    static Transform Child(Transform parent, string name, Vector3 pos)
    {
        var t = new GameObject(name).transform;
        t.SetParent(parent, false);
        t.localPosition = pos;
        return t;
    }

    public static GameObject Build(Transform parent, bool withMagazine = true)
    {
        var g = new GameObject("M1911A1");
        if (parent != null) g.transform.SetParent(parent, false);
        var t = g.transform;
        var park = Park; var dark = Dark;
        float fx = 0.0105f;    // frame half-width

        // ---------------- frame: rails under the slide, dust cover, trigger guard, the grip
        Block(t, "Frame", -fx, fx, 0.030f, SlideBottom, -0.040f, 0.080f, park);
        Block(t, "Dust cover", -fx, fx, 0.031f, SlideBottom, 0.080f, 0.150f, park);
        Rod(t, "Recoil spring plug", 0, 0.0375f, 0.150f, 0.1535f, 0.0105f, park);
        Block(t, "Guard front", -0.004f, 0.004f, -0.003f, 0.032f, 0.076f, 0.081f, park);
        Block(t, "Guard bottom", -0.004f, 0.004f, -0.004f, 0.0f, 0.014f, 0.081f, park);
        // behind the slide: the hammer slot's walls
        foreach (float s in new[] { -1f, 1f }) Block(t, "Frame tang", s * 0.0045f, s * fx, 0.030f, 0.054f, -0.058f, -0.038f, park);
        // grip frame: front strap leaning back 18 deg, arched mainspring housing at the back
        float tan = Mathf.Tan(GripAngle * Mathf.Deg2Rad);
        float F(float y) => 0.016f + tan * y;
        float B(float y) => -0.037f + tan * y;
        var grip = new GameObject("Grip frame");
        grip.transform.SetParent(t, false);
        grip.AddComponent<MeshFilter>().sharedMesh = Profile("M1911 grip frame", new[]
        {
            new Vector2(F(0.031f), 0.031f), new Vector2(F(-0.068f), -0.068f), new Vector2(B(-0.068f), -0.068f),
            new Vector2(B(-0.040f) - 0.004f, -0.040f), new Vector2(B(-0.008f) - 0.002f, -0.008f), new Vector2(B(0.031f), 0.031f),
        }, 2 * fx);
        grip.AddComponent<MeshRenderer>().sharedMaterial = park;
        Block(t, "Mainspring housing grooves", -0.006f, 0.006f, -0.064f, -0.040f, B(-0.052f) - 0.0045f, B(-0.052f) - 0.0035f, dark)
            .transform.localRotation = Quaternion.Euler(GripAngle, 0, 0);
        Block(t, "Lanyard loop", -0.0025f, 0.0025f, -0.074f, -0.068f, B(-0.07f) + 0.004f, B(-0.07f) + 0.011f, park);
        // stocks: brown, each side, with two screws
        var panel = Profile("M1911 stocks", new[]
        {
            new Vector2(F(0.024f) - 0.004f, 0.024f), new Vector2(F(-0.056f) - 0.004f, -0.056f),
            new Vector2(B(-0.056f) + 0.006f, -0.056f), new Vector2(B(0.024f) + 0.006f, 0.024f),
        }, 0.0042f);
        foreach (float s in new[] { -1f, 1f })
        {
            var p = new GameObject(s > 0 ? "Stock right" : "Stock left");
            p.transform.SetParent(t, false);
            p.transform.localPosition = new Vector3(s * (fx + 0.0021f), 0, 0);
            p.AddComponent<MeshFilter>().sharedMesh = panel;
            p.AddComponent<MeshRenderer>().sharedMaterial = Grips;
            foreach (float y in new[] { 0.014f, -0.046f })
                Pin(t, "Stock screw", new Vector3(s * (fx + 0.0045f), y, (F(y) + B(y)) / 2 + 0.001f), 0.0055f, 0.0012f, Steel);
        }
        // grip safety: the tang over the web of the hand and its body down the back strap
        Block(t, "Grip safety tang", -0.0085f, 0.0085f, 0.038f, 0.046f, -0.064f, -0.036f, park).transform.localRotation = Quaternion.Euler(9, 0, 0);
        Part(t, "Grip safety", new Vector3(0, 0.018f, B(0.018f) - 0.002f), new Vector3(0.016f, 0.03f, 0.007f), park, PrimitiveType.Cube, new Vector3(GripAngle, 0, 0));
        // pins seen on the sides
        Pin(t, "Hammer pin", HammerPivot, 0.0045f, 2 * fx + 0.001f, Steel);
        Pin(t, "Sear pin", new Vector3(0, 0.040f, -0.030f), 0.0035f, 2 * fx + 0.001f, Steel);
        Pin(t, "Slide stop pin head", new Vector3(fx + 0.0004f, StopPivot.y, StopPivot.z), 0.0048f, 0.0015f, Steel);

        // ---------------- trigger (slides back 3 mm)
        var trig = Child(t, "Trigger", Vector3.zero);
        Block(trig, "Trigger shoe", -0.0043f, 0.0043f, 0.006f, 0.029f, 0.038f, 0.044f, Steel);
        Block(trig, "Trigger bow", -0.0043f, 0.0043f, 0.025f, 0.030f, 0.026f, 0.040f, Steel);

        // ---------------- hammer (spur, GI)
        var ham = Child(t, "Hammer", HammerPivot);
        Block(ham, "Hammer body", -0.0038f, 0.0038f, -0.002f, 0.022f, -0.004f, 0.004f, park);
        Block(ham, "Hammer spur", -0.0038f, 0.0038f, 0.018f, 0.025f, -0.016f, 0.003f, park);
        for (int i = 0; i < 4; i++) Block(ham, "Spur checkering", -0.0039f, 0.0039f, 0.0249f, 0.0256f, -0.015f + i * 0.004f, -0.0135f + i * 0.004f, dark);
        ham.localRotation = Quaternion.Euler(HammerDown, 0, 0);

        // ---------------- thumb safety (left), slide stop (left), magazine catch (left)
        var saf = Child(t, "Thumb safety", SafetyPivot);
        Block(saf, "Safety body", -0.0025f, 0, -0.004f, 0.004f, -0.004f, 0.006f, park);
        Block(saf, "Safety lever", -0.0025f, 0, -0.0035f, -0.0005f, 0.004f, 0.020f, park);
        Block(saf, "Safety pad", -0.0045f, 0, -0.004f, 0f, 0.012f, 0.026f, park);
        var stop = Child(t, "Slide stop", StopPivot);
        Pin(stop, "Slide stop pin", Vector3.zero, 0.0055f, 0.0025f, park).transform.localPosition = new Vector3(-0.0013f, 0, 0);
        Block(stop, "Slide stop lever", -0.0025f, 0, -0.002f, 0.003f, -0.030f, 0.002f, park);
        Block(stop, "Slide stop pad", -0.0042f, 0, 0.0f, 0.007f, -0.034f, -0.022f, park);
        for (int i = 0; i < 3; i++) Block(stop, "Pad checkering", -0.0043f, -0.0041f, 0.001f, 0.006f, -0.032f + i * 0.0035f, -0.031f + i * 0.0035f, dark);
        var cat = Child(t, "Mag catch", CatchPos);
        Pin(cat, "Mag catch button", Vector3.zero, 0.0085f, 0.004f, park).transform.localPosition = new Vector3(-0.002f, 0, 0);

        // ---------------- barrel (pivots at the bushing; the hood fills the ejection port)
        var bar = Child(t, "Barrel", BarrelPivot);
        Vector3 bp = BarrelPivot;
        Rod(bar, "Barrel tube", 0, 0, Breech + 0.032f - bp.z, MuzzleZ - bp.z, 0.0152f, Blued);
        Block(bar, "Barrel hood", -0.0085f, 0.0085f, -0.0075f, SlideTop - 0.0035f - Bore, Breech - bp.z, Breech + 0.034f - bp.z, Steel);
        Block(bar, "Barrel lug", -0.004f, 0.004f, -0.014f, -0.006f, Breech + 0.008f - bp.z, Breech + 0.026f - bp.z, Steel);
        Rod(bar, "Bore", 0, 0, MuzzleZ - bp.z - 0.0005f, MuzzleZ - bp.z + 0.0003f, BulletDia, Dark);
        var chambered = BuildCartridge(bar, "Chambered round", true);
        chambered.transform.localPosition = new Vector3(0, 0, Breech - bp.z);
        chambered.SetActive(false);

        // ---------------- slide (moves): walls round the breech block, the port on the right, sights, serrations
        var sl = Child(t, "Slide", Vector3.zero);
        float sh = SlideHalf, wall = 0.0035f, top = SlideTop - 0.004f;
        Block(sl, "Slide top", -sh, sh, top, SlideTop - 0.0015f, SlideRear, SlideFront, park);
        Part(sl, "Slide crown", new Vector3(0, SlideTop - 0.0015f, (SlideRear + SlideFront) / 2), new Vector3(0.019f, (SlideFront - SlideRear) / 2, 0.003f), park, PrimitiveType.Cylinder, new Vector3(90, 0, 0));
        Block(sl, "Slide left", -sh, -sh + wall, SlideBottom, top, SlideRear, SlideFront, park);
        Block(sl, "Slide right rear", sh - wall, sh, SlideBottom, top, SlideRear, 0.028f, park);
        Block(sl, "Slide right front", sh - wall, sh, SlideBottom, top, 0.062f, SlideFront, park);
        Block(sl, "Slide right under port", sh - wall, sh, SlideBottom, 0.052f, 0.028f, 0.062f, park);
        Block(sl, "Breech block", -sh + wall, sh - wall, SlideBottom + 0.002f, top, SlideRear, Breech, park);
        Block(sl, "Breech face", -0.0062f, 0.0062f, Bore - 0.0062f, Bore + 0.0062f, Breech - 0.0003f, Breech + 0.0001f, Steel);
        Block(sl, "Slide nose", -sh + wall, sh - wall, SlideBottom, top, 0.118f, SlideFront, park);
        Rod(sl, "Bushing", 0, Bore, SlideFront - 0.001f, SlideFront + 0.002f, 0.0185f, park);
        Block(sl, "Firing pin stop", -0.0058f, 0.0058f, 0.047f, 0.067f, SlideRear - 0.0008f, SlideRear, park);
        Rod(sl, "Firing pin", 0, Bore, SlideRear - 0.0011f, SlideRear - 0.0006f, 0.0042f, Steel);
        Block(sl, "Extractor", sh - 0.0002f, sh + 0.0004f, 0.060f, 0.0635f, SlideRear + 0.002f, Breech - 0.002f, park);
        Block(sl, "Port shadow", -sh + wall, sh - wall, SlideBottom + 0.001f, SlideBottom + 0.002f, 0.028f, 0.062f, dark);
        for (int i = 0; i < 12; i++)
            foreach (float s in new[] { -1f, 1f })
                Block(sl, "Serration", s * sh - 0.0004f, s * sh + 0.0004f, SlideBottom + 0.002f, top - 0.001f, -0.035f + i * 0.0021f, -0.0342f + i * 0.0021f, dark);
        // sights: a thin blade (2 mm) and a square notch (2.8 mm) in a dovetailed rear sight
        Block(sl, "Front sight", -0.001f, 0.001f, SlideTop - 0.002f, SightLine, FrontSightZ - 0.004f, FrontSightZ + 0.002f, park);
        foreach (float s in new[] { -1f, 1f })
            Block(sl, "Rear sight", s * 0.0014f, s * 0.0055f, SlideTop - 0.002f, SightLine, RearSightZ - 0.003f, RearSightZ + 0.003f, park);
        Block(sl, "Rear sight base", -0.0055f, 0.0055f, SlideTop - 0.002f, SlideTop + 0.0012f, RearSightZ - 0.003f, RearSightZ + 0.003f, park);
        var held = BuildCartridge(sl, "Breech round", true);       // on the breech face (extracted / being fed)
        held.transform.localPosition = new Vector3(0, Bore, Breech);
        held.SetActive(false);

        Child(t, "Muzzle", new Vector3(0, Bore, MuzzleZ + 0.002f));
        Child(t, "Port", new Vector3(SlideHalf, Bore + 0.002f, 0.045f));
        if (withMagazine)
        {
            var mag = BuildMagazine(t, "Magazine", MagCapacity);
            mag.transform.localPosition = MagSeat;
            mag.transform.localRotation = MagSeatRot;
        }
        foreach (var r in g.GetComponentsInChildren<Renderer>(true)) r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.On;
        return g;
    }

    /// <summary>A magazine: origin = the middle of its top (feed lips), +y up the magazine, +z forward. Children "Top round"
    /// (shown while it holds any) and "Follower".</summary>
    public static GameObject BuildMagazine(Transform parent, string name, int rounds)
    {
        var g = new GameObject(name);
        if (parent != null) g.transform.SetParent(parent, false);
        var t = g.transform;
        float w = MagWidth / 2, d = MagDepth / 2;
        Block(t, "Magazine body", -w, w, -MagLength + 0.003f, -0.004f, -d, d, Blued);
        Block(t, "Feed lips", -w, w, -0.004f, 0f, -d, d - 0.012f, Blued);
        Block(t, "Floorplate", -w - 0.0008f, w + 0.0008f, -MagLength, -MagLength + 0.003f, -d - 0.0015f, d + 0.0005f, Blued);
        for (int i = 0; i < 4; i++)
            Block(t, "Witness hole", w - 0.0002f, w + 0.0002f, -0.030f - i * 0.016f, -0.027f - i * 0.016f, -d + 0.005f, -d + 0.008f, Dark);
        Block(t, "Follower", -w + 0.001f, w - 0.001f, -0.009f, -0.004f, -d + 0.001f, d - 0.003f, Steel);
        var top = BuildCartridge(t, "Top round", true);
        top.transform.localPosition = new Vector3(0, -0.004f, -d + 0.0015f);
        top.transform.localRotation = Quaternion.Euler(-3f, 0, 0);
        SetRounds(g, rounds);
        foreach (var r in g.GetComponentsInChildren<Renderer>(true)) r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.On;
        return g;
    }

    /// <summary>Show a magazine full or empty (the top round, else the follower in the lips).</summary>
    public static void SetRounds(GameObject mag, int rounds)
    {
        if (mag == null) return;
        var top = mag.transform.Find("Top round");
        var fol = mag.transform.Find("Follower");
        if (top != null && top.gameObject.activeSelf != rounds > 0) top.gameObject.SetActive(rounds > 0);
        if (fol != null) fol.localPosition = new Vector3(0, rounds > 0 ? -0.0185f : -0.0065f, fol.localPosition.z);
    }

    /// <summary>A .45 ACP round (or a fired case without the bullet): origin = the middle of the case head, +z = towards the bullet.</summary>
    public static GameObject BuildCartridge(Transform parent, string name, bool live)
    {
        var g = new GameObject(name);
        if (parent != null) g.transform.SetParent(parent, false);
        var t = g.transform;
        Rod(t, "Case", 0, 0, 0.0012f, CaseLength, CaseDia, Brass);
        Rod(t, "Rim", 0, 0, 0f, 0.0012f, CaseDia + 0.0001f, Brass);
        Rod(t, "Primer", 0, 0, -0.0001f, 0.0002f, 0.0044f, M("primer", new Color(0.7f, 0.68f, 0.62f), 0.6f, 1f));
        if (live)
        {
            Rod(t, "Bullet", 0, 0, CaseLength - 0.001f, CartridgeLength - BulletDia / 2, BulletDia, Copper);
            Part(t, "Bullet nose", new Vector3(0, 0, CartridgeLength - BulletDia / 2), Vector3.one * BulletDia, Copper, PrimitiveType.Sphere);
        }
        else Rod(t, "Case mouth", 0, 0, CaseLength - 0.0002f, CaseLength + 0.0001f, CaseDia - 0.0008f, Dark);
        return g;
    }

    /// <summary>A prism of a side profile (z, y), <paramref name="width"/> thick, with smooth-ish faces.</summary>
    static Mesh Profile(string name, Vector2[] poly, float width)
    {
        // Extrude wants the outline anticlockwise in (z, y) (as the Mossberg's stock is drawn): reverse a clockwise one
        float area = 0;
        for (int i = 0; i < poly.Length; i++) { var a = poly[i]; var b = poly[(i + 1) % poly.Length]; area += a.x * b.y - b.x * a.y; }
        if (area < 0) System.Array.Reverse(poly);
        Vector2 c = Vector2.zero;
        foreach (var p in poly) c += p;
        c /= poly.Length;
        var m = MossbergModel.Extrude(poly, c, width, width);
        m.name = name;
        return m;
    }
}
