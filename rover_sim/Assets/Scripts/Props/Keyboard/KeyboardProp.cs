using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;

/// <summary>
/// A mechanical keyboard prop, built in code when it wakes (no mesh or texture assets). Default = **Redragon K552 KUMARA**,
/// the keyboard URC 2027 uses for Autonomous Typing (rule 1.d.ii): 87-key ANSI tenkeyless, 354 x 123 x 37 mm, 0.88 kg
/// (TechPowerUp), black ABS OEM-profile keycaps with red shine-through legends floating over a dark metal plate, Outemu Blue
/// switches, red backlight, REDRAGON logo panel with the Caps / Scroll lock lights above the arrow keys.
///
/// Every key is its own Rigidbody (<see cref="KeyboardKey"/>), so a gripper pressing a keycap pushes it through physics against
/// the switch's force curve; the sound model clicks from the same events (<see cref="KeyboardSound"/>). What was typed is kept in
/// <see cref="Typed"/> like a text box would (Shift, Caps Lock, Backspace), and <see cref="KeyEvent"/> reports every key change.
///
/// Origin: centre of the footprint on the desk; +z = back (away from the typist), +x = right, +y = up.
/// <see cref="mounted"/>: fixed in place (kinematic), e.g. vertical on a lander panel; otherwise it is a loose 0.88 kg object.
/// </summary>
[DisallowMultipleComponent]
public class KeyboardProp : MonoBehaviour
{
    [Header("Keyboard")]
    public string model = "Redragon K552 KUMARA";
    [Tooltip("The switch under every key. Empty = Outemu Blue defaults (KeySwitchSpec's field defaults).")]
    public KeySwitchSpec switchSpec;
    [Tooltip("Whole keyboard with keycaps (kg). K552: 0.88 (TechPowerUp review).")]
    public float totalMass = 0.88f;
    [Tooltip("Fixed in place (kinematic body), e.g. mounted vertically on a panel. Off = a loose object (sits on a table, can be knocked off).")]
    public bool mounted;

    [Header("Case (mm). K552: 354 x 123, 37 mm high at the back over the keycaps")]
    public float width = 354f;
    public float depth = 123f;
    [Tooltip("Height of the plate's top at the front edge (mm). Estimate from photos.")]
    public float plateFront = 12f;
    [Tooltip("Height of the plate's top at the back edge (mm). Estimate: 37 mm overall = plate + 6.3 mm to the keycap skirt + an 11.6 mm F-row cap.")]
    public float plateBack = 19f;
    [Tooltip("Keycap skirt above the plate at rest (mm): floating keys show the switch housing under it.")]
    public float skirtAbovePlate = 6.3f;

    [Header("Backlight")]
    public bool backlight = true;
    [Tooltip("K552 (single colour): red.")]
    public Color backlightColor = new Color(1f, 0.05f, 0.03f);
    [Tooltip("HDR multiplier of the legends' glow.")]
    public float backlightIntensity = 2.2f;

    [Header("Cable")]
    [Tooltip("Length of cable drawn from the back (m), hanging. 0 = none.")]
    public float cableLength = 0.18f;

    [Header("Material templates (optional; set by the setup so player builds keep their shader)")]
    public Material keycapMaterial;
    public Material plateMaterial;
    public Material caseMaterial;
    public Material switchMaterial;

    public Rigidbody Body { get; private set; }
    public IReadOnlyList<KeyboardKey> Keys => keys;
    public Transform PlateFrame { get; private set; }
    public bool CapsLock { get; private set; }
    public bool ScrollLock { get; private set; }
    /// <summary>Text typed so far (like a text box: Shift, Caps Lock and Backspace applied). <see cref="ClearTyped"/> empties it.</summary>
    public string Typed => typed.ToString();
    public int KeyDowns { get; private set; }

    /// <summary>(keyboard, key, down) for every contact change.</summary>
    public event Action<KeyboardProp, KeyDef, bool> KeyEvent;
    /// <summary>(keyboard, typed text) after each character / backspace.</summary>
    public event Action<KeyboardProp, string> TypedChanged;
    /// <summary>The text was reset by <see cref="ClearTyped"/> (not by backspacing): a display does a full refresh.</summary>
    public event Action<KeyboardProp> Cleared;
    /// <summary>(key, event, mechanical energy J) for this keyboard's switches.</summary>
    public event Action<KeyboardKey, KeyboardKey.SwitchEvent, float> SwitchEvents;

    readonly List<KeyboardKey> keys = new List<KeyboardKey>();
    readonly Dictionary<string, KeyboardKey> byId = new Dictionary<string, KeyboardKey>();
    readonly StringBuilder typed = new StringBuilder();
    public const int MaxTyped = 512;
    Material keycapMat, capsLed, scrollLed;
    bool built;

    // shared by every K552 in the scene: legend atlas, keycap meshes
    static Texture2D atlasAlbedo, atlasEmission;
    static Dictionary<string, KeyLegends.Cell> cells;
    static KeyLegends.Cell logoCell;
    static Vector2 plainUv;
    static readonly Dictionary<string, (Mesh render, Mesh hull)> capMeshes = new Dictionary<string, (Mesh, Mesh)>();
    static Mesh housingUnit, stabUnit;

    public KeyboardKey Key(string id) => byId.TryGetValue(id, out var k) ? k : null;
    /// <summary>Empties the typed text, like the judges resetting the display: fires <see cref="Cleared"/>, then <see cref="TypedChanged"/>.</summary>
    public void ClearTyped() { typed.Clear(); Cleared?.Invoke(this); TypedChanged?.Invoke(this, ""); }

    void Awake() => Build();

    float PlateY(float z) => Mathf.Lerp(plateFront, plateBack, z / depth + 0.5f) * 0.001f;   // z in mm from the centre

    public void Build()
    {
        if (built) return;
        built = true;
        if (switchSpec == null) { switchSpec = ScriptableObject.CreateInstance<KeySwitchSpec>(); switchSpec.name = "Outemu Blue (defaults)"; }
        var layout = KeyboardLayout.K552();
        EnsureAtlas(layout);

        float W = width * 0.001f, D = depth * 0.001f, U = KeyboardLayout.Unit;
        float tilt = Mathf.Atan2((plateBack - plateFront) * 0.001f, D) * Mathf.Rad2Deg;

        // --- body and case
        Body = GetComponent<Rigidbody>();
        if (Body == null) Body = gameObject.AddComponent<Rigidbody>();
        Body.isKinematic = mounted;
        Body.interpolation = RigidbodyInterpolation.None;
        Body.solverIterations = 12;

        var caseGo = Child("Case", transform);
        caseGo.AddComponent<MeshFilter>().sharedMesh = KeyboardMeshes.Case(W, D, plateFront * 0.001f, plateBack * 0.001f);
        caseGo.AddComponent<MeshRenderer>().sharedMaterials = new[] { Mat(caseMaterial, new Color(0.035f, 0.035f, 0.038f), 0f, 0.3f), Mat(plateMaterial, new Color(0.19f, 0.19f, 0.205f), 0.7f, 0.42f) };
        var caseCol = caseGo.AddComponent<MeshCollider>();
        caseCol.convex = true;
        caseCol.sharedMesh = HullBox(W, D, plateFront * 0.001f, plateBack * 0.001f);
        var colliders = new List<Collider> { caseCol };

        // rubber feet
        var rubber = Mat(caseMaterial, new Color(0.02f, 0.02f, 0.02f), 0, 0.1f);
        foreach (var fx in new[] { -0.44f, 0.44f })
            foreach (var fz in new[] { -0.36f, 0.36f })
            {
                var f = Child("Foot", caseGo.transform);
                f.transform.localPosition = new Vector3(fx * W, -0.0009f, fz * D);
                f.AddComponent<MeshFilter>().sharedMesh = KeyboardMeshes.Box(new Vector3(0.018f, 0.0018f, 0.010f));
                f.AddComponent<MeshRenderer>().sharedMaterial = rubber;
            }

        // --- plate frame: on the plate's top surface, tilted with it; +y out of the plate
        PlateFrame = Child("Plate frame (keys)", transform).transform;
        PlateFrame.localPosition = new Vector3(0, PlateY(0), 0);
        PlateFrame.localRotation = Quaternion.Euler(-tilt, 0, 0);

        // switch housings and stabilisers, one combined mesh
        if (housingUnit == null) { housingUnit = KeyboardMeshes.SwitchHousingUnit(); stabUnit = KeyboardMeshes.StabiliserUnit(); }
        var parts = new List<CombineInstance>();
        Vector3 KeyCentre(KeyDef k) => new Vector3(((k.x + k.w * 0.5f) - KeyboardLayout.K552Width * 0.5f) * U, 0, (KeyboardLayout.K552Depth * 0.5f - (k.y + 0.5f)) * U);
        foreach (var k in layout)
        {
            var c = KeyCentre(k);
            parts.Add(new CombineInstance { mesh = housingUnit, transform = Matrix4x4.Translate(c) });
            if (k.stabilised)
            {
                float off = k.w >= 6f ? 0.050f : 0.0119f;
                parts.Add(new CombineInstance { mesh = stabUnit, transform = Matrix4x4.Translate(c + Vector3.right * off) });
                parts.Add(new CombineInstance { mesh = stabUnit, transform = Matrix4x4.Translate(c - Vector3.right * off) });
            }
        }
        var sw = Child("Switches", PlateFrame);
        var swMesh = new Mesh { name = "switch housings", indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
        swMesh.CombineMeshes(parts.ToArray(), true, true);
        sw.AddComponent<MeshFilter>().sharedMesh = swMesh;
        sw.AddComponent<MeshRenderer>().sharedMaterial = Mat(switchMaterial, new Color(0.03f, 0.03f, 0.032f), 0, 0.55f);

        // keycaps
        keycapMat = Mat(keycapMaterial, Color.white, 0, 0.45f);
        keycapMat.mainTexture = atlasAlbedo;
        keycapMat.SetTexture("_EmissionMap", atlasEmission);
        keycapMat.EnableKeyword("_EMISSION");
        keycapMat.globalIlluminationFlags = MaterialGlobalIlluminationFlags.None;
        SetBacklight(backlight);
        float rest = skirtAbovePlate * 0.001f;
        foreach (var k in layout)
        {
            var go = Child("Key " + k.id, PlateFrame);
            var restPos = KeyCentre(k) + Vector3.up * rest;
            go.transform.localPosition = restPos;
            if (!capMeshes.TryGetValue(k.id, out var m))
            {
                var cell = cells[k.id];
                m = KeyboardMeshes.Keycap(k.w, k.row, cell.uv, plainUv, k.id == "Space");
                capMeshes[k.id] = m;
            }
            go.AddComponent<MeshFilter>().sharedMesh = m.render;
            go.AddComponent<MeshRenderer>().sharedMaterial = keycapMat;
            var mc = go.AddComponent<MeshCollider>();
            mc.convex = true;
            mc.sharedMesh = m.hull;
            var key = go.AddComponent<KeyboardKey>();
            keys.Add(key);
            byId[k.id] = key;
            key.Init(this, k, PlateFrame, restPos, Body, colliders.ToArray());
        }
        // keys don't touch each other's colliders (0.85 mm gaps; a finger between two keys still presses both)
        float keyMass = 0;
        foreach (var k in keys) keyMass += k.Body.mass;
        Body.mass = Mathf.Max(0.1f, totalMass - keyMass);
        Body.centerOfMass = new Vector3(0, 0.008f, 0);

        // logo panel above the arrow keys, with the lock lights
        var lp = KeyboardLayout.K552LogoPanel;
        var panel = Child("Logo panel", PlateFrame);
        panel.transform.localPosition = new Vector3(((lp.x + lp.width * 0.5f) - KeyboardLayout.K552Width * 0.5f) * U, 0.0004f,
                                                    (KeyboardLayout.K552Depth * 0.5f - (lp.y + lp.height * 0.5f)) * U);
        panel.AddComponent<MeshFilter>().sharedMesh = KeyboardMeshes.Box(new Vector3(lp.width * U - 0.0012f, 0.0008f, lp.height * U - 0.0012f), logoCell.uv, plainUv);
        panel.AddComponent<MeshRenderer>().sharedMaterial = keycapMat;
        capsLed = Led(panel.transform, new Vector3(0.0235f, 0.0005f, 0.0036f));
        scrollLed = Led(panel.transform, new Vector3(0.0235f, 0.0005f, -0.0036f));
        UpdateLeds();

        // cable out of the back, drooping to the desk
        if (cableLength > 0)
        {
            var path = new List<Vector3>();
            float zb = D * 0.5f, yb = PlateY(depth * 0.5f) - 0.006f;
            for (int i = 0; i <= 12; i++)
            {
                float t = i / 12f, s = t * cableLength;
                float drop = Mathf.Min(yb - 0.0025f, s * s * 18f);
                path.Add(new Vector3(-0.02f + Mathf.Sin(t * 2.2f) * 0.02f, yb - drop, zb + s * 0.95f));
            }
            var cable = Child("Cable", caseGo.transform);
            cable.AddComponent<MeshFilter>().sharedMesh = KeyboardMeshes.Tube(path, 0.0019f);
            cable.AddComponent<MeshRenderer>().sharedMaterial = rubber;
            var relief = Child("Strain relief", caseGo.transform);
            relief.AddComponent<MeshFilter>().sharedMesh = KeyboardMeshes.Tube(new[] { new Vector3(-0.02f, yb, zb - 0.002f), new Vector3(-0.02f, yb, zb + 0.012f) }, 0.0032f);
            relief.AddComponent<MeshRenderer>().sharedMaterial = rubber;
        }
    }

    /// <summary>Backlight on/off (the legends glow red, or show as milky plastic).</summary>
    public void SetBacklight(bool on)
    {
        backlight = on;
        if (keycapMat != null) keycapMat.SetColor("_EmissionColor", on ? backlightColor * backlightIntensity : Color.black);
    }

    internal void KeyChanged(KeyboardKey k, bool down)
    {
        if (down) KeyDowns++;
        KeyEvent?.Invoke(this, k.Def, down);
        if (!down) return;
        var d = k.Def;
        if (d.id == "Caps") { CapsLock = !CapsLock; UpdateLeds(); return; }
        if (d.id == "ScrLk") { ScrollLock = !ScrollLock; UpdateLeds(); return; }
        if (d.ch == '\0') return;
        bool shift = (Key("LShift")?.Down ?? false) || (Key("RShift")?.Down ?? false);
        if (d.ch == '\b') { if (typed.Length > 0) typed.Length--; }
        else
        {
            char c = shift ? d.shiftCh : d.ch;
            if (char.IsLetter(d.ch) && CapsLock) c = shift ? char.ToLowerInvariant(d.ch) : char.ToUpperInvariant(d.ch);
            typed.Append(c);
            if (typed.Length > MaxTyped) typed.Remove(0, typed.Length - MaxTyped);
        }
        TypedChanged?.Invoke(this, Typed);
    }

    internal void SwitchEvent(KeyboardKey k, KeyboardKey.SwitchEvent e, float j) => SwitchEvents?.Invoke(k, e, j);

    void UpdateLeds()
    {
        Color on = backlightColor * 3f;
        if (capsLed != null) capsLed.SetColor("_EmissionColor", CapsLock ? on : Color.black);
        if (scrollLed != null) scrollLed.SetColor("_EmissionColor", ScrollLock ? on : Color.black);
    }

    Material Led(Transform parent, Vector3 at)
    {
        var go = Child("Lock light", parent);
        go.transform.localPosition = at;
        go.AddComponent<MeshFilter>().sharedMesh = KeyboardMeshes.Box(new Vector3(0.0022f, 0.0003f, 0.0014f));
        var m = Mat(keycapMaterial, new Color(0.12f, 0.1f, 0.1f), 0, 0.7f);
        m.mainTexture = null;
        m.SetTexture("_EmissionMap", null);
        m.EnableKeyword("_EMISSION");
        go.AddComponent<MeshRenderer>().sharedMaterial = m;
        return m;
    }

    static GameObject Child(string name, Transform parent)
    {
        var go = new GameObject(name);
        go.transform.SetParent(parent, false);
        go.layer = parent.gameObject.layer;
        return go;
    }

    static Material Mat(Material template, Color srgb, float metallic, float smoothness)
    {
        var m = template != null ? new Material(template) : new Material(Shader.Find("Standard"));
        m.color = srgb;
        m.SetFloat("_Metallic", metallic);
        m.SetFloat("_Glossiness", smoothness);
        return m;
    }

    /// <summary>Convex collider points for the case: the footprint and the tilted plate.</summary>
    static Mesh HullBox(float w, float d, float hf, float hb)
    {
        float x = w * 0.5f, z = d * 0.5f;
        var pts = new[]
        {
            new Vector3(-x, 0, -z), new Vector3(x, 0, -z), new Vector3(x, 0, z), new Vector3(-x, 0, z),
            new Vector3(-x, hf, -z), new Vector3(x, hf, -z), new Vector3(x, hb, z), new Vector3(-x, hb, z),
        };
        var m = new Mesh { name = "keyboard case hull" };
        m.SetVertices(pts);
        m.SetTriangles(new[] { 0, 1, 2, 0, 2, 3, 4, 6, 5, 4, 7, 6, 0, 4, 5, 0, 5, 1, 1, 5, 6, 1, 6, 2, 2, 6, 7, 2, 7, 3, 3, 7, 4, 3, 4, 0 }, 0);
        return m;
    }

    // ---------------------------------------------------------------------------------------------------------------
    static void EnsureAtlas(List<KeyDef> layout)
    {
        if (atlasAlbedo != null) return;
        cells = new Dictionary<string, KeyLegends.Cell>();
        var list = new List<KeyLegends.Cell>();
        foreach (var k in layout)
        {
            var c = new KeyLegends.Cell { sizeMm = KeyboardMeshes.TopSizeMm(k.w) };
            DrawLegends(k, c);
            cells[k.id] = c;
            list.Add(c);
        }
        var lp = KeyboardLayout.K552LogoPanel;
        logoCell = new KeyLegends.Cell { sizeMm = new Vector2(lp.width * 19.05f - 1.2f, lp.height * 19.05f - 1.2f) };
        logoCell.Text("REDRAGON", new Vector2(-4.5f, 0), 4.6f, true);
        logoCell.Text("" + KeyboardLayout.IcoCaps, new Vector2(19.5f, 3.6f), 2.6f, false);
        logoCell.Text("" + KeyboardLayout.IcoScroll, new Vector2(19.5f, -3.6f), 2.6f, false);
        list.Add(logoCell);
        var built = KeyLegends.Build(list);
        atlasAlbedo = built.albedo; atlasEmission = built.emission; plainUv = built.plainUv.position;
    }

    /// <summary>Legend placement on a keycap top (mm about its centre, +y = back): main legend in the upper half like the K552.</summary>
    static void DrawLegends(KeyDef k, KeyLegends.Cell c)
    {
        float maxW = c.sizeMm.x - 2.2f;
        if (k.id == "Space") c.Line(new Vector2(-5.5f, 1.4f), new Vector2(5.5f, 1.4f), 0.7f, true);
        else if (!string.IsNullOrEmpty(k.legend2))
        {
            c.Text(k.legend, new Vector2(-1.8f, 2.2f), 2.6f, true);
            c.Text(k.legend2, new Vector2(1.8f, 2.2f), 2.6f, true);
        }
        else if (k.legend.Length == 1)
        {
            if (!string.IsNullOrEmpty(k.fnSide))
            {
                c.Text(k.legend, new Vector2(-1.7f, 1.6f), 3.2f, true);
                c.Text(k.fnSide, new Vector2(2.5f, 1.6f), 2.2f, false);
            }
            else c.Text(k.legend, new Vector2(0, 2.1f), 3.2f, true, maxW);
        }
        else c.Text(k.legend, new Vector2(0, 2.1f), 2.1f, true, maxW);
        if (!string.IsNullOrEmpty(k.fnLegend))
        {
            bool fKey = k.row == 0 && k.id.StartsWith("F");
            var at = new Vector2(0, -3.4f);
            if (fKey) c.Box(at, new Vector2(4.6f, 3.0f), 0.22f, false);
            c.Text(k.fnLegend, at, fKey ? 2.0f : 2.2f, false);
        }
    }

    void OnDrawGizmos()
    {
        if (built) return;
        Gizmos.matrix = transform.localToWorldMatrix;
        Gizmos.color = new Color(0.9f, 0.2f, 0.2f, 0.8f);
        Gizmos.DrawWireCube(new Vector3(0, (plateFront + plateBack) * 0.00025f + 0.006f, 0), new Vector3(width, (plateFront + plateBack) * 0.5f + 12f, depth) * 0.001f);
    }
}
