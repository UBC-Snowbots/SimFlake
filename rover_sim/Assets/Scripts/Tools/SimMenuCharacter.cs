using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Animations;
using UnityEngine.Playables;

// SimMenu: the CHARACTER tab (character creator). Head / body / legs / feet / extra from any outfit of CharacterParts,
// skin, hair and per-part colours, the home-made accessories, on a turntable preview of the astronaut (its own copy,
// stripped of controller, sensors and colliders, far above the world on a layer only the preview camera sees).
// Every change goes live onto every astronaut in the world and is saved to CharacterLook.SavePath, which each
// astronaut loads when it is created (CharacterLook.Awake): the look survives scene loads and restarts.
public partial class SimMenu
{
    const int CharacterTab = 6;
    const int PreviewLayer = 31;                                     // unnamed in the TagManager: nothing else uses it
    static readonly Vector3 PreviewSpot = new Vector3(0, 5000, 0);   // out of every world camera's sight

    CharacterLook.Data charEdit, charDefault;
    GameObject previewRoot;
    CharacterLook previewLook;
    Camera previewCam;
    RenderTexture previewRT;
    PlayableGraph previewGraph;
    Animator previewAnim;
    AnimationClip previewIdle;
    float previewYaw = 25f;
    bool previewHead, previewDrag;
    Vector3 previewCamPos;
    GUIStyle sStepper, sSwatchNone, sSaveField, sSaveName;
    string saveName;                 // the name field of SAVED CHARACTERS
    string deleteArmed; float deleteArmedUntil;   // DELETE asks once more

    static readonly Color None = new Color(0, 0, 0, 0);
    static readonly Color[] SkinSwatches =
    {
        None, new Color(0.96f, 0.80f, 0.69f), new Color(0.89f, 0.68f, 0.53f), new Color(0.78f, 0.57f, 0.42f),
        new Color(0.62f, 0.42f, 0.29f), new Color(0.45f, 0.29f, 0.19f), new Color(0.30f, 0.19f, 0.13f),
    };
    static readonly Color[] HairSwatches =
    {
        None, new Color(0.08f, 0.07f, 0.06f), new Color(0.25f, 0.15f, 0.08f), new Color(0.48f, 0.30f, 0.16f),
        new Color(0.86f, 0.72f, 0.42f), new Color(0.62f, 0.23f, 0.10f), new Color(0.60f, 0.60f, 0.60f),
        new Color(0.93f, 0.93f, 0.90f), new Color(0.22f, 0.42f, 0.92f), new Color(0.95f, 0.42f, 0.72f),
    };
    static readonly Color[] TintSwatches =
    {
        None, new Color(1f, 0.45f, 0.40f), new Color(1f, 0.70f, 0.35f), new Color(1f, 0.95f, 0.45f),
        new Color(0.55f, 0.90f, 0.50f), new Color(0.45f, 0.90f, 0.90f), new Color(0.50f, 0.65f, 1f),
        new Color(0.75f, 0.55f, 1f), new Color(0.60f, 0.60f, 0.60f), new Color(0.30f, 0.30f, 0.32f),
    };

    bool CharacterTabShown => open && !advanced && tab == CharacterTab;

    // ---------------------------------------------------------------- state and saving

    void EnsureCharacterData()
    {
        if (charDefault == null)
        {
            var prefab = Resources.Load<GameObject>(AstronautResource);
            var look = prefab != null ? prefab.GetComponent<CharacterLook>() : null;
            charDefault = look != null ? look.Get() : new CharacterLook.Data();
        }
        if (charEdit == null) charEdit = (CharacterLook.LoadSaved() ?? charDefault).Copy();
    }

    /// <summary>The edit changed: preview, every astronaut in the world, the save file.</summary>
    void CharacterChanged()
    {
        if (previewLook != null) previewLook.Set(charEdit);
        foreach (var a in Actor.All)
            if (a != null && a.TryGetComponent(out CharacterLook l) && l.useSavedLook) l.Set(charEdit);
        CharacterLook.Save(charEdit);
    }

    // ---------------------------------------------------------------- preview

    float previewSpin = 14f, previewSpinRate, previewYawLast; Vector3 previewCamVel;
    void UpdateCharacterPreview()
    {
        bool show = CharacterTabShown;
        if (show && previewRoot == null) BuildPreview();
        if (previewCam != null) previewCam.enabled = show;
        if (!show || previewLook == null) return;
        // a turntable with some weight: let go of it and it runs on, then settles to its slow turn
        float dt = Ease.Dt;
        if (previewDrag) { previewSpin = Mathf.Lerp(previewSpin, Mathf.Clamp((previewYaw - previewYawLast) / dt, -540, 540), 1 - Mathf.Exp(-20f * dt)); previewSpinRate = 0; }
        else { Ease.Spring(ref previewSpin, ref previewSpinRate, 14f, 3f, dt); previewYaw += previewSpin * dt; }
        previewYawLast = previewYaw;
        previewLook.transform.localRotation = Quaternion.Euler(0, previewYaw, 0);
        // full body or head and shoulders, eased
        Vector3 want = previewHead ? new Vector3(0, 1.62f, 2.1f) : new Vector3(0, 1.25f, 4.7f);
        if (previewCamPos == Vector3.zero) { previewCamPos = want; previewCamVel = Vector3.zero; }
        else Ease.Spring(ref previewCamPos, ref previewCamVel, want, 13f, dt);
        float k = Mathf.InverseLerp(4.7f, 2.1f, previewCamPos.z);
        Vector3 look = Vector3.Lerp(new Vector3(0, 0.98f, 0), new Vector3(0, 1.5f, 0), k);
        previewCam.transform.localPosition = previewCamPos;
        previewCam.transform.localRotation = Quaternion.LookRotation(look - previewCamPos);
    }

    void BuildPreview()
    {
        EnsureCharacterData();
        var prefab = Resources.Load<GameObject>(AstronautResource);
        if (prefab == null) return;
        previewRoot = new GameObject("Character Preview");
        previewRoot.SetActive(false);                // nothing on the copy wakes up before it is stripped
        previewRoot.transform.SetParent(transform, false);
        previewRoot.transform.SetPositionAndRotation(PreviewSpot, Quaternion.identity);

        var go = Instantiate(prefab, previewRoot.transform);
        go.name = "Preview Astronaut";
        go.transform.localPosition = Vector3.zero;
        var ctl = go.GetComponent<AstronautController>();
        previewIdle = ctl != null ? ctl.idle : null;
        previewAnim = null;
        var suitCam = ctl != null && ctl.suitCamera != null ? ctl.suitCamera.transform : null;
        // a mannequin: no actor (Tab would pick it), no suit camera topic, no footprints or sounds, no colliders
        var items = go.transform.Find("Items");
        if (items != null) DestroyImmediate(items.gameObject);
        foreach (var mb in go.GetComponentsInChildren<MonoBehaviour>(true)) if (!(mb is CharacterLook)) DestroyImmediate(mb);
        foreach (var c in go.GetComponentsInChildren<Collider>(true)) DestroyImmediate(c);    // incl. the CharacterController
        foreach (var c in go.GetComponentsInChildren<Camera>(true)) DestroyImmediate(c);
        foreach (var s in go.GetComponentsInChildren<AudioSource>(true)) DestroyImmediate(s);
        previewLook = go.GetComponent<CharacterLook>();
        if (previewLook == null) { Destroy(previewRoot); previewRoot = null; return; }
        previewLook.useSavedLook = false;
        previewLook.suitCameraOverride = suitCam;
        previewLook.Set(charEdit, false);
        previewLook.Changed += () => { SetLayer(previewRoot.transform, PreviewLayer); AnimatePreview(); };

        // a plinth to stand on
        var plinth = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        plinth.name = "Plinth";
        Destroy(plinth.GetComponent<Collider>());
        plinth.transform.SetParent(previewRoot.transform, false);
        plinth.transform.localPosition = new Vector3(0, -0.03f, 0);
        plinth.transform.localScale = new Vector3(1.3f, 0.03f, 1.3f);
        var pb = new MaterialPropertyBlock();
        pb.SetColor("_Color", new Color(0.10f, 0.26f, 0.30f));
        plinth.GetComponent<Renderer>().SetPropertyBlock(pb);

        // studio lights that light only the preview (the world's sun adds to them)
        void AddLight(string n, Vector3 euler, float intensity, Color c)
        {
            var l = new GameObject(n).AddComponent<Light>();
            l.transform.SetParent(previewRoot.transform, false);
            l.transform.localRotation = Quaternion.Euler(euler);
            l.type = LightType.Directional;
            l.intensity = intensity; l.color = c;
            l.cullingMask = 1 << PreviewLayer;
            l.shadows = LightShadows.None;
            l.renderMode = LightRenderMode.ForcePixel;
        }
        AddLight("Key", new Vector3(35, 200, 0), 1.0f, new Color(1f, 0.96f, 0.9f));
        AddLight("Rim", new Vector3(20, 30, 0), 0.7f, new Color(0.55f, 0.85f, 0.95f));

        previewRT = new RenderTexture(720, 1040, 24) { antiAliasing = 4, name = "Character Preview" };
        previewCam = new GameObject("Preview Camera").AddComponent<Camera>();
        previewCam.transform.SetParent(previewRoot.transform, false);
        previewCam.cullingMask = 1 << PreviewLayer;
        previewCam.clearFlags = CameraClearFlags.SolidColor;
        previewCam.backgroundColor = new Color(0.02f, 0.08f, 0.10f, 1f);
        previewCam.fieldOfView = 28;
        previewCam.nearClipPlane = 0.05f; previewCam.farClipPlane = 30f;
        previewCam.targetTexture = previewRT;
        previewCam.enabled = false;
        previewCamPos = Vector3.zero;

        previewRoot.SetActive(true);                 // CharacterLook.Awake builds the look
        SetLayer(previewRoot.transform, PreviewLayer);
        AnimatePreview();
        UpdateCharacterPreview();
    }

    // Idle on the preview's skeleton; again after a body type change (the look swaps in that type's skeleton)
    void AnimatePreview()
    {
        if (previewLook == null || previewLook.skeleton == null) return;
        if (!previewLook.skeleton.TryGetComponent(out Animator anim) || anim == previewAnim) return;
        if (previewGraph.IsValid()) previewGraph.Destroy();
        previewAnim = anim;
        var rig = previewLook.Rig;
        var idle = rig != null && rig.idle != null ? rig.idle : previewIdle;
        if (idle == null) return;
        anim.cullingMode = AnimatorCullingMode.AlwaysAnimate;
        anim.applyRootMotion = false;
        AnimationPlayableUtilities.PlayClip(anim, idle, out previewGraph);
        previewGraph.SetTimeUpdateMode(DirectorUpdateMode.UnscaledGameTime);
    }

    static void SetLayer(Transform t, int layer)
    {
        foreach (var c in t.GetComponentsInChildren<Transform>(true)) c.gameObject.layer = layer;
    }

    void DestroyPreview()
    {
        if (previewGraph.IsValid()) previewGraph.Destroy();
        if (previewRT != null) previewRT.Release();
    }

    // ---------------------------------------------------------------- the tab

    void DrawCharacter(float width)
    {
        EnsureCharacterData();
        var lib = CharacterParts.Load();
        if (sStepper == null)
        {
            sStepper = new GUIStyle(sHead) { alignment = TextAnchor.MiddleCenter };
            sSwatchNone = new GUIStyle(sSub) { alignment = TextAnchor.MiddleCenter, fontSize = 11 };
        }
        bool changed = false;
        GUILayout.BeginHorizontal();
        GUILayout.BeginVertical(GUILayout.Width(width - 400));

        if (lib == null) Hint("No character part library in this build (Resources/Actors/CharacterParts).");
        else
        {
            Section("OUTFIT");
            var types = lib.BodyTypes();
            if (types.Count > 1)
            {
                Row("BODY TYPE", 150);
                int bt = types.FindIndex(t => string.Equals(t, charEdit.bodyType, System.StringComparison.OrdinalIgnoreCase));
                int nb = Seg(Mathf.Max(bt, 0), types.ConvertAll(t => t.ToUpperInvariant()).ToArray());
                EndRow();
                if (nb != bt) { SetBodyType(lib, types[nb]); changed = true; }
            }
            var outfits = lib.Outfits(CharacterParts.Slot.Body, charEdit.bodyType);
            Row("WHOLE OUTFIT", 150);
            int cur = outfits.FindIndex(o => o == charEdit.head && o == charEdit.body && o == charEdit.legs && o == charEdit.feet);
            int n = Stepper(cur, outfits, "MIXED");
            if (n != cur) { charEdit.head = charEdit.body = charEdit.legs = charEdit.feet = outfits[n]; changed = true; }
            EndRow();
            changed |= PartRow(lib, "HEAD", CharacterParts.Slot.Head, ref charEdit.head, false);
            changed |= PartRow(lib, "BODY", CharacterParts.Slot.Body, ref charEdit.body, false);
            changed |= PartRow(lib, "LEGS", CharacterParts.Slot.Legs, ref charEdit.legs, false);
            changed |= PartRow(lib, "FEET", CharacterParts.Slot.Feet, ref charEdit.feet, false);
            if (lib.Outfits(CharacterParts.Slot.Extra).Count > 0)
                changed |= PartRow(lib, "EXTRA", CharacterParts.Slot.Extra, ref charEdit.extra, true);
        }

        Section("COLOURS");
        changed |= SwatchRow("SKIN", SkinSwatches, ref charEdit.skinTone);
        changed |= SwatchRow("HAIR", HairSwatches, ref charEdit.hairColour);
        changed |= SwatchRow("BODY TINT", TintSwatches, ref charEdit.bodyTint);
        changed |= SwatchRow("LEGS TINT", TintSwatches, ref charEdit.legsTint);
        changed |= SwatchRow("FEET TINT", TintSwatches, ref charEdit.feetTint);

        Section("HOME-MADE SUIT");
        changed |= Toggle("FISHBOWL HELMET", ref charEdit.fishbowlHelmet);
        changed |= Toggle("BOX BACKPACK", ref charEdit.boxBackpack);
        changed |= Toggle("TAPED CAMERA", ref charEdit.tapedCamera);

        changed |= DrawSavedCharacters(width - 400);

        GUILayout.Space(4);
        int astronauts = 0;
        foreach (var a in Actor.All) if (a != null && a.GetComponent<CharacterLook>() != null) astronauts++;
        Hint($"Changes apply at once to {(astronauts == 0 ? "the next astronaut brought in" : astronauts == 1 ? "the astronaut in this world" : $"all {astronauts} astronauts in this world")} " +
             $"([{KeyName(controlKey)}] to play one) and are saved for later runs: {CharacterLook.SavePath}");
        GUILayout.EndVertical();

        // turntable preview
        GUILayout.Space(16);
        GUILayout.BeginVertical(GUILayout.Width(380));
        var r = GUILayoutUtility.GetRect(380, 470, GUILayout.Width(380), GUILayout.Height(470));
        Fill(new Rect(r.x - 2, r.y - 2, r.width + 4, r.height + 4), CyanDim);
        if (previewRT != null) GUI.DrawTexture(r, previewRT, ScaleMode.ScaleAndCrop, false);
        else GUI.Label(r, "NO PREVIEW", sStepper);
        var e = Event.current;
        if (e.type == EventType.MouseDown && r.Contains(e.mousePosition)) { previewDrag = true; e.Use(); }
        else if (e.type == EventType.MouseDrag && previewDrag) { previewYaw -= e.delta.x * 0.6f; e.Use(); }
        else if (e.rawType == EventType.MouseUp) previewDrag = false;
        if (e.type == EventType.ScrollWheel && r.Contains(e.mousePosition)) { previewHead = e.delta.y < 0; e.Use(); }
        GUILayout.Space(6);
        GUILayout.BeginHorizontal();
        int v = Seg(previewHead ? 1 : 0, new[] { "FULL BODY", "HEAD" });
        previewHead = v == 1;
        GUILayout.FlexibleSpace();
        if (Btn("RANDOM", sSegOff, GUILayout.Height(28), GUILayout.Width(90)) && lib != null) { Randomise(lib); changed = true; }
        if (Btn("RESET", sSegOff, GUILayout.Height(28), GUILayout.Width(80)))
        {
            charEdit = charDefault.Copy();
            changed = true;
            Toast("CHARACTER RESET TO DEFAULT");
        }
        GUILayout.EndHorizontal();
        GUILayout.Label("DRAG TO TURN  ·  SCROLL TO ZOOM", sDim);
        GUILayout.EndVertical();
        GUILayout.EndHorizontal();

        if (changed) CharacterChanged();
    }

    // ---------------------------------------------------------------- saved characters (LocalSaves, kind "characters")

    bool DrawSavedCharacters(float w)
    {
        if (sSaveField == null)
        {
            sSaveField = new GUIStyle(sSegOff) { alignment = TextAnchor.MiddleLeft, clipping = TextClipping.Clip };
            sSaveField.normal.textColor = sSaveField.hover.textColor = sSaveField.focused.textColor = Color.white;
            sSaveField.focused.background = sSegOff.hover.background;
            sSaveName = new GUIStyle(sHead) { alignment = TextAnchor.MiddleLeft, clipping = TextClipping.Clip };
        }
        bool changed = false;
        var saves = LocalSaves.List(LocalSaves.Characters);
        Section("SAVED CHARACTERS");
        if (saveName == null) saveName = NextCharacterName(saves);
        GUILayout.BeginHorizontal();
        GUI.SetNextControlName("charSaveName");
        saveName = GUILayout.TextField(saveName, 60, sSaveField, GUILayout.Width(Mathf.Max(200, w - 150)), GUILayout.Height(28));
        GUILayout.Space(10);
        bool enter = Event.current.type == EventType.KeyDown && (Event.current.keyCode == KeyCode.Return || Event.current.keyCode == KeyCode.KeypadEnter)
                     && GUI.GetNameOfFocusedControl() == "charSaveName";
        string clean = LocalSaves.CleanName(saveName);
        bool exists = clean.Length > 0 && LocalSaves.Exists(LocalSaves.Characters, clean);
        if ((Btn(exists ? "OVERWRITE" : "SAVE", sSegOff, GUILayout.Width(120), GUILayout.Height(28)) || enter) && clean.Length > 0)
        {
            if (enter) Event.current.Use();
            bool ok = LocalSaves.Save(LocalSaves.Characters, clean, charEdit.Copy());
            Toast(ok ? $"SAVED \"{clean.ToUpperInvariant()}\"" : "COULDN'T SAVE (SEE LOG)");
            GUIUtility.keyboardControl = 0;
        }
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
        GUILayout.Space(4);

        if (saves.Count == 0) Hint("Nothing saved yet: name this look and SAVE.");
        string current = JsonUtility.ToJson(charEdit);
        foreach (var info in saves)
        {
            GUILayout.BeginHorizontal();
            var data = LocalSaves.Load<CharacterLook.Data>(LocalSaves.Characters, info.name);
            bool worn = data != null && JsonUtility.ToJson(data) == current;
            GUILayout.Label((worn ? "● " : "  ") + info.name, sSaveName, GUILayout.Width(Mathf.Max(140, w - 500)), GUILayout.Height(28));
            GUILayout.Label(data == null ? "UNREADABLE" : $"{(data.bodyType ?? "").ToUpperInvariant()} · {info.SavedUtc.ToLocalTime():yyyy-MM-dd HH:mm}",
                            sDim, GUILayout.Width(230), GUILayout.Height(28));
            if (Btn("LOAD", sSegOff, GUILayout.Width(90), GUILayout.Height(28)) && data != null)
            {
                charEdit = data.Copy();
                saveName = info.name;
                changed = true;
                Toast($"LOADED \"{info.name.ToUpperInvariant()}\"");
            }
            bool armed = deleteArmed == info.name && Time.unscaledTime < deleteArmedUntil;
            if (Btn(armed ? "SURE?" : "DELETE", armed ? sSegOn : sSegOff, GUILayout.Width(90), GUILayout.Height(28)))
            {
                if (armed)
                {
                    LocalSaves.Delete(LocalSaves.Characters, info.name);
                    deleteArmed = null;
                    Toast($"DELETED \"{info.name.ToUpperInvariant()}\"");
                    // (this pass keeps drawing the old list: same controls as its layout pass)
                }
                deleteArmed = info.name; deleteArmedUntil = Time.unscaledTime + 3f;
            }
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();
        }
        Hint($"Saved on this computer: {LocalSaves.Folder(LocalSaves.Characters)} (one JSON file each: copy them to share).");
        return changed;
    }

    static string NextCharacterName(List<LocalSaves.Info> saves)
    {
        for (int i = saves.Count + 1; ; i++)
        {
            string n = $"Character {i}";
            if (!saves.Exists(x => string.Equals(x.name, n, System.StringComparison.OrdinalIgnoreCase))) return n;
        }
    }

    // "<  Worker  >" through the outfits that have this slot (extra: NONE first)
    bool PartRow(CharacterParts lib, string label, CharacterParts.Slot slot, ref string value, bool allowNone)
    {
        var list = new List<string>(lib.Outfits(slot, charEdit.bodyType));
        if (allowNone) list.Insert(0, "");
        string v = value ?? "";
        int cur = list.FindIndex(o => string.Equals(o, v, System.StringComparison.OrdinalIgnoreCase));
        Row(label, 150);
        int n = Stepper(cur, list, "?");
        EndRow();
        if (n == cur || n < 0) return false;
        value = list[n];
        return true;
    }

    int Stepper(int cur, List<string> options, string unknown)
    {
        int n = cur;
        if (Btn("◂", sSegOff, GUILayout.Width(34), GUILayout.Height(28))) n = cur < 0 ? options.Count - 1 : (cur + options.Count - 1) % options.Count;
        string text = cur < 0 ? unknown : options[cur] == "" ? "NONE" : Pretty(options[cur]);
        GUILayout.Label(text, sStepper, GUILayout.Width(170), GUILayout.Height(28));
        if (Btn("▸", sSegOff, GUILayout.Width(34), GUILayout.Height(28))) n = cur < 0 ? 0 : (cur + 1) % options.Count;
        GUILayout.Space(10);
        GUILayout.Label(cur < 0 ? "" : $"{cur + 1} / {options.Count}", sDim, GUILayout.Width(60), GUILayout.Height(28));
        return n;
    }

    bool SwatchRow(string label, Color[] swatches, ref Color value)
    {
        Row(label, 150);
        int pick = -1;
        for (int i = 0; i < swatches.Length; i++)
        {
            var r = GUILayoutUtility.GetRect(28, 28, GUILayout.Width(28), GUILayout.Height(28));
            bool on = Approximately(swatches[i], value);
            Fill(r, on ? Orange : CyanDim);
            var inner = new Rect(r.x + 3, r.y + 3, r.width - 6, r.height - 6);
            if (swatches[i].a > 0) Fill(inner, swatches[i]);
            else { Fill(inner, new Color(0.03f, 0.1f, 0.12f)); GUI.Label(inner, "—", sSwatchNone); }
            if (GUI.Button(r, GUIContent.none, GUIStyle.none)) pick = i;
            GUILayout.Space(4);
        }
        EndRow();
        if (pick < 0 || Approximately(swatches[pick], value)) return false;
        value = swatches[pick];
        return true;
    }

    static bool Approximately(Color a, Color b) =>
        Mathf.Abs(a.r - b.r) < 0.002f && Mathf.Abs(a.g - b.g) < 0.002f && Mathf.Abs(a.b - b.b) < 0.002f && Mathf.Abs(a.a - b.a) < 0.002f;

    bool Toggle(string label, ref bool value)
    {
        Row(label, 190);
        bool v = Seg(value ? 1 : 0, new[] { "OFF", "ON" }) == 1;
        EndRow();
        if (v == value) return false;
        value = v;
        return true;
    }

    // Parts don't cross body types (different skeletons): keep each slot's outfit if the new type has it, else its first.
    void SetBodyType(CharacterParts lib, string type)
    {
        charEdit.bodyType = type;
        string Keep(CharacterParts.Slot s, string cur, bool allowNone)
        {
            var l = lib.Outfits(s, type);
            if (allowNone && string.IsNullOrEmpty(cur)) return "";
            int i = l.FindIndex(o => string.Equals(o, cur, System.StringComparison.OrdinalIgnoreCase));
            return i >= 0 ? l[i] : allowNone || l.Count == 0 ? "" : l[0];
        }
        charEdit.head = Keep(CharacterParts.Slot.Head, charEdit.head, false);
        charEdit.body = Keep(CharacterParts.Slot.Body, charEdit.body, false);
        charEdit.legs = Keep(CharacterParts.Slot.Legs, charEdit.legs, false);
        charEdit.feet = Keep(CharacterParts.Slot.Feet, charEdit.feet, false);
        charEdit.extra = Keep(CharacterParts.Slot.Extra, charEdit.extra, true);
    }

    void Randomise(CharacterParts lib)
    {
        var types = lib.BodyTypes();
        charEdit.bodyType = types.Count > 0 ? types[Random.Range(0, types.Count)] : CharacterParts.DefaultBodyType;
        string Pick(CharacterParts.Slot s) { var l = lib.Outfits(s, charEdit.bodyType); return l.Count > 0 ? l[Random.Range(0, l.Count)] : ""; }
        charEdit.head = Pick(CharacterParts.Slot.Head);
        charEdit.body = Pick(CharacterParts.Slot.Body);
        charEdit.legs = Pick(CharacterParts.Slot.Legs);
        charEdit.feet = Pick(CharacterParts.Slot.Feet);
        charEdit.extra = Random.value < 0.2f ? Pick(CharacterParts.Slot.Extra) : "";
        charEdit.skinTone = SkinSwatches[Random.Range(0, SkinSwatches.Length)];
        charEdit.hairColour = HairSwatches[Random.Range(0, HairSwatches.Length)];
        Color Tint() => Random.value < 0.5f ? None : TintSwatches[Random.Range(1, TintSwatches.Length)];
        charEdit.bodyTint = Tint(); charEdit.legsTint = Tint(); charEdit.feetTint = Tint();
        // the accessories stay as they are: they are the suit
    }

    // ---------------------------------------------------------------- --character-shots <dir> (windowed)

    // Opens the tab, saves pictures of a few looks (into a save file inside <dir>, never the user's), checks the
    // save round-trips and that a newly brought-in astronaut wears it, then quits.
    System.Collections.IEnumerator CharacterShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        CharacterLook.SavePath = System.IO.Path.Combine(dir, "character.json");
        CharacterLook.DeleteSave();
        LocalSaves.Root = System.IO.Path.Combine(dir, "saves");     // never the user's saves
        if (System.IO.Directory.Exists(LocalSaves.Root)) System.IO.Directory.Delete(LocalSaves.Root, true);
        for (int i = 0; i < 120; i++) yield return null;
        SetOpen(true);
        tab = CharacterTab;
        for (int i = 0; i < 30; i++) yield return null;
        yield return Grab(dir, "character_default");
        var lib = CharacterParts.Load();
        charEdit.head = "Punk"; charEdit.body = "Hoodie"; charEdit.legs = "Adventurer"; charEdit.feet = "Business";
        charEdit.skinTone = SkinSwatches[5]; charEdit.hairColour = HairSwatches[8]; charEdit.bodyTint = TintSwatches[6];
        charEdit.fishbowlHelmet = false;
        CharacterChanged();
        for (int i = 0; i < 20; i++) yield return null;
        yield return Grab(dir, "character_mixed");
        if (lib != null && lib.GetRig("Feminine") != null)
        {
            SetBodyType(lib, "Feminine");
            charEdit.head = "Punk"; charEdit.body = "Casual"; charEdit.legs = "Soldier"; charEdit.feet = "Casual";
            charEdit.fishbowlHelmet = true;
            CharacterChanged();
            for (int i = 0; i < 30; i++) yield return null;
            yield return Grab(dir, "character_feminine");
            charEdit.fishbowlHelmet = false;
        }
        previewHead = true;
        for (int i = 0; i < 40; i++) yield return null;
        yield return Grab(dir, "character_head");
        previewHead = false;
        if (lib != null)
        {
            Random.InitState(7);
            for (int k = 0; k < 3; k++)
            {
                Randomise(lib);
                CharacterChanged();
                for (int i = 0; i < 20; i++) yield return null;
                yield return Grab(dir, "character_random_" + k);
            }
        }
        // named saves: two looks, overwrite one, load the other back, delete one
        bool savesOk = true;
        void Check(bool c, string what) { if (!c) { savesOk = false; Debug.LogError("[CharacterShots] saves: " + what); } }
        var lookA = charEdit.Copy();
        Check(LocalSaves.Save(LocalSaves.Characters, "Field Tech", lookA), "save A");
        SetBodyType(lib, "Feminine"); charEdit.head = "Witch"; charEdit.body = "Witch"; charEdit.legs = "Witch"; charEdit.feet = "Witch";
        CharacterChanged();
        Check(LocalSaves.Save(LocalSaves.Characters, "Witch / C2 operator", charEdit.Copy()), "save B");
        Check(LocalSaves.Save(LocalSaves.Characters, "witch / c2 OPERATOR", charEdit.Copy()), "overwrite B");
        Check(LocalSaves.List(LocalSaves.Characters).Count == 2, $"2 saves expected, {LocalSaves.List(LocalSaves.Characters).Count}");
        var back = LocalSaves.Load<CharacterLook.Data>(LocalSaves.Characters, "field tech");
        Check(back != null && JsonUtility.ToJson(back) == JsonUtility.ToJson(lookA), "A loads back the same");
        Check(LocalSaves.Save(LocalSaves.Characters, "Spare", lookA) && LocalSaves.Delete(LocalSaves.Characters, "Spare")
              && LocalSaves.List(LocalSaves.Characters).Count == 2, "delete");
        saveName = null;
        scroll = new Vector2(0, 100000);
        for (int i = 0; i < 20; i++) yield return null;
        yield return Grab(dir, "character_saves");
        scroll = Vector2.zero;
        Debug.Log($"[CharacterShots] named saves {(savesOk ? "work" : "FAIL")}: {LocalSaves.Folder(LocalSaves.Characters)}");

        var saved = CharacterLook.LoadSaved();
        bool same = saved != null && JsonUtility.ToJson(saved) == JsonUtility.ToJson(charEdit);
        Debug.Log($"[CharacterShots] save {(same ? "round-trips" : "DIFFERS")}: {CharacterLook.SavePath}");
        SetOpen(false);
        var a = SpawnAstronaut();
        for (int i = 0; i < 10; i++) yield return null;
        var look = a != null ? a.GetComponent<CharacterLook>() : null;
        bool wears = look != null && JsonUtility.ToJson(look.Get()) == JsonUtility.ToJson(charEdit);
        Debug.Log($"[CharacterShots] brought-in astronaut wears the saved look: {wears}");
        if (a != null)
        {
            ControlActor(a);
            var ac = a as AstronautController;
            if (ac != null)
            {
                ac.scripted = true;
                ac.SetView(AstronautController.ViewMode.ThirdPerson);
                ac.thirdPersonOrbit = 160; ac.thirdPersonDistance = 3f; ac.scriptPitch = 5;
            }
            for (int i = 0; i < 60; i++) yield return null;
            yield return Grab(dir, "character_in_world");
        }
        Debug.Log($"[CharacterShots] done: {dir}");
        Application.Quit(same && wears && savesOk ? 0 : 1);
    }
}
