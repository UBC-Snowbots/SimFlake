using System;
using System.Collections.Generic;
using UnityEngine;
using TMPro;

/// <summary>
/// Hand-held command device (rule 1.e.vi, first way: "command given by a device carried by the astronaut", 5 points).
/// RMB picks a command, LMB sends it: the screen flashes and <see cref="Sent"/> fires. The screen shows the command in
/// big letters (and READY / SENDING / SENT); it is held like a phone, screen to the eyes, and comes up closer for a moment
/// whenever a button is pressed so it can be read. Not on ROS yet: subscribe to
/// <see cref="Sent"/> (or publish from it) once the rover side has a topic for it.
/// Typed codes: while the device is in hand, letters and arrow keys (as ↑ ↓ ← →) pressed at most <see cref="CodeKeyGap"/> s apart
/// are matched against codes registered with <see cref="AddCode"/>; a match flashes the screen and runs the code's action (the
/// Konami code ↑↑↓↓←→←→BA opens the item menu, <c>Tools/SimMenuItemMenu.cs</c>).
/// </summary>
public class CommandDeviceItem : ActorItem
{
    public string[] commands = { "FOLLOW", "STAY", "FETCH", "COME", "GIVE" };
    public int command;

    /// <summary>(astronaut, command) whenever a command is sent.</summary>
    public static event Action<AstronautController, string> Sent;

    /// <summary>Most time between two keys of a typed code (s).</summary>
    public const float CodeKeyGap = 1.5f;
    static readonly Dictionary<string, Action<AstronautController>> codes = new Dictionary<string, Action<AstronautController>>();
    /// <summary>Register a code (lower case letters/digits, arrows as ↑ ↓ ← →) typed with the device in hand.</summary>
    public static void AddCode(string code, Action<AstronautController> action) { codes[code.ToLowerInvariant()] = action; }
    string typed = "";
    /// <summary>What the arrow keys type into codes.</summary>
    public static readonly char[] Arrows = { '↑', '↓', '←', '→' };
    float lastKeyAt = -10f;

    /// <summary>One typed character (from <see cref="ActorHotbar"/>; tests call it too). 'now' in unscaled seconds.</summary>
    public void Typed(char c, float now)
    {
        if (now - lastKeyAt > CodeKeyGap) typed = "";
        lastKeyAt = now;
        if (!char.IsLetterOrDigit(c) && Array.IndexOf(Arrows, c) < 0) { typed = ""; return; }
        typed += char.ToLowerInvariant(c);
        if (typed.Length > 32) typed = typed.Substring(typed.Length - 32);
        foreach (var kv in codes)
            if (typed.EndsWith(kv.Key, StringComparison.Ordinal))
            {
                typed = "";
                sentAt = Time.time;   // the screen flashes
                kv.Value(Owner);
                return;
            }
    }

    float sentAt = -10f, pressAt = -10f, nextAt = -10f;
    Renderer worldScreen;
    TextMeshPro screenText, headerText, statusText;
    Material screenOn, screenFlash;
    static Texture2D icon;

    public float Pressed => Push(Time.time - pressAt);
    public bool Flashing => Time.time - sentAt < 0.6f;
    /// <summary>0 .. 1: brought up close to the eyes after a button press (up in 0.26 s, held to be read, down again in 0.5 s).</summary>
    public float Inspect
    {
        get
        {
            float since = Time.time - Mathf.Max(pressAt, nextAt);
            if (since < LiftTime) return Mathf.Lerp(inspectFrom, 1f, AstronautController.MinJerk(since / LiftTime));
            if (since < ReadFor) return 1f;
            return 1f - AstronautController.MinJerk((since - ReadFor) / 0.5f);
        }
    }
    const float LiftTime = 0.26f, ReadFor = 1.5f;
    // a push of the thumb: down in 60 ms, there for a moment, off again
    static float Push(float since) => since < 0 || since > 0.24f ? 0f : AstronautController.MinJerk(since / 0.06f) * (1f - AstronautController.MinJerk((since - 0.1f) / 0.14f));
    float inspectFrom;   // where the lift starts if a press comes while it is still up (no drop and re-lift)

    public override Texture2D Icon => icon != null ? icon : icon = MakeIcon((u, v) =>
    {
        bool body = u > 0.3f && u < 0.7f && v > 0.08f && v < 0.92f;
        bool screen = u > 0.36f && u < 0.64f && v > 0.55f && v < 0.84f;
        bool button = (new Vector2(u - 0.5f, v - 0.3f)).magnitude < 0.09f;
        bool antenna = u > 0.58f && u < 0.64f && v >= 0.92f;
        if (screen) return new Color(0.3f, 0.95f, 0.6f);
        if (button) return new Color(1f, 0.45f, 0.1f);
        if (body || antenna) return new Color(0.2f, 0.22f, 0.25f);
        return Color.clear;
    });

    public override string Status => $"DEVICE: <b>{commands[command]}</b>" + (Flashing ? "  <color=#7dff9e>SENT</color>" : "") + "   [LMB] SEND   [RMB] NEXT COMMAND";

    public override void Primary()
    {
        StartLift();
        pressAt = Time.time; sentAt = Time.time;
        Debug.Log($"[Astronaut] {Owner?.displayName}: device command {commands[command]}");
        SimMenu.Notify($"DEVICE: {commands[command]}");
        Sent?.Invoke(Owner, commands[command]);
    }

    /// <summary>The command on the screen, and bit 8 while the screen flashes after a send.</summary>
    public override int NetState
    {
        get => command | (Flashing ? 0x100 : 0);
        set
        {
            command = Mathf.Clamp(value & 0xFF, 0, commands.Length - 1);
            bool flash = (value & 0x100) != 0;
            if (flash && !netFlash) sentAt = pressAt = Time.time;
            netFlash = flash;
        }
    }
    bool netFlash;

    public override void Secondary() { StartLift(); command = (command + 1) % commands.Length; nextAt = Time.time; }

    void StartLift() { inspectFrom = Mathf.Clamp01(Inspect); }

    void EnsureMaterials()
    {
        if (screenOn != null) return;
        // backlit LCD: dark so the bright text reads in full sun; a send flashes it bright with dark text
        screenOn = Mat(new Color(0.02f, 0.06f, 0.04f), 0.9f);
        screenOn.EnableKeyword("_EMISSION"); screenOn.SetColor("_EmissionColor", new Color(0.03f, 0.12f, 0.07f));
        screenFlash = Mat(new Color(0.4f, 1f, 0.6f), 0.9f);
        screenFlash.EnableKeyword("_EMISSION"); screenFlash.SetColor("_EmissionColor", new Color(0.35f, 1f, 0.55f));
    }

    // The device itself: 6.6 x 12 x 2.2 cm, +z = top (antenna), +y = screen side, +x = right of the screen.
    const float W = 0.066f, H = 0.12f, T = 0.022f;
    const float ScreenW = 0.056f, ScreenH = 0.05f, ScreenZ = 0.022f;
    Transform sendButton, nextButton;
    static readonly Vector3 SendAt = new Vector3(-0.009f, T / 2 + 0.002f, -0.03f), NextAt = new Vector3(0.019f, T / 2 + 0.0015f, -0.03f);
    GameObject Build(Transform parent, out Renderer screen)
    {
        EnsureMaterials();
        var root = new GameObject("Command device").transform;
        root.SetParent(parent, false);
        var dark = Mat(new Color(0.16f, 0.17f, 0.19f), 0.45f);
        var rubber = Mat(new Color(0.95f, 0.55f, 0.12f), 0.25f);
        Box(root, "case", Vector3.zero, new Vector3(W, T, H), dark);
        // rubber corner bumpers (a field device)
        foreach (var sx in new[] { -1f, 1f }) foreach (var sz in new[] { -1f, 1f })
            Box(root, "bumper", new Vector3(sx * (W / 2 - 0.006f), 0, sz * (H / 2 - 0.006f)), new Vector3(0.016f, T + 0.003f, 0.016f), rubber);
        Box(root, "bezel", new Vector3(0, T / 2 + 0.0004f, ScreenZ), new Vector3(ScreenW + 0.006f, 0.001f, ScreenH + 0.006f), Mat(new Color(0.05f, 0.05f, 0.06f), 0.6f));
        screen = Box(root, "screen", new Vector3(0, T / 2 + 0.0009f, ScreenZ), new Vector3(ScreenW, 0.001f, ScreenH), screenOn).GetComponent<Renderer>();
        // SEND (LMB, big orange) and NEXT (RMB, small grey) under the screen, where the thumb is
        sendButton = Box(root, "send button", new Vector3(-0.009f, T / 2 + 0.002f, -0.03f), new Vector3(0.024f, 0.003f, 0.024f), Mat(new Color(1f, 0.42f, 0.08f), 0.5f), PrimitiveType.Cylinder).transform;
        nextButton = Box(root, "next button", new Vector3(0.019f, T / 2 + 0.0015f, -0.03f), new Vector3(0.013f, 0.002f, 0.013f), Mat(new Color(0.55f, 0.57f, 0.6f), 0.5f), PrimitiveType.Cylinder).transform;
        Box(root, "antenna", new Vector3(0.02f, 0, H / 2 + 0.022f), new Vector3(0.008f, 0.022f, 0.008f), dark, PrimitiveType.Cylinder).transform.localRotation = Quaternion.Euler(90, 0, 0);

        // the text, three lines: TextMeshPro reads from its -z side, so each faces into the device with its up along the top
        var font = Resources.Load<TMP_FontAsset>("Fonts & Materials/LiberationSans SDF");
        TextMeshPro Line(string name, float z, float height, float size, bool autoSize)
        {
            var go = new GameObject(name);
            go.transform.SetParent(root, false);
            go.transform.localPosition = new Vector3(0, T / 2 + 0.0035f, ScreenZ + z);   // clear of the screen (no z-fighting at a distance)
            go.transform.localRotation = Quaternion.LookRotation(Vector3.down, Vector3.forward);
            var tm = go.AddComponent<TextMeshPro>();
            if (font != null) tm.font = font;
            tm.rectTransform.sizeDelta = new Vector2(ScreenW - 0.005f, height);
            tm.fontSize = size;   // world text: fontSize 1 is ~0.1 m
            if (autoSize) { tm.enableAutoSizing = true; tm.fontSizeMax = size; tm.fontSizeMin = size * 0.45f; }
            tm.alignment = TextAlignmentOptions.Center;
            tm.enableWordWrapping = false;
            tm.overflowMode = autoSize ? TextOverflowModes.Truncate : TextOverflowModes.Overflow;
            tm.richText = true;
            go.GetComponent<Renderer>().shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            return tm;
        }
        headerText = Line("screen header", 0.0175f, 0.009f, 0.042f, false);
        screenText = Line("screen command", 0.001f, 0.02f, 0.115f, true);
        statusText = Line("screen status", -0.017f, 0.009f, 0.042f, false);
        return root.gameObject;
    }

    void Start()
    {
        worldModel = Build(transform, out worldScreen);
        worldModel.SetActive(Selected);
    }

    string shownText, shownHeader, shownStatus;
    void Update()
    {
        bool flashOn = Flashing && Mathf.Repeat(Time.time - sentAt, 0.2f) < 0.12f;
        if (worldScreen != null) worldScreen.sharedMaterial = flashOn ? screenFlash : screenOn;
        if (sendButton != null) sendButton.localPosition = SendAt - Vector3.up * 0.0016f * Push(Time.time - pressAt);
        if (nextButton != null) nextButton.localPosition = NextAt - Vector3.up * 0.0012f * Push(Time.time - nextAt);
        if (screenText == null) return;
        string word = commands[command];
        float sinceSend = Time.time - pressAt, sinceNext = Time.time - nextAt;
        string status;
        if (sinceSend < 0.35f)
        {
            int dots = Mathf.Clamp(Mathf.FloorToInt(sinceSend / 0.35f * 4f), 0, 3);
            status = "SENDING" + new string('.', dots) + new string(' ', 3 - dots);
        }
        else if (sinceSend < 1.8f) status = "SENT TO ROVER";
        else status = "READY";
        Color dim = flashOn ? new Color(0.04f, 0.16f, 0.08f) : new Color(0.37f, 0.66f, 0.48f);
        Color bright = flashOn ? new Color(0.01f, 0.08f, 0.04f) : new Color(0.78f, 1f, 0.85f);
        string header = $"COMMAND {command + 1}/{commands.Length}";
        string big = sinceNext < 0.5f ? $"\u00ab {word} \u00bb" : word;
        if (header != shownHeader) { headerText.text = header; shownHeader = header; }
        if (big != shownText) { screenText.text = "<b>" + big + "</b>"; shownText = big; }
        if (status != shownStatus) { statusText.text = status; shownStatus = status; }
        headerText.color = dim;
        screenText.color = bright;
        statusText.color = status == "READY" ? dim : bright;
    }

    // Held like a phone in the right hand: palm under the back, fingers round the left edge, thumb over the buttons,
    // screen square to the eyes and upright in the view, low and to the right; it follows the look (look down to
    // bring it up into view). After a button press it comes up closer to be read, then goes back down. The thumb pushes the
    // button, the hand gives a little under it. It breathes with the chest and is never dead still.
    void Plan(AstronautController body, out Vector3 pos, out Quaternion rot, out Vector3 grip, out Vector3 fingers, out Vector3 thumb)
    {
        var L = body.Look;
        float lift = Inspect, p = Push(Time.time - pressAt - 0.02f), pn = Push(Time.time - nextAt - 0.02f), t = Time.time;
        // At rest it is held at chest height in front of the body (the arms are short: 0.42 m shoulder to wrist): look
        // down at it to read it (it comes up a little as the head goes down). After a button press it is brought up in
        // front of the look for a moment, so whatever was pressed can be read.
        float down = Mathf.SmoothStep(0, 1, Mathf.InverseLerp(15f, 45f, body.Pitch));
        Vector3 restLocal = new Vector3(0.11f, -0.30f + 0.06f * down, 0.17f + 0.05f * down);
        Vector3 upLocal = new Vector3(0.05f, -0.125f, 0.28f);
        // breath (~15 a minute, a few mm) and the slow wander of an unsupported hand
        float breath = Mathf.Sin(t * 1.6f);
        Vector3 idle = new Vector3(0.0018f * Mathf.Sin(t * 0.9f) + 0.001f * Mathf.Sin(t * 2.3f), 0.0035f * breath + 0.001f * Mathf.Sin(t * 1.9f + 1f), 0.0015f * Mathf.Sin(t * 1.1f + 2f));
        Quaternion yawFrame = body.transform.rotation, lookFrame = yawFrame * Quaternion.Euler(Mathf.Clamp(body.Pitch, -10f, 70f), 0, 0);
        // on the way up it swings out a little: the forearm turns about the elbow
        Vector3 arc = yawFrame * new Vector3(0.022f, 0.004f, 0.03f) * Mathf.Sin(Mathf.PI * lift);
        pos = Vector3.Lerp(L.position + yawFrame * restLocal, L.position + lookFrame * upLocal, lift) + arc + yawFrame * idle;
        Vector3 n = (L.position - pos).normalized;                       // screen normal: to the eye
        // lowered it rests in the hand flatter than square to the eyes
        n = Vector3.Slerp(n, (n + yawFrame * Vector3.up * 0.55f).normalized, (1f - lift) * (1f - down));
        Vector3 top = Vector3.ProjectOnPlane(Vector3.Slerp(yawFrame * Vector3.up, L.up, 0.7f), n);
        if (top.sqrMagnitude < 0.01f) top = Vector3.ProjectOnPlane(yawFrame * Vector3.forward, n);
        rot = Quaternion.LookRotation(top.normalized, n);   // text (nearly) level in the view
        // the push: in along the screen normal, tipping about the fingers behind it; the wrist takes it up
        pos -= n * (0.0045f * p + 0.003f * pn);
        rot = rot * Quaternion.Euler(-3.5f * p - 2f * pn, 0, 1.6f * p - 2.5f * pn) * Quaternion.Euler(0.8f * Mathf.Sin(t * 1.25f), 0.7f * Mathf.Sin(t * 0.8f + 1f), 0.6f * breath);
        Vector3 dx = rot * Vector3.right, dy = rot * Vector3.up, dz = rot * Vector3.forward;
        // low on the back, so the fingers come round the left edge beside the buttons, not over the screen
        grip = pos - dy * 0.004f + dx * 0.024f - dz * 0.042f;
        fingers = (-dx + dz * 0.15f).normalized;
        thumb = (dz + dx * 0.25f).normalized;
    }

    // It lives in the right trouser pocket: the hand goes in with it, fingers down.
    public override void StowPlace(AstronautController body, out Vector3 pos, out Quaternion rot)
        => body.OnBody(true, new Vector3(0.115f, 0.005f, 0.04f), Quaternion.LookRotation(new Vector3(0f, 0.25f, 1f), new Vector3(-1f, 0.1f, 0.15f)), out pos, out rot);
    public override bool WornVisible => false;
    public override float HoldGrip => 0.35f;
    public override float DrawTime => 0.3f;

    public override void ArmTargets(AstronautController body, ref HandTarget right, ref HandTarget left)
    {
        Plan(body, out var pos, out var rot, out var grip, out var f, out var th);
        right.active = right.ik = true;
        right.position = body.WristForGrip(true, grip, f, th);
        right.fingers = f;
        right.thumb = th;
        right.grip = 0.35f;
        right.hasDigits = true; right.digits = new Vector4(0.3f, 0.36f, 0.42f, 0.46f); right.thumbCurl = 0.2f;
        // the thumb waits over SEND (or slides over to NEXT) and pushes it
        float sinceNext = Time.time - nextAt, sinceSend = Time.time - pressAt;
        float onNext = sinceNext < sinceSend ? 1f - AstronautController.MinJerk((sinceNext - 0.45f) / 0.25f) : 0f;
        float push = Mathf.Max(Push(sinceSend), Push(sinceNext));
        Vector3 at = Vector3.Lerp(SendAt, NextAt, onNext) + Vector3.up * Mathf.Lerp(0.012f + 0.004f * Inspect, 0.0035f, push);
        right.thumbTip = pos + rot * at; right.thumbWeight = 1f;
        right.hasPole = true;   // elbow down by the side, not out like a wing
        right.pole = body.transform.TransformPoint(new Vector3(0.32f, 0.9f - body.Crouch * body.crouchHipDrop, 0.05f));
        Telling(body, ref left);
    }

    // What people do with the free hand while they tell something to something that can't hear them: a small version of the
    // gesture that means it, from the elbow, once the button is pushed.
    void Telling(AstronautController body, ref HandTarget left)
    {
        float t = Time.time - sentAt - 0.3f;
        if (pressAt < sentAt - 0.01f || t < 0 || t > TellFor || body.MoveBlend > 0.6f && body.RunBlend > 0.3f) return;
        switch (commands[command])
        {
            case "FOLLOW": case "COME": left = BeckonPose.Arm(body, false, t - 0.2f, 0.25f); if (t > 0.2f + 2 * 0.92f) left = BeckonPose.Arm(body, false, 0, 0.25f); break;
            case "STAY": left = StopPose.Arm(body, false, Mathf.Min(t, 1.7f), 0.55f); break;
            case "FETCH": left = PointPose.Arm(body, false, Mathf.Min(t, 1.8f), 0.6f); break;
            default:   // GIVE: the open hand out, palm down, patting down: put it there
                float pat = Mathf.Sin(Mathf.PI * Mathf.Clamp01(Mathf.Repeat(t - 0.35f, 0.45f) / 0.45f)) * (t > 0.35f && t < 1.25f ? 1f : 0f);
                left = body.ArmPose(false, new Vector3(0.3f, -0.9f - 0.1f * pat, 0.6f), new Vector3(0f, -0.05f - 0.3f * pat, 1f), new Vector3(0.05f, 0.12f - 0.25f * pat, 1f), new Vector3(-1f, 0, 0), 0.06f); break;
        }
        left.phase = 10 + left.phase + 20 * command; if (left.blendTime <= 0) left.blendTime = 0.35f;
    }
    float TellFor => commands[command] == "FOLLOW" || commands[command] == "COME" ? 2.1f : 1.6f;

    public override void Body(AstronautController body, ref AstronautController.Bearing b)
    {
        // looks at the screen while it is up, then at the rover (where the astronaut looks)
        float read = Inspect * (1f - Mathf.InverseLerp(0.75f, 1.0f, Time.time - pressAt) * (Time.time - pressAt < ReadFor ? 1f : 0f));
        b.nod = 11f * read; b.headTurn = 5f * read; b.lean = 1.5f * read;
        float t = Time.time - sentAt - 0.3f;
        if (t > 0 && t < TellFor && pressAt >= sentAt - 0.01f) { b.twist += 5f; if (commands[command] == "STAY") b.lean += 2f; }
        b.rate = 13f;
    }

    // Where the plan puts it relative to the plan's hand, applied to where the hand really is (so it stays in the hand
    // while the arm comes up after switching items, or can't quite reach).
    public override void PoseWorld(AstronautController body)
    {
        if (worldModel == null) return;
        Plan(body, out var pos, out var rot, out var grip, out var f, out var th);
        Quaternion planHand = Quaternion.LookRotation(f, Vector3.ProjectOnPlane(th, f));
        body.HandFrame(true, out var hp, out var hr);
        Quaternion inv = Quaternion.Inverse(planHand);
        worldModel.transform.SetPositionAndRotation(hp + hr * (inv * (pos - grip)), hr * (inv * rot));
    }
}
