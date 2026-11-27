using System;
using UnityEngine;

/// <summary>
/// Hand-held command device (rule 1.e.vi, first way: "command given by a device carried by the astronaut", 5 points).
/// RMB picks a command, LMB sends it: the screen flashes and <see cref="Sent"/> fires. Not on ROS yet: subscribe to
/// <see cref="Sent"/> (or publish from it) once the rover side has a topic for it.
/// </summary>
public class CommandDeviceItem : ActorItem
{
    public string[] commands = { "FOLLOW", "STAY", "FETCH", "COME", "GIVE" };
    public int command;

    /// <summary>(astronaut, command) whenever a command is sent.</summary>
    public static event Action<AstronautController, string> Sent;

    float sentAt = -10f, pressAt = -10f;
    Renderer worldScreen, viewScreen;
    Material screenOn, screenFlash;
    static Texture2D icon;

    public float Pressed => Mathf.Clamp01(1 - (Time.time - pressAt) / 0.25f);
    public bool Flashing => Time.time - sentAt < 0.6f;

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
        pressAt = Time.time; sentAt = Time.time;
        Debug.Log($"[Astronaut] {Owner?.displayName}: device command {commands[command]}");
        SimMenu.Notify($"DEVICE: {commands[command]}");
        Sent?.Invoke(Owner, commands[command]);
    }

    public override void Secondary() { command = (command + 1) % commands.Length; pressAt = Time.time; }

    void EnsureMaterials()
    {
        if (screenOn != null) return;
        screenOn = Mat(new Color(0.15f, 0.55f, 0.4f), 0.9f);
        screenOn.EnableKeyword("_EMISSION"); screenOn.SetColor("_EmissionColor", new Color(0.05f, 0.3f, 0.18f));
        screenFlash = Mat(new Color(0.4f, 1f, 0.6f), 0.9f);
        screenFlash.EnableKeyword("_EMISSION"); screenFlash.SetColor("_EmissionColor", new Color(0.3f, 1f, 0.5f));
    }

    // The device itself: 11 x 6 x 2.4 cm, +z = top (antenna), +y = screen side.
    GameObject Build(Transform parent, out Renderer screen)
    {
        EnsureMaterials();
        var root = new GameObject("Command device").transform;
        root.SetParent(parent, false);
        var dark = Mat(new Color(0.16f, 0.17f, 0.19f), 0.45f);
        Box(root, "case", Vector3.zero, new Vector3(0.06f, 0.024f, 0.11f), dark);
        screen = Box(root, "screen", new Vector3(0, 0.0125f, 0.022f), new Vector3(0.044f, 0.002f, 0.04f), screenOn).GetComponent<Renderer>();
        Box(root, "button", new Vector3(0, 0.0125f, -0.025f), new Vector3(0.022f, 0.006f, 0.022f), Mat(new Color(1f, 0.42f, 0.08f), 0.5f), PrimitiveType.Cylinder);
        Box(root, "antenna", new Vector3(0.02f, 0, 0.075f), new Vector3(0.006f, 0.02f, 0.006f), dark, PrimitiveType.Cylinder).transform.localRotation = Quaternion.Euler(90, 0, 0);
        return root.gameObject;
    }

    void Start()
    {
        worldModel = Build(transform, out worldScreen);
        worldModel.SetActive(Selected);
    }

    void Update()
    {
        var m = Flashing && Mathf.Repeat(Time.time - sentAt, 0.2f) < 0.12f ? screenFlash : screenOn;
        if (worldScreen != null) worldScreen.sharedMaterial = m;
        if (viewScreen != null) viewScreen.sharedMaterial = m;
    }

    public override void PoseWorld(AstronautController body, Transform rightHand, Transform leftHand)
    {
        if (worldModel == null) return;
        body.HandFrame(true, out var p, out var r);
        // along the fingers, screen facing forward-up
        worldModel.transform.SetPositionAndRotation(p, r * Quaternion.Euler(0, 0, 0));
    }

    public override GameObject BuildViewModel(Transform grip)
    {
        var g = Build(grip, out viewScreen);
        // held upright in the fist, screen towards the eye
        g.transform.localPosition = new Vector3(0, 0.0f, 0.0f);
        g.transform.localRotation = Quaternion.Euler(-60, 0, 0);
        return g;
    }

    public override void ViewPose(out Vector3 rightHand, out Vector3 leftHand, out float grip, out bool leftHolds)
    {
        float p = Pressed;
        rightHand = new Vector3(0.18f, -0.21f + p * 0.02f, 0.46f);
        leftHand = new Vector3(-0.25f, -0.27f, 0.45f);
        grip = 0.85f; leftHolds = false;
    }
}
