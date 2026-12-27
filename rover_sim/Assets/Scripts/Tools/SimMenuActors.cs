using System.Collections.Generic;
using UnityEngine;

// SimMenu: switching control between the rover and actors (the astronaut), the actor HUD (hotbar, crosshair, suit
// camera preview), the ROVER AND WORLD tab's ASTRONAUT section and the --actor-shots test.
public partial class SimMenu
{
    public KeyCode controlKey = KeyCode.Tab;
    public KeyCode poseKey = KeyCode.T;
    const string AstronautResource = "Actors/Astronaut";

    /// <summary>A short message at the top of the screen (any script).</summary>
    public static void Notify(string msg) { if (Instance != null) Instance.Toast(msg); }

    Actor pendingControl; bool pendingRelease;

    void UpdateActors()
    {
        HudMotion();
        if (pendingRelease) { pendingRelease = false; ReleaseToRover(); }
        if (pendingControl != null) { var a = pendingControl; pendingControl = null; ControlActor(a); }
        if (DeathViewKeys()) return;                        // dead: Tab / V leave the body, nothing else
        if (!open && !chatOpen && Input.GetKeyDown(controlKey)) CycleControl();
        UpdatePoseWheel();
    }

    // ---------------------------------------------------------------- pose wheel (hold T)

    const int WheelSlots = 8;
    bool wheelOpen; Vector2 wheelVec; int wheelSel = -1, wheelPicked = -1;

    // Hold T: the wheel opens and the mouse picks a pose instead of turning (flick towards it); release T to do it.
    // A tap (no flick) stops the pose. Picking the pose being held also stops it.
    void UpdatePoseWheel()
    {
        var a = Actor.Current as AstronautController;
        if (a != null && a.scripted) return;      // tests open it themselves
        if (a == null || open || chatOpen) { if (wheelOpen && a != null) a.lookLocked = false; wheelOpen = false; return; }
        if (Input.GetKeyDown(poseKey)) { wheelOpen = true; wheelVec = Vector2.zero; wheelSel = wheelPicked = -1; a.lookLocked = true; }
        if (!wheelOpen) return;
        wheelVec = Vector2.ClampMagnitude(wheelVec + new Vector2(Input.GetAxis("Mouse X"), Input.GetAxis("Mouse Y")) * 0.08f, 1.2f);
        wheelSel = wheelVec.magnitude > 0.35f ? WheelSector(wheelVec) : -1;
        if (Input.GetKeyUp(poseKey))
        {
            wheelOpen = false; a.lookLocked = false; wheelPicked = wheelSel;
            var p = wheelSel >= 0 && wheelSel < ActorPose.All.Count ? ActorPose.All[wheelSel] : null;
            if (p == null && wheelSel >= 0) return;                 // an empty place: nothing changes
            a.Pose = p == a.Pose ? null : p;
            Toast(a.Pose != null ? "POSE: " + a.Pose.Name : "POSE STOPPED");
        }
    }

    static int WheelSector(Vector2 v)
    {
        float ang = Mathf.Atan2(v.x, v.y) * Mathf.Rad2Deg;   // 0 = up, clockwise
        return ((Mathf.RoundToInt(ang / (360f / WheelSlots)) % WheelSlots) + WheelSlots) % WheelSlots;
    }

    // ---------------------------------------------------------------- the HUD's movement (advanced once a frame, drawn in OnGUI)

    float wheelT;                                        // 0 closed .. 1 open
    readonly float[] wheelHover = new float[WheelSlots]; // 0 .. 1: the mouse is on it
    readonly float[] slotLift = new float[ActorHotbar.Slots], slotNew = new float[ActorHotbar.Slots];
    float slotX, slotV, slotFrame, statusT = 1f; int statusOf = -1, slotCount;
    static readonly string[] SlotKeys = { "1", "2", "3", "4", "5", "6", "7", "8", "9" };
    GUIStyle sWheelName, sWheelNone, sWheelNow, sWheelHint;
    Texture2D texDot;

    static float Follow(float x, float to, float rate, float dt) => Mathf.Lerp(x, to, 1f - Mathf.Exp(-rate * dt));
    /// <summary>0..1 a little past 1 and back.</summary>
    static float Spring01(float x) { x = Mathf.Clamp01(x) - 1f; return 1f + x * x * (2.2f * x + 1.2f); }

    void HudMotion()
    {
        float dt = Time.captureDeltaTime > 0 ? Time.captureDeltaTime : Mathf.Min(Time.unscaledDeltaTime, 0.05f);
        wheelT = Mathf.MoveTowards(wheelT, wheelOpen ? 1f : 0f, dt / (wheelOpen ? 0.24f : 0.16f));
        for (int i = 0; i < WheelSlots; i++) wheelHover[i] = Follow(wheelHover[i], wheelT > 0 && i == (wheelOpen ? wheelSel : wheelPicked) ? 1f : 0f, 22f, dt);
        var a = Actor.Current as AstronautController;
        var hb = a != null ? a.Hotbar : null;
        if (hb == null) return;
        bool full = hb.selected < hb.items.Count;
        for (int i = 0; i < slotLift.Length; i++)
        {
            slotLift[i] = Follow(slotLift[i], full && i == hb.selected ? 1f : 0f, 18f, dt);
            slotNew[i] = i >= slotCount && i < hb.items.Count ? 1f : Follow(slotNew[i], 0f, 9f, dt);      // something new pops in
        }
        if (slotCount == 0) System.Array.Clear(slotNew, 0, slotNew.Length);
        slotCount = hb.items.Count;
        if (slotFrame < 0.02f) { slotX = hb.selected; slotV = 0; }
        slotX = Mathf.SmoothDamp(slotX, hb.selected, ref slotV, 0.055f, Mathf.Infinity, Mathf.Max(dt, 1e-4f));
        slotFrame = Follow(slotFrame, full ? 1f : 0f, 18f, dt);
        int of = a.IsLimp ? 1000 : a.Pose != null ? 100 + ActorPose.All.IndexOf(a.Pose) : hb.selected;
        if (of != statusOf) { statusOf = of; statusT = 0; }
        statusT = Follow(statusT, 1f, 12f, dt);
    }

    void DrawPoseWheel(AstronautController a)
    {
        if (sWheelName == null)
        {
            sWheelName = new GUIStyle(sHead) { alignment = TextAnchor.MiddleCenter }; sWheelNone = new GUIStyle(sSub) { alignment = TextAnchor.MiddleCenter };
            sWheelNow = new GUIStyle(sWheelName); sWheelNow.normal.textColor = Orange; sWheelHint = new GUIStyle(sSub) { alignment = TextAnchor.MiddleCenter };
            texDot = new Texture2D(16, 16, TextureFormat.RGBA32, false) { hideFlags = HideFlags.HideAndDontSave };
            for (int y = 0; y < 16; y++) for (int x = 0; x < 16; x++) texDot.SetPixel(x, y, new Color(1, 1, 1, Mathf.Clamp01(7.5f - new Vector2(x - 7.5f, y - 7.5f).magnitude)));
            texDot.Apply();
        }
        Vector2 c = new Vector2(viewW / 2, viewH / 2);
        const float w = 130, h = 36;
        var was = GUI.color; var m = GUI.matrix;
        float mid = Mathf.SmoothStep(0, 1, wheelT * 1.5f);
        GUI.color = new Color(1, 1, 1, mid);
        // the middle: what the mouse is on, else what is being done
        int look = wheelOpen ? wheelSel : wheelPicked;
        var on = look >= 0 && look < ActorPose.All.Count ? ActorPose.All[look] : null;
        float mw = 180 * Mathf.Lerp(0.6f, 1f, mid);
        Fill(new Rect(c.x - mw / 2, c.y - 24, mw, 48), new Color(0.02f, 0.07f, 0.10f, 0.75f * mid));
        GUI.Label(new Rect(c.x - 90, c.y - 24, 180, 24), on != null ? on.Name : a.Pose != null ? a.Pose.Name : "NO POSE", on == null && a.Pose != null ? sWheelNow : sWheelName);
        GUI.Label(new Rect(c.x - 90, c.y, 180, 22), on == null ? "TAP T: STOP" : on == a.Pose && wheelOpen ? "STOP DOING IT" : on.Hint, sWheelHint);
        for (int i = 0; i < WheelSlots; i++)
        {
            // they fly out one after the other, clockwise; closing they fade where they are, the chosen one last
            float k = wheelOpen ? Mathf.Clamp01(wheelT * 1.55f - i * 0.07f) : 1f, hov = wheelHover[i];
            float alpha = wheelOpen ? Mathf.Clamp01(k * 1.8f) : Mathf.Clamp01(wheelT * (i == wheelPicked ? 2.2f : 1.1f));
            if (alpha <= 0) continue;
            float ang = (i * 360f / WheelSlots - 24f * (1f - Mathf.SmoothStep(0, 1, k))) * Mathf.Deg2Rad;
            float r = 175f * Mathf.LerpUnclamped(0.45f, 1f, Spring01(k)) + 12f * hov, z = Mathf.Lerp(0.7f, 1f, k) * (1f + 0.13f * hov);
            Vector2 p = new Vector2(c.x + Mathf.Sin(ang) * r, c.y - Mathf.Cos(ang) * r);
            GUI.matrix = m * Matrix4x4.TRS(new Vector3(p.x, p.y, 0), Quaternion.identity, new Vector3(z, z, 1));
            var rect = new Rect(-w / 2, -h / 2, w, h);
            bool has = i < ActorPose.All.Count;
            GUI.color = new Color(1, 1, 1, alpha); GUI.DrawTexture(rect, texSlot);
            if (hov > 0.02f) { GUI.color = new Color(1, 1, 1, alpha * hov); GUI.DrawTexture(rect, texSlotOn); GUI.color = new Color(1, 1, 1, alpha); }
            GUI.Label(rect, has ? ActorPose.All[i].Name : "-", !has ? sWheelNone : ActorPose.All[i] == a.Pose ? sWheelNow : sWheelName);
        }
        GUI.matrix = m;
        // where the mouse has gone
        if (wheelOpen && wheelVec.sqrMagnitude > 0.0025f)
        {
            Vector2 d = new Vector2(wheelVec.x, -wheelVec.y); float n = d.magnitude; d *= Mathf.Lerp(40f, 122f, Mathf.Clamp01(n / 1.2f)) / n;
            d.x *= 1.1f;
            GUI.color = new Color(Orange.r, Orange.g, Orange.b, mid * Mathf.Clamp01(n * 3f));
            GUI.DrawTexture(new Rect(c.x + d.x - 5, c.y + d.y - 5, 10, 10), texDot);
        }
        GUI.color = was;
    }

    List<Actor> Actors()
    {
        var l = new List<Actor>();
        foreach (var a in Actor.All) if (a != null && a.isActiveAndEnabled && a.CanControl) l.Add(a);
        return l;
    }

    /// <summary>Tab: rover -> first actor -> next actor ... -> rover. With no actor in the scene, one astronaut is
    /// brought in next to the rover.</summary>
    public void CycleControl()
    {
        var list = Actors();
        if (Actor.Current == null)
        {
            if (list.Count == 0)
            {
                // nobody to play: a network client never gets a fresh one (the host gave it its own), nor does a world where
                // someone died (no respawn)
                if (SimFlake.Net.NetSession.IsClient || AnyoneDead()) { ReleaseToRover(); Toast(SimFlake.Net.NetSession.IsClient ? "YOUR ASTRONAUT IS DEAD" : "NOBODY LEFT TO PLAY"); return; }
                var spawned = SpawnAstronaut();
                if (spawned == null) { Toast("NO ASTRONAUT IN THIS BUILD"); return; }
                list.Add(spawned);
            }
            ControlActor(list[0]);
            return;
        }
        int i = list.IndexOf(Actor.Current);
        if (i >= 0 && i + 1 < list.Count) ControlActor(list[i + 1]);
        else ReleaseToRover();
    }

    void ControlActor(Actor a)
    {
        var cam = following && followCam != null ? followCam : ViewCamera();
        if (cam == null) { Toast("NO VIEW CAMERA IN THIS SCENE"); return; }
        CameraFlight.Begin();
        foreach (var b in cam.GetComponents<MonoBehaviour>())
            if (b is FollowCamera || b is FreeFlyCamera || b is CameraOrbit || b is RGBCameraObject) b.enabled = false;
        following = false; followCam = null;
        Actor.Control(a, cam);
        Toast($"YOU ARE {a.displayName.ToUpperInvariant()}   [{KeyName(controlKey)}] " + (Actors().Count > 1 ? "NEXT" : "BACK TO THE ROVER"));
    }

    void ReleaseToRover()
    {
        if (Actor.Current != null) Actor.Current.Release();
        FindRovers();
        SetFollow(rovers.Count > 0);
    }

    static string KeyName(KeyCode k) => k.ToString().Replace("Alpha", "").ToUpperInvariant();

    /// <summary>An astronaut from Resources/Actors/Astronaut, on the ground 3 m to the right of the rover (or in
    /// front of the camera).</summary>
    public Actor SpawnAstronaut()
    {
        var prefab = Resources.Load<GameObject>(AstronautResource);
        if (prefab == null) return null;
        FindRovers();
        Vector3 p; float yaw;
        if (rovers.Count > 0)
        {
            var r = rovers[roverIndex];
            Vector3 right = Vector3.ProjectOnPlane(r.right, Vector3.up).normalized, fwd = Vector3.ProjectOnPlane(r.forward, Vector3.up).normalized;
            p = r.position + right * 3f - fwd * 1f;
            yaw = Quaternion.LookRotation(fwd).eulerAngles.y;
        }
        else
        {
            var cam = ViewCamera();
            if (cam == null) return null;
            Vector3 fwd = Vector3.ProjectOnPlane(cam.transform.forward, Vector3.up).normalized;
            p = cam.transform.position + fwd * 3f;
            yaw = cam.transform.eulerAngles.y;
        }
        if (Physics.Raycast(p + Vector3.up * 50f, Vector3.down, out var hit, 200f, ~0, QueryTriggerInteraction.Ignore)) p.y = hit.point.y + 0.05f;
        var go = Instantiate(prefab, p, Quaternion.Euler(0, yaw, 0));
        go.name = prefab.name;
        return go.GetComponent<Actor>();
    }

    // ---------------------------------------------------------------- HUD

    Texture2D texSlot, texSlotOn;
    GUIStyle sSlotKey, sItemStatus;

    void DrawActorHud()
    {
        if (!(Actor.Current is AstronautController a)) return;
        if (texSlot == null)
        {
            texSlot = Chamfer(new Color(0.02f, 0.07f, 0.10f, 0.72f), CyanDim, 8, true, false, false, true, 1);
            texSlotOn = Chamfer(new Color(0.08f, 0.2f, 0.24f, 0.85f), Orange, 8, true, false, false, true, 2);
            sSlotKey = new GUIStyle(sSub) { alignment = TextAnchor.UpperLeft, fontSize = 12 };
            sItemStatus = new GUIStyle(sLabel) { alignment = TextAnchor.MiddleCenter, wordWrap = false, fontSize = 14 };
            sItemStatus.normal.textColor = Text;
        }

        // crosshair (first person)
        if (a.view == AstronautController.ViewMode.FirstPerson && !(a.Pose == null && a.Hotbar != null && a.Hotbar.Current != null && a.Hotbar.Current.HidesCrosshair))
        {
            Fill(new Rect(viewW / 2 - 1, viewH / 2 - 7, 2, 5), new Color(1, 1, 1, 0.7f));
            Fill(new Rect(viewW / 2 - 1, viewH / 2 + 2, 2, 5), new Color(1, 1, 1, 0.7f));
            Fill(new Rect(viewW / 2 - 7, viewH / 2 - 1, 5, 2), new Color(1, 1, 1, 0.7f));
            Fill(new Rect(viewW / 2 + 2, viewH / 2 - 1, 5, 2), new Color(1, 1, 1, 0.7f));
        }

        // an item in reach
        var pickup = ItemPickup.Nearest(a);
        if (pickup != null && !pickup.hidden && !wheelOpen)
        {
            var pr = new Rect(viewW / 2 - 160, viewH / 2 + 34, 320, 26);
            Fill(pr, new Color(0.02f, 0.07f, 0.10f, 0.6f));
            GUI.Label(pr, $"[E] PICK UP {pickup.label}", sItemStatus);
        }

        // hotbar
        var hb = a.Hotbar;
        int n = ActorHotbar.Slots;
        float s = 58, gap = 6, w = n * s + (n - 1) * gap;
        float x0 = (viewW - w) / 2, y0 = viewH - s - 22;
        var was = GUI.color;
        for (int i = 0; i < n; i++) GUI.DrawTexture(new Rect(x0 + i * (s + gap), y0 - 7f * slotLift[i], s, s), texSlot);
        if (slotFrame > 0.01f)
        {
            // the orange frame slides from slot to slot, stretched while it moves
            float stretch = Mathf.Min(26f, Mathf.Abs(slotV) * 1.6f), fx = x0 + slotX * (s + gap);
            GUI.color = new Color(1, 1, 1, slotFrame);
            GUI.DrawTexture(new Rect(fx - stretch / 2, y0 - 7f * slotFrame + stretch * 0.08f, s + stretch, s - stretch * 0.16f), texSlotOn);
            GUI.color = was;
        }
        for (int i = 0; i < n; i++)
        {
            var r = new Rect(x0 + i * (s + gap), y0 - 7f * slotLift[i], s, s);
            if (hb != null && i < hb.items.Count && hb.items[i] != null && hb.items[i].Icon != null)
            {
                float g = (s - 18) * (1f + 0.16f * slotLift[i] + 0.5f * slotNew[i]);
                // not in the hand yet: a little dimmer
                if (i == hb.selected && a.ItemInHand != hb.items[i] && a.Pose == null) GUI.color = new Color(1, 1, 1, 0.55f);
                GUI.DrawTexture(new Rect(r.center.x - g / 2, r.center.y - g / 2, g, g), hb.items[i].Icon, ScaleMode.ScaleToFit);
                GUI.color = was;
            }
            GUI.Label(new Rect(r.x + 5, r.y + 2, 20, 16), SlotKeys[i], sSlotKey);
        }
        var cur = hb != null ? hb.Current : null;
        string status = a.IsLimp ? (a.LimpNow == AstronautController.LimpState.GettingUp ? "GETTING UP"
                                    : a.GetUpQueued ? "GETTING UP WHEN THE BODY STOPS"
                                    : $"<b>RAGDOLL</b>   [{KeyName(AstronautController.LimpKey)}] GET UP   [V] {(a.view == AstronautController.ViewMode.FirstPerson ? "WATCH THE BODY" : "EYES")}")
                      : a.Pose != null ? $"POSE: <b>{a.Pose.Name}</b>   [{KeyName(poseKey)}] TAP TO STOP, HOLD FOR THE WHEEL"
                      : cur != null ? cur.Status : $"EMPTY HANDS   [{KeyName(poseKey)}] HOLD FOR POSES";
        y0 -= 6f;       // room for the lifted slot
        Fill(new Rect(x0, y0 - 34, w, 26), new Color(0.02f, 0.07f, 0.10f, 0.6f));
        GUI.color = new Color(1, 1, 1, 0.25f + 0.75f * statusT);
        GUI.Label(new Rect(x0, y0 - 34 + 5f * (1f - statusT), w, 26), status, sItemStatus);
        GUI.color = was;
        if (wheelT > 0.01f) DrawPoseWheel(a);
        GUI.Label(new Rect(x0, viewH - 20, w, 18),
            (a.Parkour ? "<color=#ff9a3c><b>PARKOUR</b></color>   " : "") + $"[{KeyName(controlKey)}] ROVER   [V] {(a.view == AstronautController.ViewMode.FirstPerson ? "THIRD" : "FIRST")} PERSON   " +
            $"[M] SUIT CAMERA: {a.suitCameraMount.ToString().ToUpperInvariant()}   [P] {(a.showSuitCamera ? "HIDE" : "SHOW")} SUIT CAMERA   [{KeyName(AstronautController.LimpKey)}] RAGDOLL   [ESC] MENU",
            new GUIStyle(sSub) { alignment = TextAnchor.MiddleCenter });

        // suit camera picture-in-picture: exactly what goes out on the image topic
        if (a.showSuitCamera && a.SuitCameraTexture != null)
        {
            var r = new Rect(viewW - 340, 20, 320, 240);
            Fill(new Rect(r.x - 3, r.y - 3, r.width + 6, r.height + 6), Orange);
            GUI.DrawTexture(r, a.SuitCameraTexture, ScaleMode.StretchToFill, false);
            var cap = a.suitCamera != null ? a.suitCamera.GetComponent<RGBCameraCapture>() : null;
            GUI.Label(new Rect(r.x + 6, r.yMax - 20, r.width, 18), cap != null ? $"{cap.imageTopic}  {cap.width}x{cap.height} @ {cap.fps} Hz" : "SUIT CAMERA", sSub);
        }
    }

    // ---------------------------------------------------------------- ROVER AND WORLD tab

    void DrawActors()
    {
        Section("ASTRONAUT");
        var list = Actors();
        foreach (var a in list)
        {
            Row(a.displayName.ToUpperInvariant());
            bool cur = Actor.Current == a;
            if (GUILayout.Button(cur ? "IN CONTROL" : "TAKE CONTROL", cur ? sSegOn : sSegOff, GUILayout.Height(28), GUILayout.Width(140)) && !cur)
            { pendingControl = a; SetOpen(false); }
            if (a is AstronautController ac)
            {
                GUILayout.Space(10);
                int m = Seg((int)ac.suitCameraMount, new[] { "HELMET CAM", "CHEST CAM", "SHOULDER CAM" });
                if (m != (int)ac.suitCameraMount) ac.SetSuitCameraMount((AstronautController.SuitCameraMount)m);
                GUILayout.Space(10);
                int v = Seg((int)ac.view, new[] { "1ST PERSON", "3RD PERSON" });
                if (v != (int)ac.view) ac.SetView((AstronautController.ViewMode)v);
            }
            EndRow();
        }
        GUILayout.BeginHorizontal();
        if (Actor.Current != null && GUILayout.Button("BACK TO THE ROVER", sSegOff, GUILayout.Height(28), GUILayout.Width(190))) { pendingRelease = true; SetOpen(false); }
        if (GUILayout.Button(list.Count == 0 ? "BRING IN AN ASTRONAUT" : "ADD ANOTHER ASTRONAUT", sSegOff, GUILayout.Height(28), GUILayout.Width(230)))
        {
            var a = SpawnAstronaut();
            Toast(a != null ? "ASTRONAUT ADDED NEXT TO THE ROVER" : "NO ASTRONAUT IN THIS BUILD");
        }
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
        Hint($"[{KeyName(controlKey)}] switches between the rover and each astronaut (one is brought in next to the rover if the world has none). " +
             "The suit camera publishes /astronaut/camera/image_raw + camera_info (the second astronaut /astronaut2/...). " +
             "The rover keeps running while you walk: arrow keys and ROS still drive it. Their look: the CHARACTER tab.");
    }

    List<Hotkey> ActorHotkeys()
    {
        bool on = Actor.Current != null;
        return new List<Hotkey>
        {
            new Hotkey { keys = KeyName(controlKey), action = "Rover / astronaut (brings one in if none)", available = true },
            new Hotkey { keys = "W A S D", action = "Walk (SHIFT run)", available = on },
            new Hotkey { keys = "SPACE / CTRL", action = "Jump / crouch (hold)", available = on },
            new Hotkey { keys = "1-9 / SCROLL", action = "Pick a hotbar item", available = on },
            new Hotkey { keys = "LMB / RMB", action = "Use the item / item's second action (shotgun: aim, hold)", available = on },
            new Hotkey { keys = "R", action = "Reload", available = on },
            new Hotkey { keys = "E", action = "Pick up the item in front of you", available = on },
            new Hotkey { keys = "V", action = "First / third person", available = on },
            new Hotkey { keys = "T (HOLD)", action = "Pose wheel: flick the mouse, release (tap = stop)", available = on },
            new Hotkey { keys = "M / P", action = "Suit camera mount / show the suit camera", available = on },
        };
    }

    // ---------------------------------------------------------------- --actor-shots <dir>

    System.Collections.IEnumerator Wait(float seconds) { for (float t = 0; t < seconds; t += Time.deltaTime) yield return null; }

    System.Collections.IEnumerator ActorShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[ActorShots] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        var prints = a.GetComponent<Footprints>();
        if (prints != null) prints.logPrints = true;
        yield return Wait(1f);
        Debug.Log($"[ActorShots] astronaut at {a.transform.position:F2}, grounded {a.Grounded}");
        a.logArms = true; yield return null; a.logArms = false;
        yield return Grab(dir, "fp_idle_device");

        // first person: walk, device, sign
        Vector3 p0 = a.transform.position;
        a.scriptMove = new Vector2(0, 1);
        yield return Wait(1.5f);
        yield return Grab(dir, "fp_walk");
        yield return Wait(1.5f);
        a.scriptMove = Vector2.zero;
        Debug.Log($"[ActorShots] walked {Vector3.Distance(p0, a.transform.position):0.00} m (3 s at {a.walkSpeed} m/s, plus screenshot frames)");
        a.Hotbar.Select(1);
        yield return Wait(0.6f);
        a.Hotbar.Current.Primary();   // raise the sign
        yield return Wait(0.6f);
        yield return Grab(dir, "fp_sign_raised");

        // third person from the front and side
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        a.scriptPitch = 5; a.thirdPersonOrbit = 160; a.thirdPersonDistance = 3.2f;
        yield return Wait(0.3f);
        a.logArms = true; yield return null; a.logArms = false;
        if (a.Hotbar.Current is SignItem si) Debug.Log("[ActorShots] sign: " + si.Debug);
        yield return Grab(dir, "tp_front_sign_raised");
        a.Hotbar.Current.Primary();   // lower
        yield return Wait(0.6f);
        yield return Grab(dir, "tp_front_sign_lowered");
        a.Hotbar.Select(0);
        yield return Wait(0.6f);
        yield return Grab(dir, "tp_front_device");
        a.thirdPersonOrbit = 90;
        a.scriptMove = new Vector2(0, 1);
        yield return Wait(1.2f);
        yield return Grab(dir, "tp_side_walk");
        a.scriptRun = true;
        yield return Wait(1.2f);
        yield return Grab(dir, "tp_side_run");
        a.scriptRun = false; a.scriptMove = new Vector2(1, 0);
        a.thirdPersonOrbit = 160;
        yield return Wait(1f);
        yield return Grab(dir, "tp_front_strafe");
        a.scriptMove = Vector2.zero; a.scriptCrouch = true;
        a.thirdPersonOrbit = 90;
        yield return Wait(0.8f);
        yield return Grab(dir, "tp_side_crouch");
        a.scriptMove = new Vector2(0, 1);
        yield return Wait(0.8f);
        yield return Grab(dir, "tp_side_crouch_walk");
        a.scriptMove = Vector2.zero; a.scriptCrouch = false;
        yield return Wait(0.6f);
        a.scriptJump = true;
        yield return Wait(0.25f);
        yield return Grab(dir, "tp_side_jump");
        yield return Wait(1f);

        // empty hands, then the rover arm pose (front, side, first person), and the wheel
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        a.thirdPersonOrbit = 160; a.thirdPersonDistance = 3.2f; a.scriptPitch = 5;
        a.Hotbar.Select(a.Hotbar.items.Count);   // the first empty slot
        yield return Wait(0.6f);
        yield return Grab(dir, "tp_front_empty_hands");
        a.Pose = ActorPose.All.Find(p => p is RoverArmPose);
        yield return Wait(0.8f);
        a.logArms = true; yield return null; a.logArms = false;
        {
            var r = new ActorItem.HandTarget(); var l = new ActorItem.HandTarget();
            a.Pose.Targets(a, ref r, ref l);
            Debug.Log($"[ActorShots] pose targets: right {r.position:F2} left {l.position:F2}, root {a.transform.position:F2}");
        }
        yield return Grab(dir, "tp_front_pose");
        a.thirdPersonOrbit = 90;
        yield return Wait(0.2f);
        yield return Grab(dir, "tp_side_pose");
        a.thirdPersonOrbit = 110; a.thirdPersonDistance = 1.5f; a.scriptPitch = 12;
        yield return Wait(0.2f);
        yield return Grab(dir, "tp_side_close_pose");
        a.thirdPersonOrbit = 200; a.thirdPersonDistance = 2f; a.scriptPitch = 5;
        yield return Wait(0.2f);
        yield return Grab(dir, "tp_close_pose");
        a.SetView(AstronautController.ViewMode.FirstPerson); a.scriptPitch = 45;
        yield return Wait(0.3f);
        yield return Grab(dir, "fp_pose");
        wheelOpen = true; wheelSel = -1; wheelVec = Vector2.zero;
        yield return Wait(0.05f);
        yield return Grab(dir, "pose_wheel_opening");
        wheelSel = 1; wheelVec = new Vector2(0.6f, 0.6f);
        yield return Wait(0.4f);
        yield return Grab(dir, "pose_wheel");
        wheelOpen = false; wheelPicked = 1;
        yield return Wait(0.06f);
        yield return Grab(dir, "pose_wheel_closing");
        wheelSel = wheelPicked = -1;
        // every gesture from the front, held
        a.SetView(AstronautController.ViewMode.ThirdPerson); a.thirdPersonOrbit = 165; a.thirdPersonDistance = 3f; a.scriptPitch = 5;
        foreach (var p in ActorPose.All)
        {
            a.Pose = null; yield return Wait(0.5f);
            a.Pose = p; yield return Wait(1.25f);
            yield return Grab(dir, "pose_" + p.Name.ToLowerInvariant().Replace(' ', '_'));
        }
        a.Pose = null; a.Hotbar.Select(0);
        a.thirdPersonOrbit = 160; a.thirdPersonDistance = 3.2f; a.scriptPitch = 5;
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        yield return Wait(0.5f);

        // footprints: on sand (nearest sand cell to the astronaut), walk 4 m and look back
        var soil = SoilWorld.Instance;
        Vector3 sand = a.transform.position; bool found = false;
        if (soil != null && soil.Active)
            for (float rad = 0; rad < 400 && !found; rad += 2)
                for (int k = 0; k < 24 && !found; k++)
                {
                    float ang = k * Mathf.PI / 12;
                    Vector3 q = a.transform.position + new Vector3(Mathf.Cos(ang), 0, Mathf.Sin(ang)) * rad;
                    // 5 m of sand ahead (the astronaut's heading)
                    bool all = true;
                    for (float s = 0; s <= 5f && all; s += 0.5f)
                    {
                        Vector3 r = q + a.transform.forward * s;
                        var spec = soil.FindBase(r.x, r.z)?.SpecAt(r.x, r.z);
                        all = spec != null && spec.name.Contains("Sand");
                    }
                    if (all) { sand = q; found = true; }
                }
        if (found && Physics.Raycast(sand + Vector3.up * 50, Vector3.down, out var hit, 100f)) sand.y = hit.point.y + 0.05f;
        Debug.Log($"[ActorShots] sand {(found ? "at " + sand.ToString("F1") : "not found")}");
        a.Teleport(sand, a.Yaw);
        yield return Wait(0.5f);
        int before = prints != null ? prints.PrintCount : 0;
        a.scriptMove = new Vector2(0, 1);
        yield return Wait(3f);
        a.scriptMove = Vector2.zero;
        a.scriptJump = true;   // a landing print
        yield return Wait(1.2f);
        Debug.Log($"[ActorShots] on sand: {(prints != null ? prints.PrintCount - before : 0)} prints, last depth {(prints != null ? prints.LastDepth * 1000 : 0):0.0} mm");
        a.thirdPersonOrbit = 180; a.thirdPersonDistance = 2.2f; a.scriptPitch = 55;
        yield return Wait(0.5f);
        yield return Grab(dir, "tp_footprints");
        a.SetView(AstronautController.ViewMode.FirstPerson);
        a.scriptYawRate = 180f / 0.5f;
        yield return Wait(0.5f);
        a.scriptYawRate = 0; a.scriptPitch = 55;
        yield return Wait(0.3f);
        yield return Grab(dir, "fp_footprints");

        // suit camera, each mount (the picture-in-picture shows exactly what is published)
        a.scriptPitch = 5; a.showSuitCamera = true;
        foreach (AstronautController.SuitCameraMount m in System.Enum.GetValues(typeof(AstronautController.SuitCameraMount)))
        {
            a.SetSuitCameraMount(m);
            yield return Wait(0.3f);
            yield return Grab(dir, "suitcam_" + m.ToString().ToLowerInvariant());
        }
        a.showSuitCamera = false;

        // every outfit of the part library, from the front (the default look last)
        var look = a.GetComponent<CharacterLook>();
        if (look != null && look.library != null)
        {
            a.SetView(AstronautController.ViewMode.ThirdPerson);
            a.thirdPersonOrbit = 160; a.thirdPersonDistance = 3f; a.scriptPitch = 5;
            string bt = look.bodyType, h = look.head, b = look.body, l = look.legs, f = look.feet;
            foreach (var type in look.library.BodyTypes())
                foreach (var outfit in look.library.Outfits(CharacterParts.Slot.Body, type))
                {
                    look.bodyType = type;
                    look.head = look.body = look.legs = look.feet = outfit;
                    look.Apply();
                    yield return Wait(0.2f);
                    yield return Grab(dir, $"look_{type.ToLowerInvariant()}_{outfit.ToLowerInvariant()}");
                }
            look.bodyType = bt; look.head = h; look.body = b; look.legs = l; look.feet = f;
            look.Apply();
            yield return Wait(0.2f);
            yield return Grab(dir, "look_default");
        }
        a.thirdPersonOrbit = 0; a.thirdPersonDistance = 2.6f;
        a.scripted = false;
        CycleControl();   // back to the rover
        yield return Wait(1f);
        yield return Grab(dir, "back_to_rover");
        Debug.Log($"[ActorShots] shots saved to {dir}");
        Application.Quit(0);
    }
}
