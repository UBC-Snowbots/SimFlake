using System;
using System.Collections.Generic;
using SimFlake.Net;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// SimMenu's multiplayer UI (see <c>claude/multiplayer.md</c>): the NETWORK tab of the Esc menu and the MULTIPLAYER section
/// of the title page (host, LAN host list, join by address, players, ping, bandwidth), plus the hooks NetSession uses.
/// On a client the host-only tabs (SOIL, ROVER AND WORLD, ROS) say so instead: the host runs the world.
/// </summary>
public partial class SimMenu
{
    const int NetworkTab = 7;

    string netAddress = "";
    string netPort = NetProtocol.DefaultPort.ToString();
    GUIStyle sNetField;
    float netRateT; long netSent0, netRecv0; float netUp, netDown;

    /// <summary>--net-menu-shot dir (windowed): 12 s after the first link is up (host: a client joined; client: connected),
    /// a picture of the NETWORK tab with its link line (menu_network_host.png / menu_network_client.png).</summary>
    System.Collections.IEnumerator NetMenuShot(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        float t0 = Time.unscaledTime;
        bool Up() { var s = NetSession.Instance; return s != null && (NetSession.IsHost ? s.ClientCount > 0 : s.HostLink != null && s.ClientReady); }
        while (!Up() && Time.unscaledTime - t0 < 180f) yield return null;
        for (float t = 0; t < 12f; t += Time.unscaledDeltaTime) yield return null;
        SetOpen(true); tab = NetworkTab;
        for (int i = 0; i < 10; i++) yield return null;
        yield return Grab(dir, NetSession.IsHost ? "menu_network_host" : "menu_network_client");
        SetOpen(false);
        Debug.Log("[SimMenu] network tab picture taken");
    }

    /// <summary>A short message at the top of the screen (anyone joined / left, disconnects). No-op without a menu (batchmode).</summary>
    public static void NetToast(string msg) { if (Instance != null) Instance.Toast(msg); }

    /// <summary>Load the host's world (client): like the world list, starting behind the rover.</summary>
    public void NetLoadWorld(string scene)
    {
        SimFlake.Ros.RosConnection.ResetForSceneChange();
        SetOpen(false);
        veil = 1;                                    // the new world fades in
        Toast("LOADING " + scene.ToUpperInvariant());
        followAfterLoad = true;
        SceneManager.LoadScene(scene);
    }

    /// <summary>The view with the menu's overlay (name tags) into dir/name.png (net test; works in batchmode).</summary>
    public System.Collections.IEnumerator NetScreenShot(string dir, string name) => Grab(dir, name);

    /// <summary>Net test (windowed): pictures of the chat line open over the world (net_chat) and of Esc > NETWORK (net_menu).</summary>
    public System.Collections.IEnumerator NetLobbyShots(string dir)
    {
        chatOpen = true; chatFocus = true; chatText = "typing a reply..."; chatOpenedFrame = Time.frameCount;
        yield return null; yield return null;
        yield return Grab(dir, "net_chat");
        CloseChat();
        advanced = false; tab = NetworkTab; SetOpen(true);
        yield return null; yield return null;
        yield return Grab(dir, "net_menu");
        SetOpen(false);
    }

    /// <summary>Take control of the client's own astronaut (next frame, like Tab).</summary>
    public void NetControl(Actor a) { pendingControl = a; }

    /// <summary>Our astronaut died (multiplayer client): follow the rover; V / C / free camera as usual.</summary>
    public void NetSpectate() { pendingControl = null; ReleaseToRover(); }

    // ---------------------------------------------------------------- being hit (health is hidden: a red flash, stronger for more)

    static float hurtAt = -10, hurtStrength;
    /// <summary>The controlled astronaut was hit for <paramref name="damage"/> points.</summary>
    public static void HurtFlash(float damage)
    {
        hurtAt = Time.unscaledTime;
        hurtStrength = Mathf.Clamp01(0.25f + damage / 60f);
    }
    static bool HurtShowing => Time.unscaledTime - hurtAt < 0.7f;
    void OnLocalHurt(ActorHealth h, float dmg) { if (Actor.Current != null && h != null && h.gameObject == Actor.Current.gameObject) HurtFlash(dmg); }

    void DrawHurt()
    {
        float a = hurtStrength * (1f - (Time.unscaledTime - hurtAt) / 0.7f);
        if (a <= 0) return;
        Fill(new Rect(0, 0, viewW, viewH), new Color(0.6f, 0.02f, 0.01f, 0.45f * a));
    }

    // ---------------------------------------------------------------- name tags

    GUIStyle sNetTag;
    bool NetTagsWanted => !OnTitle && NetSession.CurrentRole != NetSession.Role.Off && !shotsHideHud;

    /// <summary>Other players' names over their astronauts (screen overlay: the rover's sensor cameras never see it).</summary>
    void DrawNameTags()
    {
        var s = NetSession.Instance;
        var cam = following && followCam != null ? followCam : ViewCamera();
        if (s == null || cam == null) return;
        if (sNetTag == null) { sNetTag = new GUIStyle(sLabel) { alignment = TextAnchor.MiddleCenter, fontSize = 14, wordWrap = false }; sNetTag.normal.textColor = Color.white; }
        foreach (var p in s.ShownAstronauts)
        {
            if (p.Go == null || string.IsNullOrEmpty(p.Name)) continue;
            Vector3 at = p.Go.transform.position + Vector3.up * 2.1f;
            Vector3 sp = cam.WorldToScreenPoint(at);
            float dist = Vector3.Distance(cam.transform.position, at);
            if (sp.z < 0.3f || dist > 80f) continue;
            var c = new GUIContent(p.Name);
            var size = sNetTag.CalcSize(c);
            var r = new Rect(sp.x / uiScale - size.x / 2 - 6, (Screen.height - sp.y) / uiScale - size.y / 2, size.x + 12, size.y + 2);
            float a = Mathf.Clamp01(1.5f - dist / 50f);
            Fill(r, new Color(0.02f, 0.07f, 0.10f, 0.6f * a));
            var old = GUI.color; GUI.color = new Color(1, 1, 1, a * old.a);
            GUI.Label(r, c, sNetTag);
            GUI.color = old;
        }
    }

    /// <summary>On a client, the tabs that change the world are the host's: true (and a note drawn) when this one is.</summary>
    bool NetHostOnly()
    {
        if (!NetSession.IsClient) return false;
        Section("HOST ONLY");
        Hint("You are a network client: the host runs this world (rover, soil, physics, ROS), so these settings are the host's. " +
             "CAMERA, AUDIO and CHARACTER are yours. Esc > NETWORK to leave.");
        return true;
    }

    void NetStyles()
    {
        if (sNetField != null) return;
        sNetField = new GUIStyle(sSegOff) { alignment = TextAnchor.MiddleLeft, clipping = TextClipping.Clip };
        sNetField.normal.textColor = sNetField.hover.textColor = sNetField.focused.textColor = Color.white;
        sNetField.focused.background = sSegOff.hover.background;
    }

    void NetRates()
    {
        var s = NetSession.Instance;
        if (s == null || Time.unscaledTime < netRateT) return;
        float dt = Time.unscaledTime - netRateT + 1f;
        netUp = (s.BytesSent - netSent0) / dt / 1024f; netDown = (s.BytesReceived - netRecv0) / dt / 1024f;
        netSent0 = s.BytesSent; netRecv0 = s.BytesReceived;
        netRateT = Time.unscaledTime + 1f;
    }

    // ---------------------------------------------------------------- Esc > NETWORK

    void DrawNetwork()
    {
        NetStyles();
        var role = NetSession.CurrentRole;
        Section("MULTIPLAYER");
        if (role == NetSession.Role.Off) { DrawNetOff(true); return; }
        DrawNetSession(true);
    }

    void DrawNetOff(bool full)
    {
        Row("YOUR NAME", full ? 190 : 120);
        NetSession.PlayerName = GUILayout.TextField(NetSession.PlayerName, 24, sNetField, GUILayout.Width(220), GUILayout.Height(28));
        EndRow();
        if (full) Hint("Everyone runs the same SimFlake build. One person hosts: their sim runs the world and the rover and talks to ROS. " +
                       "Everyone who joins gets an astronaut of their own (Tab: astronaut or follow the rover). " +
                       "Same network or switch, or a ZeroTier network (join by address).");

        Section("HOST");
        GUILayout.BeginHorizontal();
        if (full) { GUILayout.Label("UDP PORT", sLabel, GUILayout.Width(190)); netPort = GUILayout.TextField(netPort, 5, sNetField, GUILayout.Width(80), GUILayout.Height(28)); GUILayout.Space(10); }
        if (Btn(OnTitle ? "HOST (START A WORLD AFTER)" : "HOST THIS WORLD", sSegOff, GUILayout.Height(28)))
        {
            int p = int.TryParse(netPort, out int v) ? v : NetProtocol.DefaultPort;
            if (NetSession.Ensure().Host(p)) Toast("HOSTING ON PORT " + p);
        }
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();

        Section("JOIN");
        var s = NetSession.Ensure();
        s.Browse();
        if (s.Discovered.Count == 0) Hint(s.Browsing ? "Looking for hosts on your networks..." : "");
        foreach (var f in s.Discovered)
        {
            string world = string.IsNullOrEmpty(f.World) ? "ON THE TITLE" : f.World.ToUpperInvariant();
            bool otherVersion = f.Protocol != NetProtocol.Version;
            string other = !otherVersion ? "" : $"  <color=#ff6050>OTHER VERSION ({f.Version})</color>";
            // one row per host: it may answer on the LAN, ZeroTier and IPv6 at once; we join by the best of those
            string via = f.Kind != null ? $"  <color=#7a9499>({f.Kind}{(f.Via.Count > 1 ? $", +{f.Via.Count - 1} more" : "")})</color>" : "";
            if (Btn($"<b>{f.Host}</b>  ·  {world}  ·  {f.Players} IN  ·  {f.Address}:{f.Port}{via}{other}", sWorldOffNet(), GUILayout.Height(32)))
                s.Join($"{f.Address}:{f.Port}");
        }
        GUILayout.BeginHorizontal();
        GUILayout.Label("ADDRESS", sLabel, GUILayout.Width(full ? 190 : 120));
        netAddress = GUILayout.TextField(netAddress, 64, sNetField, GUILayout.Width(full ? 220 : 170), GUILayout.Height(28));
        GUILayout.Space(full ? 10 : 6);
        if (Btn("JOIN", sSegOff, GUILayout.Width(full ? 90 : 70), GUILayout.Height(28)) && netAddress.Trim() != "") s.Join(netAddress.Trim());
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
        if (full) Hint("A host name or IP, optionally with :port (default " + NetProtocol.DefaultPort + "). ZeroTier hosts may not show up in the list: type their ZeroTier IP.");
        if (!string.IsNullOrEmpty(NetSession.LastError)) GUILayout.Label("<color=#ff6050>" + NetSession.LastError + "</color>", sDim);
    }

    GUIStyle sNetWorld;
    GUIStyle sWorldOffNet()
    {
        if (sNetWorld == null) sNetWorld = new GUIStyle(sSegOff) { alignment = TextAnchor.MiddleLeft, richText = true, padding = new RectOffset(12, 10, 4, 4) };
        return sNetWorld;
    }

    void DrawNetSession(bool full)
    {
        var s = NetSession.Instance;
        NetRates();
        bool host = NetSession.IsHost;
        GUILayout.Label((host ? "<color=#5ddcf2>HOSTING</color>  " : "<color=#5ddcf2>JOINED</color>  ") + s.Status, sLabel);
        if (host)
        {
            Hint($"Others join {string.Join(" or ", NetSession.LocalAddresses())} (port {s.Port}), or pick you from their list. " +
                 (OnTitle ? "START loads a world for everyone." : "Changing world or rover here changes it for everyone."));
            Row("PLAYERS MAY DRIVE", full ? 190 : 150);
            bool mayDrive = Seg(NetSession.PlayersMayDrive ? 1 : 0, new[] { "NO", "YES" }) == 1;
            if (mayDrive != NetSession.PlayersMayDrive)
            {
                NetSession.PlayersMayDrive = mayDrive;
                s.Notice(mayDrive ? "the host lets players drive the rover (arrow keys)" : "only the host drives the rover now");
            }
            EndRow();
            if (full) Hint("Off: players who join only control their own astronaut. On: their arrow keys drive the rover too (as yours do).");
        }
        else Hint($"Host {s.HostName} at {s.HostAddress}. You are an astronaut: Tab switches to " +
                  "following the rover and back. " + (s.HostLetsDrive ? "The host lets players drive: arrow keys." : "Only the host drives the rover.") +
                  " Props, the hammer and the soil are shared: the host runs them, you press, turn and pick up through it.");
        Section("PLAYERS");
        if (host)
        {
            GUILayout.Label($"★  {NetSession.PlayerName}  <color=#7a9499>(you, host)</color>", sLabel);
            int n = 0;
            foreach (var (id, name, rtt) in s.Clients)
            {
                n++;
                GUILayout.BeginHorizontal();
                var link = s.LinkOf(id);
                GUILayout.Label($"·  {name}" + (link == null && rtt >= 0 ? $"  <color=#7a9499>{rtt} ms</color>" : ""), sLabel, GUILayout.Width(full ? 220 : 160));
                if (Btn("KICK", sSegOff, GUILayout.Width(70), GUILayout.Height(24))) s.Kick(id);
                GUILayout.Label("  " + NetSession.LinkText(link), sLabel);
                GUILayout.FlexibleSpace();
                GUILayout.EndHorizontal();
            }
            if (n == 0) Hint("Nobody has joined yet.");
        }
        else
        {
            if (s.HostLink != null) GUILayout.Label("LINK TO HOST  " + NetSession.LinkText(s.HostLink), sLabel);
            foreach (var (name, isHost, rtt) in s.Players)
                GUILayout.Label($"{(isHost ? "★" : "·")}  {name}" + (isHost ? "  <color=#7a9499>(host)</color>" : rtt >= 0 ? $"  <color=#7a9499>{rtt} ms</color>" : ""), sLabel);
            if (s.Players.Count == 0) Hint("...");
        }
        DrawChatPanel(full ? 8 : 5);
        if (full)
        {
            Section("LINK");
            GUILayout.Label($"UP {netUp:0.0} KB/s   DOWN {netDown:0.0} KB/s   ASTRONAUTS {s.ActorCount}" +
                            (host ? $"   ROVER LINKS {s.RoverHost.LinkCount}" : $"   ROVER LINKS {s.RoverPuppet.LinkCount - s.RoverPuppet.Missing}/{s.RoverPuppet.LinkCount}"), sLabel);
            GUILayout.Label($"PROP BODIES {s.BodiesTracked}   SOUNDS {s.SoundsShared}   DEBRIS {s.DebrisShown}" + (host ? $"   SOIL TILES SENT {s.SoilTilesSent}" : ""), sLabel);
        }
        GUILayout.Space(8);
        GUILayout.BeginHorizontal();
        if (Btn(host ? "STOP HOSTING" : "LEAVE", sSegOff, GUILayout.Width(180), GUILayout.Height(30))) s.Leave(true);
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
    }

    // ---------------------------------------------------------------- chat

    bool chatOpen; int chatOpenedFrame; bool chatFocus;
    string chatText = "", chatPanelText = "";
    bool chatPanelFocused;
    GUIStyle sChat;
    const float ChatShowSeconds = 12f;

    bool NetChatWanted
    {
        get
        {
            var s = NetSession.Instance;
            if (s == null || NetSession.CurrentRole == NetSession.Role.Off || shotsHideHud) return false;
            if (chatOpen) return true;
            return s.Chat.Count > 0 && Time.unscaledTime - s.Chat[s.Chat.Count - 1].Time < ChatShowSeconds;
        }
    }

    /// <summary>Update: true while the chat line is open or was closed a moment ago (its keys aren't the game's: Esc that
    /// closed it must not open the menu).</summary>
    bool NetChatKeys()
    {
        if (chatOpen && NetSession.CurrentRole == NetSession.Role.Off) CloseChat();
        return chatOpen || Time.unscaledTime - chatClosedAt < 0.25f;
    }
    float chatClosedAt = -10;

    /// <summary>OnGUI, in a world with a session: Enter opens the chat line, Enter sends it, Esc closes it. All three as IMGUI
    /// key events: on the Linux player Unity's Input doesn't see keys while a text field has the keyboard, and the Enter that
    /// opened the line arrives as an event a frame later (it closed the line again when opening went by Input, 2026-12-05).</summary>
    void NetChatEvents()
    {
        if (!KeyEvent(out bool enter)) return;
        // one key press can come as two events (key, then its character): the second must not close what the first opened
        if (chatOpen && Time.frameCount == chatOpenedFrame) { Event.current.Use(); return; }
        if (!chatOpen)
        {
            if (!enter || open || NetSession.CurrentRole == NetSession.Role.Off || Time.unscaledTime - chatClosedAt < 0.25f) return;
            Event.current.Use();
            chatOpen = true; chatFocus = true; chatText = ""; chatOpenedFrame = Time.frameCount;
            Cursor.lockState = CursorLockMode.None;
            return;
        }
        Event.current.Use();
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "--debug-keys") >= 0) Debug.Log($"[SimMenu] chat line {(enter ? "sent" : "cancelled")}: '{chatText}'");
        if (enter) NetSession.Instance.Say(chatText);
        CloseChat();
    }

    /// <summary>Enter or Esc as a key event of the IMGUI pass now (the text field has the keyboard): true for Enter / Esc.</summary>
    static bool KeyEvent(out bool enter)
    {
        var e = Event.current;
        enter = false;
        if (e == null || e.type != EventType.KeyDown) return false;
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "--debug-keys") >= 0) Debug.Log($"[SimMenu] key event {e.keyCode} char {(int)e.character}");
        enter = e.keyCode == KeyCode.Return || e.keyCode == KeyCode.KeypadEnter || e.character == '\n' || e.character == '\r';
        return enter || e.keyCode == KeyCode.Escape || e.character == (char)27;
    }

    void CloseChat()
    {
        chatOpen = false; chatText = ""; chatClosedAt = Time.unscaledTime;
        GUIUtility.keyboardControl = 0;
        if (Actor.Current != null) { Cursor.lockState = CursorLockMode.Locked; Cursor.visible = false; }
    }

    static string ChatSafe(string t) => (t ?? "").Replace("<", "<\u200B");     // no rich text from other players

    string ChatLine(NetSession.ChatEntry e) =>
        e.Notice ? $"<color=#7a9499>* {ChatSafe(e.Text)}</color>" : $"<color=#5ddcf2><b>{ChatSafe(e.Name)}</b></color>  {ChatSafe(e.Text)}";

    void ChatStyles()
    {
        NetStyles();
        if (sChat == null) { sChat = new GUIStyle(sLabel) { richText = true, wordWrap = true, fontSize = 14 }; sChat.normal.textColor = Color.white; }
    }

    /// <summary>Bottom left of a world: recent lines (fading), all of the last few and the line being typed while open.</summary>
    void DrawChatOverlay()
    {
        var s = NetSession.Instance;
        if (s == null) return;
        ChatStyles();
        const float w = 520f;
        float x = 16, y = viewH - 60;
        if (chatOpen)
        {
            var field = new Rect(x, y, w, 28);
            Fill(new Rect(x - 6, y - 4, w + 12, 36), new Color(0.02f, 0.07f, 0.10f, 0.85f));
            GUI.SetNextControlName("netchat");
            chatText = GUI.TextField(field, chatText, NetProtocol.ChatMax, sNetField);
            // ask until it has it: a request made in the pass of the key event that opened the line doesn't always stick
            if (chatFocus) { GUI.FocusControl("netchat"); if (Event.current.type == EventType.Repaint && GUI.GetNameOfFocusedControl() == "netchat") chatFocus = false; }
            y -= 8;
        }
        int shown = 0;
        for (int i = s.Chat.Count - 1; i >= 0 && shown < (chatOpen ? 10 : 6); i--)
        {
            var e = s.Chat[i];
            float age = Time.unscaledTime - e.Time;
            if (!chatOpen && age > ChatShowSeconds) break;
            float a = chatOpen ? 1f : Mathf.Clamp01((ChatShowSeconds - age) / 2f);
            var c = new GUIContent(ChatLine(e));
            float h = sChat.CalcHeight(c, w);
            y -= h + 2;
            Fill(new Rect(x - 6, y - 1, w + 12, h + 2), new Color(0.02f, 0.07f, 0.10f, 0.6f * a));
            var old = GUI.color; GUI.color = new Color(1, 1, 1, a * old.a);
            GUI.Label(new Rect(x, y, w, h), c, sChat);
            GUI.color = old;
            shown++;
        }
        if (chatOpen && shown == 0) { y -= 22; GUI.Label(new Rect(x, y, w, 20), "<color=#7a9499>Say something to everyone (Enter sends, Esc cancels)</color>", sChat); }
    }

    /// <summary>The NETWORK tab's / title page's chat: the last lines and a line to send (the lobby, before a world starts).</summary>
    void DrawChatPanel(int lines)
    {
        var s = NetSession.Instance;
        ChatStyles();
        Section("CHAT");
        int from = Mathf.Max(0, s.Chat.Count - lines);
        for (int i = from; i < s.Chat.Count; i++) GUILayout.Label(ChatLine(s.Chat[i]), sChat);
        if (s.Chat.Count == 0) Hint(OnTitle ? "Nothing yet. Type below; in a world, Enter opens the chat line." : "Nothing yet. Outside this menu, Enter opens the chat line.");
        GUILayout.BeginHorizontal();
        // focus as found after the field in the previous IMGUI pass (a name is only known once its control is drawn)
        bool send = chatPanelFocused && KeyEvent(out bool enter) && enter;
        GUI.SetNextControlName("netchatpanel");
        chatPanelText = GUILayout.TextField(chatPanelText, NetProtocol.ChatMax, sNetField, GUILayout.Width(OnTitle ? 300 : 420), GUILayout.Height(28));
        chatPanelFocused = GUI.GetNameOfFocusedControl() == "netchatpanel";
        GUILayout.Space(6);
        if (Btn("SEND", sSegOff, GUILayout.Width(80), GUILayout.Height(28))) send = true;
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
        if (send && chatPanelText.Trim() != "") { s.Say(chatPanelText); chatPanelText = ""; if (Event.current.type == EventType.KeyDown) Event.current.Use(); }
    }

    // ---------------------------------------------------------------- title page section

    void DrawTitleNetwork()
    {
        NetStyles();
        Section("MULTIPLAYER");
        if (NetSession.CurrentRole == NetSession.Role.Off) DrawNetOff(false);
        else DrawNetSession(false);
    }
}
