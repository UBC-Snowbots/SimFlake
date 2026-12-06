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

    /// <summary>A short message at the top of the screen (anyone joined / left, disconnects). No-op without a menu (batchmode).</summary>
    public static void NetToast(string msg) { if (Instance != null) Instance.Toast(msg); }

    /// <summary>Load the host's world (client): like the world list, starting behind the rover.</summary>
    public void NetLoadWorld(string scene)
    {
        SimFlake.Ros.RosConnection.ResetForSceneChange();
        SetOpen(false);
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
            var old = GUI.color; GUI.color = new Color(1, 1, 1, a);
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
        if (GUILayout.Button(OnTitle ? "HOST (START A WORLD AFTER)" : "HOST THIS WORLD", sSegOff, GUILayout.Height(28)))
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
            string other = !otherVersion ? "" : f.DownloadUrl != null ? "  <color=#ff6050>OTHER VERSION: CLICK FOR THE HOST'S</color>" : "  <color=#ff6050>OTHER VERSION</color>";
            // one row per host: it may answer on the LAN, ZeroTier and IPv6 at once; we join by the best of those
            string via = f.Kind != null ? $"  <color=#7a9499>({f.Kind}{(f.Via.Count > 1 ? $", +{f.Via.Count - 1} more" : "")})</color>" : "";
            if (GUILayout.Button($"<b>{f.Host}</b>  ·  {world}  ·  {f.Players} IN  ·  {f.Address}:{f.Port}{via}{other}", sWorldOffNet(), GUILayout.Height(32)))
            {
                if (otherVersion && f.DownloadUrl != null) { Application.OpenURL(f.DownloadUrl); Toast("OPENING THE HOST'S DOWNLOAD PAGE"); }
                else s.Join($"{f.Address}:{f.Port}");
            }
        }
        GUILayout.BeginHorizontal();
        GUILayout.Label("ADDRESS", sLabel, GUILayout.Width(full ? 190 : 120));
        netAddress = GUILayout.TextField(netAddress, 64, sNetField, GUILayout.Width(full ? 220 : 170), GUILayout.Height(28));
        GUILayout.Space(full ? 10 : 6);
        if (GUILayout.Button("JOIN", sSegOff, GUILayout.Width(full ? 90 : 70), GUILayout.Height(28)) && netAddress.Trim() != "") s.Join(netAddress.Trim());
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
        if (full) Hint("A host name or IP, optionally with :port (default " + NetProtocol.DefaultPort + "). ZeroTier hosts may not show up in the list: type their ZeroTier IP.");
        if (!string.IsNullOrEmpty(NetSession.LastError)) GUILayout.Label("<color=#ff6050>" + NetSession.LastError + "</color>", sDim);
        if (NetSession.LastDownloadUrl != null && GUILayout.Button("OPEN THE HOST'S DOWNLOAD PAGE", sSegOff, GUILayout.Width(300), GUILayout.Height(28)))
            Application.OpenURL(NetSession.LastDownloadUrl);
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
            Row("SERVE DOWNLOADS", full ? 190 : 150);
            bool serve = Seg(NetSession.ServeDownloads ? 1 : 0, new[] { "NO", "YES" }) == 1;
            if (serve != NetSession.ServeDownloads) s.SetServeDownloads(serve);
            EndRow();
            var dl = s.Downloads;
            if (dl != null && full)
                Hint($"Newcomers without SimFlake open http://{FirstAddress()}:{dl.Port}/ in a browser and download this version " +
                     $"({dl.OwnState}; {dl.Served} downloads so far). Zips put in a 'downloads' folder next to the player are offered too.");
            else if (serve && dl == null && full) Hint($"Couldn't serve downloads on TCP port {s.Port} (in use?).");
        }
        else Hint($"Host {s.HostName} at {s.HostAddress}, round trip {s.RoundTripMs} ms. You are an astronaut: Tab switches to " +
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
                GUILayout.Label($"·  {name}" + (rtt >= 0 ? $"  <color=#7a9499>{rtt} ms</color>" : ""), sLabel, GUILayout.Width(full ? 320 : 220));
                if (GUILayout.Button("KICK", sSegOff, GUILayout.Width(70), GUILayout.Height(24))) s.Kick(id);
                GUILayout.FlexibleSpace();
                GUILayout.EndHorizontal();
            }
            if (n == 0) Hint("Nobody has joined yet.");
        }
        else
        {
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
        if (GUILayout.Button(host ? "STOP HOSTING" : "LEAVE", sSegOff, GUILayout.Width(180), GUILayout.Height(30))) s.Leave(true);
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
    }

    static string FirstAddress()
    {
        var a = NetSession.LocalAddresses();
        if (a.Count == 0) return "this-computer";
        string x = a[0]; int sp = x.IndexOf(' ');
        return sp > 0 ? x.Substring(0, sp) : x;
    }

    // ---------------------------------------------------------------- chat

    bool chatOpen; int chatOpenedFrame; bool chatFocus;
    string chatText = "", chatPanelText = "";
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

    /// <summary>In a world with a session: Enter opens the chat line, Enter sends it, Esc closes it. True when the key was the chat's.</summary>
    bool NetChatKeys()
    {
        bool enter = Input.GetKeyDown(KeyCode.Return) || Input.GetKeyDown(KeyCode.KeypadEnter);
        if (!chatOpen)
        {
            if (!enter || open || NetSession.CurrentRole == NetSession.Role.Off) return false;
            chatOpen = true; chatFocus = true; chatText = ""; chatOpenedFrame = Time.frameCount;
            Cursor.lockState = CursorLockMode.None;
            return true;
        }
        if (NetSession.CurrentRole == NetSession.Role.Off) { CloseChat(); return false; }
        if (Input.GetKeyDown(menuKey)) { CloseChat(); return true; }
        if (enter && Time.frameCount != chatOpenedFrame) { NetSession.Instance.Say(chatText); CloseChat(); return true; }
        return false;
    }

    void CloseChat()
    {
        chatOpen = false; chatText = "";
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
            if (chatFocus) { GUI.FocusControl("netchat"); chatFocus = false; }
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
            var old = GUI.color; GUI.color = new Color(1, 1, 1, a);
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
        bool send = Event.current.type == EventType.KeyDown && (Event.current.keyCode == KeyCode.Return || Event.current.keyCode == KeyCode.KeypadEnter)
                    && GUI.GetNameOfFocusedControl() == "netchatpanel";
        GUI.SetNextControlName("netchatpanel");
        chatPanelText = GUILayout.TextField(chatPanelText, NetProtocol.ChatMax, sNetField, GUILayout.Width(OnTitle ? 300 : 420), GUILayout.Height(28));
        GUILayout.Space(6);
        if (GUILayout.Button("SEND", sSegOff, GUILayout.Width(80), GUILayout.Height(28))) send = true;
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
