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
                       "The others join and see the same world (phase 1: watching; astronauts of your own come next). " +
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
            string other = f.Protocol != NetProtocol.Version ? "  <color=#ff6050>OTHER VERSION</color>" : "";
            if (GUILayout.Button($"<b>{f.Host}</b>  ·  {world}  ·  {f.Players} IN  ·  {f.Address}:{f.Port}{other}", sWorldOffNet(), GUILayout.Height(32)))
                s.Join($"{f.Address}:{f.Port}");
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
            Hint($"Others join {string.Join(" or ", NetSession.LocalAddresses())} (port {s.Port}), or pick you from their list. " +
                 (OnTitle ? "START loads a world for everyone." : "Changing world or rover here changes it for everyone."));
        else Hint($"Host {s.HostName} at {s.HostAddress}, round trip {s.RoundTripMs} ms. Watching: V follows the rover, " +
                  "RMB + WASD flies. Driving and astronauts of your own come in phase 2.");
        Section("PLAYERS");
        foreach (var (name, isHost, rtt) in s.Players)
            GUILayout.Label($"{(isHost ? "★" : "·")}  {name}" + (isHost ? "  <color=#7a9499>(host)</color>" : rtt >= 0 ? $"  <color=#7a9499>{rtt} ms</color>" : ""), sLabel);
        if (s.Players.Count == 0) Hint(host ? "Nobody has joined yet." : "...");
        if (full)
        {
            Section("LINK");
            GUILayout.Label($"UP {netUp:0.0} KB/s   DOWN {netDown:0.0} KB/s   ASTRONAUTS {s.ActorCount}" +
                            (host ? $"   ROVER LINKS {s.RoverHost.LinkCount}" : $"   ROVER LINKS {s.RoverPuppet.LinkCount - s.RoverPuppet.Missing}/{s.RoverPuppet.LinkCount}"), sLabel);
        }
        GUILayout.Space(8);
        GUILayout.BeginHorizontal();
        if (GUILayout.Button(host ? "STOP HOSTING" : "LEAVE", sSegOff, GUILayout.Width(180), GUILayout.Height(30))) s.Leave(true);
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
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
