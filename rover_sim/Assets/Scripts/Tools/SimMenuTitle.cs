using System.Collections;
using System.Collections.Generic;
using System.Text.RegularExpressions;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// SimMenu's title page, shown while the title scene (<see cref="TitleScreen"/>) is loaded: pick a world and a rover
/// (default: the 2026 chassis, shown waiting in the truck bed), START. Same look as the Esc menu. While it is up the
/// Esc menu, keyboard drive and camera keys are off.
/// Pictures: <c>&lt;player&gt; -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --title-shots &lt;dir&gt;</c> (windowed).
/// </summary>
public partial class SimMenu
{
    static bool OnTitle => TitleScreen.Instance != null && TitleScreen.Instance.isActiveAndEnabled;

    int titleWorld = -1;
    Vector2 titleScroll;
    GUIStyle sBig, sStart, sWorldOn, sWorldOff;

    static string Pretty(string scene) => scene == "UrcAutonomySite" ? "URC SITE (MDRS)"     // holds several tasks now (TaskSite)
                                          : Regex.Replace(scene, "(?<=[a-z])(?=[A-Z])", " ").ToUpperInvariant();

    /// <summary>The title's TASK row (worlds with several tasks, <see cref="TaskSite"/>): index into the chosen world's tasks, kept
    /// for the session. -1 = take <see cref="TaskSite.Pending"/> (--task, the last world started).</summary>
    static int titleTask = -1;

    // worlds = every scene in the build except the title itself
    List<int> TitleWorlds()
    {
        var list = new List<int>();
        int here = SceneManager.GetActiveScene().buildIndex;
        for (int i = 0; i < SceneManager.sceneCountInBuildSettings; i++) if (i != here) list.Add(i);
        if (titleWorld < 0 || !list.Contains(titleWorld))
        {
            titleWorld = list.Count > 0 ? list[0] : -1;
            foreach (int i in list) if (SceneName(i) == "UrcAutonomySite") titleWorld = i;     // the real place first
        }
        return list;
    }

    static string RoverBlurb(string label)
    {
        if (label.Contains("2026")) return "The 2026 big rover: rocker-bogie, 6 maxon drives, camera on a 1 m mast. Masses are estimates.";
        if (label.Contains("2024")) return "chassis_2024: the 2024 rover, 35 kg (+15 kg arm), maxon drives, lidar, GPS, cameras.";
        if (label.ToUpperInvariant().Contains("MINI")) return "The mini rover: 7.7 kg, brushed gearmotors, Scanse lidar.";
        return "";
    }

    void TitleUpdate()
    {
        Cursor.lockState = CursorLockMode.None; Cursor.visible = true;
        if (Input.GetKeyDown(KeyCode.Escape)) CloseTitlePages();
        if (GUIUtility.keyboardControl == 0 && (Input.GetKeyDown(KeyCode.Return) || Input.GetKeyDown(KeyCode.KeypadEnter))) StartFromTitle();
    }

    void StartFromTitle()
    {
        if (SimFlake.Net.NetSession.IsClient) return;          // the host picks the world
        TitleWorlds();
        if (titleWorld < 0) { Toast("NO WORLD IN THIS BUILD"); return; }
        TitleScreen.PendingRover = TitleScreen.ChosenRover;
        TitleScreen.PendingConfig = (int)TitleScreen.ChosenConfig;
        var tasks = TaskSite.TasksOf(SceneName(titleWorld));
        TaskSite.Pending = tasks.Length > 0 ? tasks[Mathf.Clamp(titleTask, 0, tasks.Length - 1)].id : null;
        if (TitleScreen.ChosenTime >= 0) SkyEnvironment.Pending = (SkyEnvironment.TimeOfDay)TitleScreen.ChosenTime;
        LoadWorld(titleWorld);           // starts behind the rover
    }

    /// <summary>The world's rover was replaced or re-equipped after a start from the title (<see cref="PendingRoverSwap"/>): look
    /// again and follow it (the follow camera lost its target when the old rover or its articulation went away).</summary>
    public void RoverReplaced()
    {
        FindRovers();
        roverIndex = 0;
        SetFollow(true);
        RefreshScene();
    }

    static readonly string[] TimeLabels = System.Array.ConvertAll((SkyEnvironment.TimeOfDay[])System.Enum.GetValues(typeof(SkyEnvironment.TimeOfDay)),
                                                                   v => v.ToString().ToUpperInvariant());

    static Rect titlePanel;   // screen pixels, top-left origin

    /// <summary>The mouse (Input.mousePosition: bottom-left origin) is over the title page's panel.</summary>
    public static bool MouseOverTitlePanel(Vector2 mouse)
    {
        var p = new Vector2(mouse.x, Screen.height - mouse.y);
        return titlePanel.Contains(p) || titleOverlay.Contains(p);
    }

    void OnRoverClicked() { if (OnTitle) OpenRoverPage(); }

    GUIStyle sCertify;

    // TitleScreen's hitch easter egg: a tooltip by the mouse that fades (and rises a little) in
    void DrawCertifyTip()
    {
        var ts = TitleScreen.Instance;
        if (ts == null || ts.CertifyAlpha <= 0.001f) return;
        if (sCertify == null)
        {
            sCertify = new GUIStyle(sToast) { fontSize = 16 };
            sCertify.normal.background = Chamfer(new Color(0.02f, 0.07f, 0.10f, 0.92f), Cyan, 6);
            sCertify.normal.textColor = Cyan;
        }
        float a = ts.CertifyAlpha;
        Vector2 m = ts.testMouse ?? (Vector2)Input.mousePosition;
        var pos = new Vector2(m.x, Screen.height - m.y) / uiScale;
        var c = new GUIContent(ts.CertifyDone ? "TRUCK CERTIFIED." : "CERTIFY TRUCK?");
        var size = sCertify.CalcSize(c);
        var old = GUI.color;
        GUI.color = new Color(1, 1, 1, a * old.a);
        GUI.Label(new Rect(pos.x + 18, pos.y - size.y - 10 + (1 - a) * 10, size.x, size.y), c, sCertify);
        GUI.color = old;
    }

    void BuildTitleStyles()
    {
        sBig = new GUIStyle(sTitle) { fontSize = 64 };
        sStart = new GUIStyle(sSegOn) { fontSize = 24, fontStyle = FontStyle.Bold };
        sWorldOff = new GUIStyle(sSegOff) { alignment = TextAnchor.MiddleLeft, richText = true, padding = new RectOffset(14, 10, 6, 6), wordWrap = true };
        sWorldOn = new GUIStyle(sSegOn) { alignment = TextAnchor.MiddleLeft, richText = true, padding = new RectOffset(14, 10, 6, 6), wordWrap = true };
    }

    /// <summary>The title's update line (<see cref="Updater"/>): a newer release on GitHub, UPDATE, progress.</summary>
    void DrawUpdateBox(float width)
    {
        var u = Updater.Instance;
        if (u == null || u.Now == Updater.State.Off) return;
        u.Check();
        string version = Updater.IsRelease ? Updater.Current : "development build";
        switch (u.Now)
        {
            case Updater.State.Available:
            {
                Section("UPDATE");
                GUILayout.Label($"<color=#ffad2e>SimFlake {u.Latest} is out</color>  <color=#7a9499>(you have {version})</color>", sLabel);
                GUILayout.BeginHorizontal();
                bool can = u.CanInstall(out string why);
                if (Updater.IsRelease && can && Btn("UPDATE AND RESTART", sSegOff, GUILayout.Width(220), GUILayout.Height(30))) u.Install();
                if (Btn("WHAT'S NEW", sSegOff, GUILayout.Width(130), GUILayout.Height(30))) Application.OpenURL(u.NotesUrl);
                GUILayout.FlexibleSpace();
                GUILayout.EndHorizontal();
                if (!Updater.IsRelease) Hint("A development build doesn't update itself: use the SimFlake launcher from the releases page (WHAT'S NEW).");
                else if (!can) Hint($"Can't update here: {why}. Download it from GitHub (WHAT'S NEW).");
                break;
            }
            case Updater.State.Downloading:
                Section("UPDATE");
                GUILayout.Label($"DOWNLOADING {u.Latest}  {u.Progress * 100:0} %", sLabel);
                break;
            case Updater.State.Unpacking:
                Section("UPDATE");
                GUILayout.Label($"UNPACKING {u.Latest}  {u.Progress * 100:0} %", sLabel);
                break;
            case Updater.State.Restarting:
                Section("UPDATE");
                GUILayout.Label($"INSTALLING {u.Latest}: SIMFLAKE RESTARTS BY ITSELF", sLabel);
                break;
            case Updater.State.Failed:
                if (u.Latest == "") return;            // couldn't ask GitHub (offline): say nothing
                Section("UPDATE");
                GUILayout.Label($"<color=#ff6050>Update failed: {u.Error}</color>", sDim);
                if (Btn("OPEN THE RELEASES PAGE", sSegOff, GUILayout.Width(240), GUILayout.Height(28))) Application.OpenURL(u.NotesUrl);
                break;
        }
    }

    void DrawTitle()
    {
        if (sBig == null) BuildTitleStyles();
        float w = Mathf.Min(500, viewW * 0.42f), h = viewH - 64;
        var panel = new Rect(32, 32, w, h);
        // start-up: the panel comes in from the left, its parts one after the other
        float slideIn = Part(introT, 0, 0.6f);
        var intro = BeginShift((slideIn - 1) * 70, 0, slideIn);
        titlePanel = new Rect(panel.x * uiScale, panel.y * uiScale, panel.width * uiScale, panel.height * uiScale);
        GUI.Box(panel, GUIContent.none, sPanel);
        var inner = new Rect(panel.x + 4, panel.y + 4, panel.width - 8, panel.height - 8);
        GUI.DrawTextureWithTexCoords(inner, texGrid, new Rect(0, 0, inner.width / 32f, inner.height / 32f));

        float x0 = panel.x + 28, cw = panel.width - 56;
        GUI.Label(new Rect(x0 - 2, panel.y + 18, cw, 72), "SIMFLAKE", sBig);
        GUI.Label(new Rect(x0, panel.y + 90, cw, 18), "UBC SNOWBOTS  //  ROVER SIMULATOR  //  " + (Updater.IsRelease ? Updater.Current : "DEV BUILD"), sSub);
        var stripes = new Rect(x0, panel.y + 114, cw, 10);
        GUI.DrawTextureWithTexCoords(stripes, texStripes, new Rect(0, 0, stripes.width / 16f, 1));
        bool blink = Mathf.Repeat(Time.unscaledTime, 1.2f) < 0.8f;
        GUI.Label(new Rect(x0, panel.y + 132, cw, 22), $"<color=#{(blink ? "ffad2e" : "3a2a10")}>●</color>  STAGING AREA  ·  WAITING FOR TASK SETUP", sHead);

        EndShift(intro);
        float parts = Part(introT, 0.25f, 0.85f);
        intro = BeginShift((parts - 1) * 50, 0, 1);

        // the page: the main one (world, rover, time, multiplayer) or the rover's (clicking the rover in the truck opens it)
        var worlds = TitleWorlds();
        var cat = RoverCatalog.Load();
        float startY = panel.yMax - 118;
        var area = new Rect(x0, panel.y + 168, cw, startY - (panel.y + 168) - 10);
        if (TitleScreen.Instance != null) TitleScreen.Instance.FocusRover = titlePage == TitlePage.Rover;
        float pageIn = Ease.Out(pageT);
        var turn = BeginShift((1 - pageIn) * 44 * pageDir, 0, 1);
        GUILayout.BeginArea(area);
        titleScroll = GUILayout.BeginScrollView(titleScroll, false, false, GUIStyle.none, GUI.skin.verticalScrollbar);
        if (titlePage == TitlePage.Rover) DrawTitleRoverPage(cw, cat);
        else DrawTitleMainPage(cw, worlds, cat);
        GUILayout.EndScrollView();
        GUILayout.EndArea();
        EndShift(turn);
        EndShift(intro);
        Cover(new Rect(panel.x + 6, area.y, panel.width - 12, area.height), Mathf.Min(pageIn, parts));
        parts = Part(introT, 0.4f, 1f);
        intro = BeginShift(0, (1 - parts) * 24, parts);

        // start / quit
        Fill(new Rect(x0, startY - 6, cw, 1), CyanDim);
        if (SimFlake.Net.NetSession.IsClient) GUI.Label(new Rect(x0, startY + 4, cw, 54), "WAITING FOR THE HOST TO START", sHead);
        else if (Btn(new Rect(x0, startY + 4, cw, 54), SimFlake.Net.NetSession.IsHost ? "START FOR EVERYONE  ▸" : "START  ▸", sStart)) StartFromTitle();
        if (Btn(new Rect(x0, startY + 66, 120, 30), "QUIT", sSegOff)) Application.Quit();
        if (titlePage == TitlePage.Rover)
        {
            if (Btn(new Rect(x0 + 130, startY + 66, 170, 30), "◂  BACK", sSegOff)) CloseTitlePages();
            GUI.Label(new Rect(x0 + 312, startY + 66, cw - 312, 30), "ESC goes back", sDim);
        }
        else
        {
            string mp = SimFlake.Net.NetSession.IsHost ? "HOSTING" : SimFlake.Net.NetSession.IsClient ? "JOINED" : "MULTIPLAYER";
            bool mpOpen = titleMultiplayer || SimFlake.Net.NetSession.CurrentRole != SimFlake.Net.NetSession.Role.Off;
            if (Btn(new Rect(x0 + 130, startY + 66, 170, 30), mp + (mpOpen ? "  ▴" : "  ▾"), mpOpen ? sSegOn : sSegOff))
            {
                titleMultiplayer = !mpOpen;
                if (titleMultiplayer) titleScroll.y = 1e6f;
            }
            GUI.Label(new Rect(x0 + 312, startY + 66, cw - 312, 30), "ENTER starts", sDim);
        }

        EndShift(intro);

        if (worldPicker || pickT > 0 && (Event.current.type == EventType.Repaint || Event.current.type == EventType.Layout))
        {
            // the window comes out from behind the panel
            float k = Ease.Out(pickT);
            var s = BeginShift((k - 1) * 46, 0, Part(pickT, 0, 0.5f));
            DrawWorldPicker(panel, worlds, Ease.InOut((pickT - 0.3f) / 0.7f));
            EndShift(s);
        }
        if (!worldPicker) titleOverlay = Rect.zero;
        DrawRoverTip();
    }

    // ---------------------------------------------------------------- title pages

    enum TitlePage { Main, Rover }
    TitlePage titlePage;
    bool worldPicker, titleMultiplayer;
    Vector2 worldPickerScroll;
    static Rect titleOverlay;   // screen pixels, top-left origin: a window over the scene (the world list)

    /// <summary>Esc on the title: close the world list, or go back from the rover page. True when something closed.</summary>
    bool CloseTitlePages()
    {
        if (worldPicker) { worldPicker = false; return true; }
        if (titlePage != TitlePage.Main) { titlePage = TitlePage.Main; titleScroll = Vector2.zero; pageT = 0; pageDir = -1; return true; }
        return false;
    }

    void OpenRoverPage()
    {
        if (titlePage != TitlePage.Rover) { pageT = 0; pageDir = 1; }
        worldPicker = false; titlePage = TitlePage.Rover; titleScroll = Vector2.zero;
    }

    string ChosenRoverLabel(RoverCatalog cat) => cat != null && TitleScreen.ChosenRover >= 0 && TitleScreen.ChosenRover < cat.rovers.Count ? cat.rovers[TitleScreen.ChosenRover].label : "NONE";

    void DrawTitleMainPage(float cw, List<int> worlds, RoverCatalog cat)
    {
        DrawUpdateBox(cw - 24);
        Section("WORLD");
        if (worlds.Count == 0) Hint(Application.isEditor ? "Play a world scene directly in the editor; a player build lists them here." : "This build has no worlds.");
        else
        {
            string blurb = WorldBlurb(SceneName(titleWorld));
            string text = $"<b>{Pretty(SceneName(titleWorld))}</b>   <color=#{(worldPicker ? "1a1206" : "7a9499")}>{(worldPicker ? "▴" : "▾")}</color>" +
                          (blurb != "" ? $"\n<size=12><color=#{(worldPicker ? "1a1206" : "7a9499")}>{blurb}</color></size>" : "");
            if (Btn(text, worldPicker ? sWorldOn : sWorldOff, GUILayout.Height(blurb != "" ? 58 : 34), GUILayout.Width(cw - 24))) worldPicker = !worldPicker;
        }
        var tasks = worlds.Count > 0 ? TaskSite.TasksOf(SceneName(titleWorld)) : new (string id, string label, string blurb)[0];
        if (tasks.Length > 0)
        {
            if (titleTask < 0 || titleTask >= tasks.Length) titleTask = TaskSite.IndexOf(SceneName(titleWorld), TaskSite.Pending);
            Section("TASK");
            GUILayout.BeginHorizontal();
            titleTask = Seg(titleTask, System.Array.ConvertAll(tasks, k => k.label));
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();
            Hint(tasks[titleTask].blurb);
        }
        if (cat != null && cat.rovers.Count > 0)
        {
            Section("ROVER");
            string carries = TitleScreen.ChosenConfig == RoverPayload.Configuration.None ? "nothing on the deck" : RoverPayload.Labels[(int)TitleScreen.ChosenConfig];
            string text = $"<b>{ChosenRoverLabel(cat)}</b>   <color=#7a9499>·  {carries}   ▸</color>\n<size=12><color=#7a9499>Click the rover in the truck (or here) to set it up.</color></size>";
            if (Btn(text, sWorldOff, GUILayout.Height(58), GUILayout.Width(cw - 24))) OpenRoverPage();
        }
        if (TitleScreen.Instance != null && TitleScreen.ChosenTime >= 0)
        {
            Section("TIME OF DAY");
            GUILayout.BeginHorizontal();
            int t = Seg(TitleScreen.ChosenTime, TimeLabels);
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();
            if (t != TitleScreen.ChosenTime) TitleScreen.Instance.SetTimeOfDay((SkyEnvironment.TimeOfDay)t, true);
        }
        if (titleMultiplayer || SimFlake.Net.NetSession.CurrentRole != SimFlake.Net.NetSession.Role.Off) DrawTitleNetwork();
    }

    /// <summary>The rover page (instead of the main one): which rover, what it carries. The camera goes in close.</summary>
    void DrawTitleRoverPage(float cw, RoverCatalog cat)
    {
        if (cat == null || cat.rovers.Count == 0) { Hint("No rovers in this build."); return; }
        Section("ROVER");
        for (int i = 0; i < cat.rovers.Count; i++)
        {
            bool on = i == TitleScreen.ChosenRover;
            string blurb = RoverBlurb(cat.rovers[i].label);
            string text = $"<b>{cat.rovers[i].label}</b>" + (blurb != "" ? $"\n<size=12><color=#{(on ? "1a1206" : "7a9499")}>{blurb}</color></size>" : "");
            if (Btn(text, on ? sWorldOn : sWorldOff, GUILayout.Height(58), GUILayout.Width(cw - 24)) && !on && TitleScreen.Instance != null)
            {
                if (!TitleScreen.Supports(i, TitleScreen.ChosenConfig)) TitleScreen.ChosenConfig = RoverPayload.Configuration.None;
                TitleScreen.Instance.ShowRover(i);
            }
            GUILayout.Space(2);
        }
        // what it carries: same choice as the Esc menu's ROVER > CONFIGURATION
        Section("CONFIGURATION");
        var enabled = new bool[RoverPayload.Labels.Length];
        for (int i = 0; i < enabled.Length; i++) enabled[i] = TitleScreen.Supports(TitleScreen.ChosenRover, (RoverPayload.Configuration)i);
        GUILayout.BeginHorizontal();
        int c = SegEnabled((int)TitleScreen.ChosenConfig, RoverPayload.Labels, enabled);
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
        if (c != (int)TitleScreen.ChosenConfig && enabled[c])
        {
            TitleScreen.ChosenConfig = (RoverPayload.Configuration)c;
            if (TitleScreen.Instance != null) TitleScreen.Instance.ShowRover(TitleScreen.ChosenRover);
        }
        Hint(!enabled[(int)RoverPayload.Configuration.Arm]
            ? "This rover carries nothing (the mini rover was never meant to carry the full arm). ROVER LAB is not modelled yet."
            : "ARM mounts the arm on the deck (/arm/command, /joint_states, like the real one). ROVER LAB is not modelled yet.");
        Hint("More once it's running: Esc > ROVER AND WORLD (motors, damage, swap), ADVANCED (tuning).");
    }

    /// <summary>The world list, a window beside the panel: click one to pick it.</summary>
    void DrawWorldPicker(Rect panel, List<int> worlds, float seen)
    {
        float w = Mathf.Min(460, viewW - panel.xMax - 48);
        if (w < 260) w = 260;
        var win = new Rect(panel.xMax + 16, panel.y + 160, w, Mathf.Min(viewH - panel.y - 192, 70 + worlds.Count * 62));
        titleOverlay = new Rect(win.x * uiScale, win.y * uiScale, win.width * uiScale, win.height * uiScale);
        GUI.Box(win, GUIContent.none, sPanel);
        if (seen <= 0 && Event.current.type == EventType.Repaint) return;
        GUI.Label(new Rect(win.x + 18, win.y + 12, win.width - 120, 24), "SELECT WORLD", sHead);
        if (Btn(new Rect(win.xMax - 98, win.y + 10, 80, 26), "CLOSE", sSegOff)) worldPicker = false;
        GUILayout.BeginArea(new Rect(win.x + 14, win.y + 46, win.width - 28, win.height - 58));
        worldPickerScroll = GUILayout.BeginScrollView(worldPickerScroll, false, false, GUIStyle.none, GUI.skin.verticalScrollbar);
        foreach (int i in worlds)
        {
            string blurb = WorldBlurb(SceneName(i));
            bool on = i == titleWorld;
            string text = $"<b>{Pretty(SceneName(i))}</b>" + (blurb != "" ? $"\n<size=12><color=#{(on ? "1a1206" : "7a9499")}>{blurb}</color></size>" : "");
            if (Btn(text, on ? sWorldOn : sWorldOff, GUILayout.Height(blurb != "" ? 56 : 32), GUILayout.Width(win.width - 52))) { if (titleWorld != i) titleTask = -1; titleWorld = i; worldPicker = false; }
            GUILayout.Space(2);
        }
        GUILayout.EndScrollView();
        GUILayout.EndArea();
        Cover(win, seen, true);
    }

    /// <summary>"CONFIGURE ROVER" by the mouse while it is on the rover in the truck.</summary>
    void DrawRoverTip()
    {
        var ts = TitleScreen.Instance;
        if (ts == null || ts.RoverHover <= 0.001f || titlePage != TitlePage.Main) return;
        if (sCertify == null)
        {
            sCertify = new GUIStyle(sToast) { fontSize = 16 };
            sCertify.normal.background = Chamfer(new Color(0.02f, 0.07f, 0.10f, 0.92f), Cyan, 6);
            sCertify.normal.textColor = Cyan;
        }
        Vector2 m = ts.testMouse ?? (Vector2)Input.mousePosition;
        var pos = new Vector2(m.x, Screen.height - m.y) / uiScale;
        var c = new GUIContent("CONFIGURE ROVER  ▸");
        var size = sCertify.CalcSize(c);
        var old = GUI.color;
        float a = Ease.InOut(ts.RoverHover);
        GUI.color = new Color(1, 1, 1, a * old.a);
        GUI.Label(new Rect(pos.x + 18 - (1 - a) * 8, pos.y - size.y - 6 + (1 - a) * 6, size.x, size.y), c, sCertify);
        GUI.color = old;
    }

    // windowed: the title, each rover in the truck, then START into a world and a look at what loaded
    IEnumerator TitleShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        for (int i = 0; i < 90; i++) yield return null;
        yield return Grab(dir, "title");
        worldPicker = true;                                // the world list
        for (int i = 0; i < 10; i++) yield return null;
        yield return Grab(dir, "title_worlds");
        worldPicker = false;
        titleMultiplayer = true; titleScroll.y = 1e6f;     // the MULTIPLAYER section (opened, at the bottom of the list)
        for (int i = 0; i < 10; i++) yield return null;
        yield return Grab(dir, "title_multiplayer");
        titleMultiplayer = false; titleScroll.y = 0;
        // the rover in the truck: the tip by the mouse, a click opens its page (the camera goes in close)
        if (TitleScreen.Instance != null && TitleScreen.Instance.viewCamera != null)
        {
            var ts0 = TitleScreen.Instance;
            for (float w0 = Time.unscaledTime; Time.unscaledTime - w0 < 0.6f;)
            {
                ts0.testMouse = ts0.viewCamera.WorldToScreenPoint(ts0.RoverCentre);
                yield return null;
            }
            bool over = ts0.MouseOverRover;
            yield return Grab(dir, "title_rover_hover");
            ts0.ClickRover();
            ts0.testMouse = null;
            for (float w0 = Time.unscaledTime; Time.unscaledTime - w0 < 1.2f;) yield return null;
            Debug.Log($"[TitleShots] mouse on the rover: {over}, page after the click: {titlePage}");
            yield return Grab(dir, "title_rover_page");
        }
        var cat = RoverCatalog.Load();
        int chosen = TitleScreen.ChosenRover;
        if (cat != null && TitleScreen.Instance != null)
            for (int k = 0; k < cat.rovers.Count; k++)
            {
                TitleScreen.Instance.ShowRover(k);
                for (int i = 0; i < 10; i++) yield return null;
                yield return Grab(dir, "title_rover_" + cat.rovers[k].label.Replace(' ', '_').ToLowerInvariant());
            }
        if (TitleScreen.Instance != null) TitleScreen.Instance.ShowRover(chosen);
        TitleScreen.ChosenConfig = RoverPayload.Configuration.Arm;
        if (TitleScreen.Instance != null) TitleScreen.Instance.ShowRover(chosen);
        for (int i = 0; i < 10; i++) yield return null;
        yield return Grab(dir, "title_arm");
        CloseTitlePages();
        for (float w0 = Time.unscaledTime; Time.unscaledTime - w0 < 1f;) yield return null;
        yield return Grab(dir, "title_main_after");
        // every time of day (the lamps come on at night), then start the world at night: it should take it
        Debug.Log($"[TitleShots] time of day at start-up: {(SkyEnvironment.TimeOfDay)TitleScreen.ChosenTime}");
        if (TitleScreen.Instance != null)
            foreach (SkyEnvironment.TimeOfDay t in System.Enum.GetValues(typeof(SkyEnvironment.TimeOfDay)))
            {
                TitleScreen.Instance.SetTimeOfDay(t);
                for (int i = 0; i < 10; i++) yield return null;
                yield return Grab(dir, "title_time_" + t.ToString().ToLowerInvariant());
            }
        Debug.Log($"[TitleShots] default rover: {(cat != null && chosen >= 0 ? cat.rovers[chosen].label : "none")}");
        // the hitch easter egg: hover until "Certify Truck?" is up, click, the accessory hangs on
        var ts = TitleScreen.Instance;
        if (ts != null && PickupTruck.Hitch != null && ts.viewCamera != null)
        {
            float t0 = Time.unscaledTime;
            while (Time.unscaledTime - t0 < 4f)
            {
                ts.testMouse = ts.viewCamera.WorldToScreenPoint(PickupTruck.Hitch.position);   // the camera sways
                if (Time.unscaledTime - t0 < 0.5f) Debug.Log($"[TitleShots] hitch on screen at {ts.testMouse.Value:F0}");
                yield return null;
            }
            float alpha = ts.CertifyAlpha;
            yield return Grab(dir, "title_certify_tip");
            ts.Certify();
            for (int i = 0; i < 30; i++) yield return null;
            yield return Grab(dir, "title_certified");
            // jiggle physics: let the hang-on swing die down, then poke it (as a click would) and watch the swing and the lobes
            for (float w = Time.unscaledTime; Time.unscaledTime - w < 3f;) yield return null;
            ts.testMouse = ts.viewCamera.WorldToScreenPoint(PickupTruck.HitchToy.TransformPoint(new Vector3(0, -0.06f, 0)));
            bool over = ts.MouseOverToy;
            float settled = ts.SwingDeg, maxSwing = 0, maxWobble = 0;
            ts.Poke();
            for (float w = Time.unscaledTime; Time.unscaledTime - w < 1.5f;)
            {
                maxSwing = Mathf.Max(maxSwing, ts.SwingDeg); maxWobble = Mathf.Max(maxWobble, ts.LobeWobbleMm);
                if (Time.unscaledTime - w > 0.12f && Time.unscaledTime - w < 0.14f) yield return Grab(dir, "title_jiggle");
                yield return null;
            }
            for (float w = Time.unscaledTime; Time.unscaledTime - w < 6f;) yield return null;
            Debug.Log($"[TitleShots] jiggle: pointer on the accessory {over}, swing before poke {settled:F1} deg, peak {maxSwing:F1} deg, " +
                      $"lobe wobble peak {maxWobble:F1} mm, 6 s later {ts.SwingDeg:F1} deg / {ts.LobeWobbleMm:F2} mm");
            ts.testMouse = null;
            Debug.Log($"[TitleShots] certify tooltip alpha after 4 s hover {alpha:F2}, certified {TitleScreen.TruckCertified}, accessory {(PickupTruck.HitchToy != null)}");
        }
        StartFromTitle();
        while (loading) yield return null;
        for (int i = 0; i < 400; i++) yield return null;
        FindRovers();
        string rover = rovers.Count > 0 && cat != null ? $"{rovers[0].root.name} (catalog {cat.IndexOf(rovers[0].root.gameObject)})" : "none";
        var pl = rovers.Count > 0 ? rovers[0].root.GetComponent<RoverPayload>() : null;
        rover += pl != null ? $", carrying {pl.configuration} (arm present: {pl.Arm != null})" : "";
        var worldSky = FindObjectOfType<SkyEnvironment>();
        Debug.Log($"[TitleShots] started {SceneManager.GetActiveScene().name}, rover {rover}, following {following}, " +
                  $"time of day {(worldSky != null ? worldSky.timeOfDay.ToString() : "no sky")} (picked {(SkyEnvironment.TimeOfDay)TitleScreen.ChosenTime})");
        yield return Grab(dir, "started_" + SceneManager.GetActiveScene().name.ToLowerInvariant());
        Debug.Log("[TitleShots] done: " + dir);
        Application.Quit(0);
    }
}
