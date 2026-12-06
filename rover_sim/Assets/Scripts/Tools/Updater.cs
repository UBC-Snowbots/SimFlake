using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Text;
using System.Threading;
using UnityEngine;
using UnityEngine.Networking;
using Debug = UnityEngine.Debug;

/// <summary>
/// In-game updates from the GitHub releases of SimFlake (see <c>claude/players.md</c>, "Releases and updates"). A release
/// build knows its version (<see cref="Current"/>: StreamingAssets/simflake-version.txt, written by <c>tools/build_players.sh
/// --version vX.Y.Z</c>); on the
/// title page it asks GitHub for the latest release and, if that is newer, shows UPDATE. One click downloads the release's zip
/// for this platform (<c>SimFlake-vX.Y.Z-linux|windows|macos.zip</c>), unpacks it next to the install, and starts a small
/// script that waits for this player to quit, replaces the player's files with the new ones and starts the new player.
/// Development builds (no version file: the editor, a local build) only show the latest release.
/// Flags: <c>--no-update-check</c>, <c>--update-url url</c> (another releases/latest JSON: tests), <c>--update-now</c>
/// (install as soon as one is found: tests).
/// </summary>
public class Updater : MonoBehaviour
{
    public const string Repo = "UBC-Snowbots/SimFlake";
    public static string ApiUrl => Arg("--update-url") ?? $"https://api.github.com/repos/{Repo}/releases/latest";
    public static string ReleasesPage => $"https://github.com/{Repo}/releases";

    public enum State { Idle, Checking, UpToDate, Available, Downloading, Unpacking, Restarting, Failed, Off }
    public static Updater Instance { get; private set; }
    public State Now { get; private set; } = State.Idle;
    public string Latest { get; private set; } = "";
    public string Error { get; private set; } = "";
    public string NotesUrl { get; private set; } = ReleasesPage;
    public float Progress { get; private set; }
    /// <summary>This build's version: a release build has StreamingAssets/simflake-version.txt (written by the build with
    /// <c>-simflake-version</c>); anything else is a development build ("dev").</summary>
    public static string Current
    {
        get
        {
            if (current != null) return current;
            try
            {
                var f = Path.Combine(Application.streamingAssetsPath, "simflake-version.txt");
                current = File.Exists(f) ? File.ReadAllText(f).Trim() : "dev";
            }
            catch (Exception) { current = "dev"; }
            if (current == "") current = "dev";
            return current;
        }
    }
    static string current;
    /// <summary>A release build (its version starts with "v"): it can update itself.</summary>
    public static bool IsRelease => Current.StartsWith("v");
    /// <summary>The SimFlake launcher that started this player (<c>--simflake-launcher path</c>, launcher/ in the repo): UPDATE
    /// hands over to it (it installs the new version in its own folder and starts it), instead of this player replacing itself.</summary>
    public static string LauncherPath => Arg("--simflake-launcher");
    static bool ViaLauncher => !string.IsNullOrEmpty(LauncherPath) && (File.Exists(LauncherPath) || Directory.Exists(LauncherPath));

    string assetUrl, assetName;
    long assetSize;
    bool autoInstall;

    [Serializable] class Asset { public string name; public string browser_download_url; public long size; }
    [Serializable] class Release { public string tag_name; public string html_url; public bool draft; public bool prerelease; public Asset[] assets; }

    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static bool Flag(string n) => Array.IndexOf(Environment.GetCommandLineArgs(), n) >= 0;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Create()
    {
        if (Instance != null) return;
        var go = new GameObject("SimFlake Updater");
        DontDestroyOnLoad(go);
        Instance = go.AddComponent<Updater>();
        Instance.autoInstall = Flag("--update-now");
        Debug.Log($"[Updater] SimFlake {Current}{(IsRelease ? "" : " (development build)")}");
        if (Flag("--no-update-check") || Application.isEditor || (Application.isBatchMode && !Flag("--update-url"))) Instance.Now = State.Off;
        else if (Instance.autoInstall) Instance.Check();     // tests: no title page needed
    }

    /// <summary>The arguments this player was started with, for the new one (not the update test's own).</summary>
    static string RelaunchArgs(bool windows)
    {
        var a = Environment.GetCommandLineArgs();
        var sb = new StringBuilder();
        for (int i = 1; i < a.Length; i++)
        {
            if (a[i] == "--update-now") continue;
            if (a[i] == "--update-url" || a[i] == "--simflake-launcher") { i++; continue; }
            sb.Append(' ').Append(windows ? "\"" + a[i].Replace("\"", "") + "\"" : "'" + a[i].Replace("'", "'\\''") + "'");
        }
        return sb.ToString();
    }

    static string PlatformTag
    {
        get
        {
            switch (Application.platform)
            {
                case RuntimePlatform.LinuxPlayer: return "linux";
                case RuntimePlatform.WindowsPlayer: return "windows";
                case RuntimePlatform.OSXPlayer: return "macos";
                default: return null;
            }
        }
    }

    /// <summary>Ask GitHub once (the title page calls this; later calls do nothing).</summary>
    public void Check()
    {
        if (Now != State.Idle) return;
        StartCoroutine(CheckRoutine());
    }

    IEnumerator CheckRoutine()
    {
        Now = State.Checking;
        using (var req = UnityWebRequest.Get(ApiUrl))
        {
            req.SetRequestHeader("User-Agent", "SimFlake-updater");
            req.SetRequestHeader("Accept", "application/vnd.github+json");
            req.timeout = 15;
            yield return req.SendWebRequest();
            if (req.result != UnityWebRequest.Result.Success) { Fail("can't reach GitHub (" + req.error + ")"); yield break; }
            Release rel = null;
            try { rel = JsonUtility.FromJson<Release>(req.downloadHandler.text); } catch (Exception e) { Fail("odd answer from GitHub: " + e.Message); yield break; }
            if (rel == null || string.IsNullOrEmpty(rel.tag_name)) { Fail("no release found"); yield break; }
            Latest = rel.tag_name;
            if (!string.IsNullOrEmpty(rel.html_url)) NotesUrl = rel.html_url;
            assetUrl = null;
            string tag = PlatformTag;
            if (rel.assets != null && tag != null)
                foreach (var a in rel.assets)
                    if (a != null && a.name != null && a.name.StartsWith("SimFlake-v") && a.name.EndsWith("-" + tag + ".zip")) { assetUrl = a.browser_download_url; assetName = a.name; assetSize = a.size; }
            bool newer = Compare(Latest, Current) > 0;
            Now = newer ? State.Available : State.UpToDate;
            Debug.Log($"[Updater] this is {Current}{(IsRelease ? "" : " (development build)")}, latest release {Latest}" +
                      (newer ? (assetUrl != null ? $": update available ({assetName}, {assetSize / (1 << 20)} MB)" : ": no zip for this platform in it") : ": up to date"));
            if (newer && autoInstall && assetUrl != null) Install();
        }
    }

    void Fail(string why) { Now = State.Failed; Error = why; Debug.LogWarning("[Updater] " + why); }

    /// <summary>Numbers in a version, compared in order ("v1.10.0" > "v1.9.2"); a development build ("0.1") is older than any release.</summary>
    public static int Compare(string a, string b)
    {
        if (!b.StartsWith("v") && a.StartsWith("v")) return 1;
        var x = Numbers(a); var y = Numbers(b);
        for (int i = 0; i < Mathf.Max(x.Count, y.Count); i++)
        {
            long p = i < x.Count ? x[i] : 0, q = i < y.Count ? y[i] : 0;
            if (p != q) return p > q ? 1 : -1;
        }
        return 0;
    }

    static List<long> Numbers(string s)
    {
        var list = new List<long>(); long cur = -1;
        foreach (char c in s ?? "")
        {
            if (char.IsDigit(c)) cur = (cur < 0 ? 0 : cur * 10) + (c - '0');
            else if (cur >= 0) { list.Add(cur); cur = -1; }
        }
        if (cur >= 0) list.Add(cur);
        return list;
    }

    /// <summary>Can this player replace itself (a built player whose folder we can write)?</summary>
    public bool CanInstall(out string why)
    {
        why = null;
        if (assetUrl == null) { why = "the release has no zip for this computer"; return false; }
        if (Application.isEditor || PlatformTag == null) { why = "not a built player"; return false; }
        if (ViaLauncher) return true;
        string root = InstallRoot;
        if (root == null) { why = "can't find this player's folder"; return false; }
        try { var probe = Path.Combine(root, ".simflake-write-test"); File.WriteAllText(probe, "x"); File.Delete(probe); }
        catch (Exception) { why = $"can't write to {root}"; return false; }
        return true;
    }

    /// <summary>The folder holding the player (Linux / Windows: the executable and its _Data; macOS: the one holding the .app).</summary>
    static string InstallRoot
    {
        get
        {
            var data = new DirectoryInfo(Application.dataPath);
            return Application.platform == RuntimePlatform.OSXPlayer ? data.Parent?.Parent?.FullName : data.Parent?.FullName;
        }
    }

    /// <summary>Name of this player: rover_sim (rover_sim.x86_64 + rover_sim_Data), SimFlake (SimFlake.exe), SimFlake.app.</summary>
    static string PlayerName
    {
        get
        {
            var data = new DirectoryInfo(Application.dataPath);
            if (Application.platform == RuntimePlatform.OSXPlayer) return data.Parent?.Name;          // the .app
            return data.Name.EndsWith("_Data") ? data.Name.Substring(0, data.Name.Length - 5) : null;
        }
    }

    public void Install()
    {
        if (Now != State.Available) return;
        if (!CanInstall(out string why)) { Fail(why); return; }
        if (ViaLauncher) { StartCoroutine(HandToLauncher()); return; }
        StartCoroutine(InstallRoutine());
    }

    /// <summary>Started by the launcher: start it again with --update (it waits for this player to quit, installs the latest
    /// release and starts it with the same arguments) and quit.</summary>
    IEnumerator HandToLauncher()
    {
        Now = State.Restarting;
        bool win = Application.platform == RuntimePlatform.WindowsPlayer;
        string url = Arg("--update-url");
        string args = $"--update --wait-pid {Process.GetCurrentProcess().Id}";
        if (url != null) args += win ? $" --update-url \"{url}\"" : $" --update-url '{url.Replace("'", "'\\''")}'";
        args += RelaunchArgs(win);
        Debug.Log($"[Updater] handing the update to {Latest} to the launcher: {LauncherPath} {args}");
        yield return null;
        try
        {
            var psi = Application.platform == RuntimePlatform.OSXPlayer
                ? new ProcessStartInfo("/usr/bin/open", $"-n '{LauncherPath.Replace("'", "'\\''")}' --args {args}")
                : new ProcessStartInfo(LauncherPath, args);
            psi.UseShellExecute = false;
            Process.Start(psi)?.Dispose();
        }
        catch (Exception e) { Fail("couldn't start the launcher: " + e.Message); yield break; }
        Application.Quit();
    }

    IEnumerator InstallRoutine()
    {
        string root = InstallRoot, parent = Path.GetDirectoryName(root.TrimEnd('/', '\\'));
        string stage = Path.Combine(root, ".simflake-update");
        string zip = Path.Combine(Application.temporaryCachePath, assetName ?? "SimFlake-update.zip");
        Now = State.Downloading; Progress = 0;
        Debug.Log($"[Updater] downloading {assetUrl} -> {zip}");
        using (var req = new UnityWebRequest(assetUrl, UnityWebRequest.kHttpVerbGET))
        {
            req.downloadHandler = new DownloadHandlerFile(zip) { removeFileOnAbort = true };
            req.SetRequestHeader("User-Agent", "SimFlake-updater");
            var op = req.SendWebRequest();
            while (!op.isDone) { Progress = req.downloadProgress; yield return null; }
            if (req.result != UnityWebRequest.Result.Success) { Fail("download failed: " + req.error); yield break; }
        }
        Now = State.Unpacking; Progress = 0;
        string error = null; ZipReader.Result unpacked = null;
        var th = new Thread(() =>
        {
            try
            {
                if (Directory.Exists(stage)) Directory.Delete(stage, true);
                unpacked = ZipReader.Extract(zip, stage, p => Progress = p);
            }
            catch (Exception e) { error = e.Message; }
        }) { IsBackground = true };
        th.Start();
        while (th.IsAlive) yield return null;
        if (error != null) { Fail("couldn't unpack the update: " + error); yield break; }
        string script;
        try { script = WriteScript(root, stage, zip, unpacked); }
        catch (Exception e) { Fail("couldn't prepare the update: " + e.Message); yield break; }
        Now = State.Restarting;
        Debug.Log($"[Updater] installing {Latest} over {root}: restarting");
        yield return null;
        try { Launch(script); }
        catch (Exception e) { Fail("couldn't start the installer: " + e.Message); yield break; }
        Application.Quit();
    }

    /// <summary>This player's own files (what the new version replaces); not anything else that shares its folder.</summary>
    static List<string> OldFiles(string root)
    {
        var list = new List<string>();
        string name = PlayerName;
        if (name == null) return list;
        if (Application.platform == RuntimePlatform.OSXPlayer) { list.Add(name); return list; }
        foreach (var d in new DirectoryInfo(root).GetDirectories())
            if (d.Name == name + "_Data" || d.Name == "MonoBleedingEdge" || d.Name == "D3D12") list.Add(d.Name);
        foreach (var f in new DirectoryInfo(root).GetFiles())
            if (f.Name == name || f.Name.StartsWith(name + ".") || f.Name.StartsWith("UnityPlayer") || f.Name.StartsWith("UnityCrashHandler")
                || (Application.platform == RuntimePlatform.WindowsPlayer && f.Name.EndsWith(".dll")))
                list.Add(f.Name);
        return list;
    }

    string WriteScript(string root, string stage, string zip, ZipReader.Result z)
    {
        var old = OldFiles(root);
        int pid = Process.GetCurrentProcess().Id;
        string log = Path.Combine(Application.temporaryCachePath, "update.log");
        // the new player: the one executable / .app at the top of the zip
        string exe = null;
        foreach (var top in z.TopLevel)
        {
            if (Application.platform == RuntimePlatform.WindowsPlayer && top.EndsWith(".exe") && !top.StartsWith("UnityCrashHandler")) exe = top;
            else if (Application.platform == RuntimePlatform.LinuxPlayer && top.EndsWith(".x86_64")) exe = top;
            else if (Application.platform == RuntimePlatform.OSXPlayer && top.EndsWith(".app")) exe = top;
        }
        if (exe == null) throw new Exception("no player in the zip");
        var sb = new StringBuilder();
        if (Application.platform == RuntimePlatform.WindowsPlayer)
        {
            string path = Path.Combine(Application.temporaryCachePath, "simflake-update.cmd");
            sb.AppendLine("@echo off");
            sb.AppendLine(":wait");
            sb.AppendLine($"tasklist /FI \"PID eq {pid}\" 2>NUL | find \"{pid}\" >NUL && (timeout /t 1 /nobreak >NUL & goto wait)");
            foreach (var o in old) sb.AppendLine($"if exist \"{root}\\{o}\\*\" (rmdir /s /q \"{root}\\{o}\") else (del /f /q \"{root}\\{o}\")");
            sb.AppendLine($"robocopy \"{stage}\" \"{root}\" /E /MOVE /NFL /NDL /NJH /NJS >> \"{log}\"");
            sb.AppendLine($"rmdir /s /q \"{stage}\"");
            sb.AppendLine($"del /f /q \"{zip}\"");
            sb.AppendLine($"start \"\" \"{root}\\{exe}\"{RelaunchArgs(true)}");
            sb.AppendLine("(goto) 2>nul & del \"%~f0\"");
            File.WriteAllText(path, sb.ToString());
            return path;
        }
        else
        {
            string path = Path.Combine(Application.temporaryCachePath, "simflake-update.sh");
            string Q(string s) => "'" + s.Replace("'", "'\\''") + "'";
            sb.AppendLine("#!/bin/sh");
            sb.AppendLine("# SimFlake update: wait for the old player to quit, replace its files with the new version's, start it");
            sb.AppendLine($"exec >> {Q(log)} 2>&1");
            sb.AppendLine($"echo \"$(date) updating {Q(root)} to {Latest}\"");
            sb.AppendLine($"while kill -0 {pid} 2>/dev/null; do sleep 0.3; done");
            sb.AppendLine($"cd {Q(root)} || exit 1");
            foreach (var o in old) sb.AppendLine($"rm -rf {Q(o)}");
            sb.AppendLine($"cp -R {Q(stage)}/. . || {{ echo 'copy failed'; exit 1; }}");
            foreach (var x in z.Executable) sb.AppendLine($"chmod +x {Q(x)}");
            foreach (var (link, target) in z.Symlinks) sb.AppendLine($"rm -f {Q(link)}; ln -s {Q(target)} {Q(link)}");
            sb.AppendLine($"rm -rf {Q(stage)} {Q(zip)}");
            if (Application.platform == RuntimePlatform.OSXPlayer) sb.AppendLine($"xattr -cr {Q(exe)} 2>/dev/null; open {Q(exe)}");
            else sb.AppendLine($"nohup ./{Q(exe)}{RelaunchArgs(false)} >/dev/null 2>&1 &");
            sb.AppendLine("echo done");
            sb.AppendLine("rm -f \"$0\"");
            File.WriteAllText(path, sb.ToString());
            return path;
        }
    }

    static void Launch(string script)
    {
        ProcessStartInfo psi;
        if (Application.platform == RuntimePlatform.WindowsPlayer)
            psi = new ProcessStartInfo("cmd.exe", $"/c \"{script}\"") { CreateNoWindow = true, UseShellExecute = false, WindowStyle = ProcessWindowStyle.Hidden };
        else
            psi = new ProcessStartInfo("/bin/sh", $"-c \"nohup /bin/sh '{script.Replace("'", "'\\''")}' >/dev/null 2>&1 &\"") { UseShellExecute = false };
        Process.Start(psi);
    }
}
