using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading;
using UnityEngine;
using UnityEngine.Networking;
using Debug = UnityEngine.Debug;

/// <summary>
/// The SimFlake launcher (see <c>claude/players.md</c>, "Launcher"): the one thing people download. It asks GitHub for the
/// latest release, installs the game zip for this platform into its own folder per version (<c>game/vX.Y.Z</c>, next to the
/// launcher; macOS: ~/Library/Application Support/SimFlake/game), keeps the version before it as a fallback, updates itself
/// when a release carries a newer launcher, and starts the game with <c>--simflake-launcher &lt;this launcher&gt;</c> so the
/// game's UPDATE button can hand back to it (<c>--update --wait-pid N</c>: install the latest, then start it).
/// It never writes over files in use: a new version goes into a new folder, old ones are deleted when nothing runs them.
/// Flags (others are passed on to the game): <c>--update</c>, <c>--wait-pid N</c>, <c>--update-url url</c> (another
/// releases/latest JSON: tests), <c>--game-dir dir</c>, <c>--no-self-update</c>, <c>--self-updated</c>, <c>--no-play</c> (tests:
/// install, don't start the game, quit).
/// </summary>
public class Launcher : MonoBehaviour
{
    /// <summary>This launcher's version. Bump it whenever anything in launcher/ changes: each release publishes it as the
    /// asset launcher-version.txt, and older launchers replace themselves with SimFlake-Launcher-&lt;os&gt;.zip.</summary>
    public const int Version = 3;
    const string Repo = "UBC-Snowbots/SimFlake";
    static string ApiUrl => Arg("--update-url") ?? $"https://api.github.com/repos/{Repo}/releases/latest";
    const string ReleasesPage = "https://github.com/" + Repo + "/releases";
    static readonly string[] OwnFlags = { "--update", "--no-self-update", "--self-updated", "--no-play" };
    static readonly string[] OwnOptions = { "--wait-pid", "--game-dir" };     // and their value
    static readonly Regex TagRe = new Regex(@"^v[0-9][0-9A-Za-z.\-]*$");

    [Serializable] class Asset { public string name; public string browser_download_url; public long size; public string digest; }
    [Serializable] class Release { public string tag_name; public string html_url; public Asset[] assets; }

    enum Busy { None, Checking, Downloading, Verifying, Unpacking, SelfUpdate, Waiting }
    Busy busy = Busy.None;
    float progress;
    string status = "", error = "";
    Release latest;
    Asset gameAsset;
    List<string> installed = new List<string>();      // version folders, newest first
    string current;                                   // the one PLAY starts
    bool updateFlag, noPlay, cancel, playWhenDone, launched, installing;
    string gameDir;
    UnityWebRequest active;

    static bool AutoUpdate { get => PlayerPrefs.GetInt("AutoUpdate", 1) == 1; set { PlayerPrefs.SetInt("AutoUpdate", value ? 1 : 0); PlayerPrefs.Save(); } }

    // ---------------------------------------------------------------- arguments, platform, paths

    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static bool Flag(string n) => Array.IndexOf(Environment.GetCommandLineArgs(), n) >= 0;
    static bool Windows => Application.platform == RuntimePlatform.WindowsPlayer || Application.platform == RuntimePlatform.WindowsEditor;
    static bool Mac => Application.platform == RuntimePlatform.OSXPlayer || Application.platform == RuntimePlatform.OSXEditor;
    static string Os => Windows ? "windows" : Mac ? "macos" : "linux";

    /// <summary>The arguments for the game: ours minus the launcher's own flags.</summary>
    static List<string> PassArgs(bool keepOwn = false)
    {
        var a = Environment.GetCommandLineArgs();
        var list = new List<string>();
        for (int i = 1; i < a.Length; i++)
        {
            if (!keepOwn && OwnFlags.Contains(a[i])) continue;
            if (!keepOwn && OwnOptions.Contains(a[i])) { i++; continue; }
            if (a[i] == "--simflake-launcher") { i++; continue; }
            list.Add(a[i]);
        }
        return list;
    }

    /// <summary>One argument quoted for Process.Start: Windows (CommandLineToArgv rules) or Mono on Unix (shell-like).</summary>
    static string Q(string s)
    {
        if (!Windows) return "'" + s.Replace("'", "'\\''") + "'";
        var sb = new StringBuilder("\"");
        int bs = 0;
        foreach (char c in s)
        {
            if (c == '\\') { bs++; continue; }
            if (c == '"') { sb.Append('\\', bs * 2 + 1); sb.Append('"'); }
            else { sb.Append('\\', bs); sb.Append(c); }
            bs = 0;
        }
        sb.Append('\\', bs * 2).Append('"');
        return sb.ToString();
    }

    static string Join(IEnumerable<string> args) => string.Join(" ", args.Select(Q));

    /// <summary>The folder holding the launcher (Linux / Windows: the executable and its _Data; macOS: the one holding the .app).</summary>
    static string LauncherRoot
    {
        get
        {
            var data = new DirectoryInfo(Application.dataPath);
            return Mac ? data.Parent?.Parent?.FullName : data.Parent?.FullName;
        }
    }

    /// <summary>The launcher's name: SimFlake (SimFlake.x86_64 / SimFlake.exe + SimFlake_Data), or the .app on macOS.</summary>
    static string LauncherName
    {
        get
        {
            var data = new DirectoryInfo(Application.dataPath);
            if (Mac) return data.Parent?.Name;
            return data.Name.EndsWith("_Data") ? data.Name.Substring(0, data.Name.Length - 5) : null;
        }
    }

    /// <summary>What to start to get this launcher again (the game's UPDATE button).</summary>
    static string LauncherPath
    {
        get
        {
            string root = LauncherRoot, name = LauncherName;
            if (root == null || name == null) return null;
            if (Mac) return Path.Combine(root, name);
            foreach (var c in Windows ? new[] { name + ".exe" } : new[] { name + ".x86_64", name })
                if (File.Exists(Path.Combine(root, c))) return Path.Combine(root, c);
            return null;
        }
    }

    static bool Writable(string dir)
    {
        try
        {
            Directory.CreateDirectory(dir);
            var probe = Path.Combine(dir, ".simflake-write-test");
            File.WriteAllText(probe, "x"); File.Delete(probe);
            return true;
        }
        catch (Exception) { return false; }
    }

    /// <summary>Where game versions go: game/ next to the launcher (one folder holds everything; delete it to uninstall), or a
    /// per-user folder if that can't be written; macOS always ~/Library/Application Support/SimFlake/game (apps get moved,
    /// and a quarantined app runs from a read-only copy).</summary>
    static string FindGameDir()
    {
        string given = Arg("--game-dir");
        if (!string.IsNullOrEmpty(given)) return Path.GetFullPath(given);
        string home = Environment.GetEnvironmentVariable("HOME") ?? Environment.GetFolderPath(Environment.SpecialFolder.Personal);
        if (Mac) return Path.Combine(home, "Library", "Application Support", "SimFlake", "game");
        string root = LauncherRoot;
        if (root != null && Writable(Path.Combine(root, "game"))) return Path.Combine(root, "game");
        if (Windows) return Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "SimFlake", "game");
        string xdg = Environment.GetEnvironmentVariable("XDG_DATA_HOME");
        return Path.Combine(string.IsNullOrEmpty(xdg) ? Path.Combine(home, ".local", "share") : xdg, "simflake-game");
    }

    // ---------------------------------------------------------------- versions

    /// <summary>Numbers in a version, compared in order ("v1.10.0" > "v1.9.2").</summary>
    public static int Compare(string a, string b)
    {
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

    void Scan()
    {
        installed.Clear();
        if (Directory.Exists(gameDir))
            foreach (var d in Directory.GetDirectories(gameDir))
            {
                string n = Path.GetFileName(d);
                if (TagRe.IsMatch(n) && FindPlayer(d) != null) installed.Add(n);
            }
        installed.Sort((a, b) => Compare(b, a));
        string chosen = null;
        try { chosen = File.ReadAllText(Path.Combine(gameDir, "current.txt")).Trim(); } catch (Exception) { }
        current = installed.Contains(chosen) ? chosen : installed.FirstOrDefault();
    }

    /// <summary>The player in a version folder: the .x86_64 (Linux), the .exe that isn't Unity's crash handler (Windows), the
    /// .app (macOS).</summary>
    static string FindPlayer(string dir)
    {
        try
        {
            if (Mac) return Directory.GetDirectories(dir, "*.app").OrderBy(x => x).FirstOrDefault();
            if (Windows) return Directory.GetFiles(dir, "*.exe").Where(f => !Path.GetFileName(f).StartsWith("UnityCrashHandler")).OrderBy(x => x).FirstOrDefault();
            return Directory.GetFiles(dir, "*.x86_64").OrderBy(x => x).FirstOrDefault();
        }
        catch (Exception) { return null; }
    }

    // ---------------------------------------------------------------- start

    void Start()
    {
        Application.targetFrameRate = 30;
        updateFlag = Flag("--update");
        noPlay = Flag("--no-play");
        gameDir = FindGameDir();
        Debug.Log($"[Launcher] launcher {Version} at {LauncherPath}, game folder {gameDir}");
        Scan();
        if (!noPlay && Arg("--update-url") == null && Arg("--game-dir") == null) LinuxMenuEntry();
        StartCoroutine(Run());
    }

    /// <summary>Linux: put SimFlake in the desktop's app list (~/.local/share/applications/simflake.desktop), pointing at this
    /// launcher, so it can be started from Activities / the menu (file managers don't always run programs on double-click).</summary>
    static void LinuxMenuEntry()
    {
        if (Application.platform != RuntimePlatform.LinuxPlayer) return;
        string self = LauncherPath;
        if (self == null) return;
        try
        {
            string xdg = Environment.GetEnvironmentVariable("XDG_DATA_HOME");
            string dir = Path.Combine(string.IsNullOrEmpty(xdg) ? Path.Combine(Environment.GetEnvironmentVariable("HOME") ?? "", ".local", "share") : xdg, "applications");
            string file = Path.Combine(dir, "simflake.desktop");
            string exec = "\"" + Regex.Replace(self, "([\"`$\\\\])", "\\$1") + "\"";
            string text = "[Desktop Entry]\nType=Application\nName=SimFlake\nComment=UBC Snowbots rover simulator (launcher: installs updates, then starts it)\n" +
                          $"Exec={exec}\nPath={LauncherRoot}\nIcon=applications-games\nTerminal=false\nCategories=Game;Simulation;\n";
            // an entry for this launcher's folder stays as it is (people point it at a script or add env vars, e.g. NVIDIA PRIME offload)
            if (File.Exists(file) && File.ReadAllText(file).Contains(LauncherRoot)) return;
            Directory.CreateDirectory(dir);
            File.WriteAllText(file, text);
            Debug.Log($"[Launcher] app menu entry: {file}");
        }
        catch (Exception e) { Debug.LogWarning("[Launcher] no app menu entry: " + e.Message); }
    }

    IEnumerator Run()
    {
        error = "";
        busy = Busy.Checking; status = "Checking GitHub for the latest release...";
        yield return Check();
        if (latest != null)
        {
            if (!Flag("--no-self-update") && !Flag("--self-updated")) yield return MaybeUpdateSelf();
            bool newer = current == null || Compare(latest.tag_name, current) > 0;
            if (newer && gameAsset != null && (AutoUpdate || updateFlag || current == null))
            {
                playWhenDone = updateFlag;
                yield return Install();
            }
        }
        busy = Busy.None;
        if (noPlay) { Debug.Log($"[Launcher] done (--no-play): current {current}, error '{error}'"); Application.Quit(error == "" ? 0 : 1); yield break; }
        if (updateFlag && current != null && error == "") Play(current);
        if (status.StartsWith("Checking")) status = "";
    }

    IEnumerator Check()
    {
        latest = null; gameAsset = null;
        using (var req = UnityWebRequest.Get(ApiUrl))
        {
            req.SetRequestHeader("User-Agent", "SimFlake-launcher");
            req.SetRequestHeader("Accept", "application/vnd.github+json");
            req.timeout = 20;
            yield return req.SendWebRequest();
            if (req.result != UnityWebRequest.Result.Success) { Fail("can't reach GitHub (" + req.error + ")"); yield break; }
            Release rel = null;
            try { rel = JsonUtility.FromJson<Release>(req.downloadHandler.text); } catch (Exception e) { Fail("odd answer from GitHub: " + e.Message); yield break; }
            if (rel == null || string.IsNullOrEmpty(rel.tag_name) || !TagRe.IsMatch(rel.tag_name)) { Fail("no release found on GitHub"); yield break; }
            latest = rel;
            // the game: SimFlake-vX.Y.Z-<os>.zip (not SimFlake-Launcher-<os>.zip)
            if (rel.assets != null)
                foreach (var a in rel.assets)
                    if (a?.name != null && a.name.StartsWith("SimFlake-v") && a.name.EndsWith("-" + Os + ".zip")) gameAsset = a;
            Debug.Log($"[Launcher] latest release {rel.tag_name}: " + (gameAsset != null ? $"{gameAsset.name} ({gameAsset.size >> 20} MB)" : "no game zip for " + Os) +
                      $"; installed: {(installed.Count == 0 ? "none" : string.Join(", ", installed))}");
            if (gameAsset == null && current == null) Fail($"the latest release ({rel.tag_name}) has no SimFlake for {Os}");
        }
    }

    void Fail(string why) { error = why; status = ""; Debug.LogWarning("[Launcher] " + why); }

    // ---------------------------------------------------------------- download + install a game version

    /// <summary>Download a release asset to a file, with progress; checks its size and GitHub's sha256 digest.</summary>
    IEnumerator Download(Asset a, string file, Action<bool> done)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(file));
        cancel = false; progress = 0;
        using (var req = new UnityWebRequest(a.browser_download_url, UnityWebRequest.kHttpVerbGET))
        {
            active = req;
            req.downloadHandler = new DownloadHandlerFile(file) { removeFileOnAbort = true };
            req.SetRequestHeader("User-Agent", "SimFlake-launcher");
            var op = req.SendWebRequest();
            while (!op.isDone)
            {
                if (cancel) { req.Abort(); break; }
                progress = req.downloadProgress;
                yield return null;
            }
            active = null;
            if (cancel) { status = "Cancelled."; done(false); yield break; }
            if (req.result != UnityWebRequest.Result.Success) { Fail($"download failed: {req.error}"); done(false); yield break; }
        }
        long len = new FileInfo(file).Length;
        if (a.size > 0 && len != a.size) { Fail($"download cut short ({len >> 20} of {a.size >> 20} MB): try again"); TryDelete(file); done(false); yield break; }
        if (!string.IsNullOrEmpty(a.digest) && a.digest.StartsWith("sha256:"))
        {
            busy = Busy.Verifying; status = "Checking the download...";
            string got = null;
            var th = new Thread(() => { try { got = ZipReader.Sha256(file); } catch (Exception e) { got = "error " + e.Message; } }) { IsBackground = true };
            th.Start();
            while (th.IsAlive) yield return null;
            if (got != a.digest) { Fail("the download is damaged (checksum differs): try again"); TryDelete(file); done(false); yield break; }
        }
        done(true);
    }

    IEnumerator Install()
    {
        if (installing) yield break;
        installing = true;
        try { yield return InstallOnce(); }
        finally { installing = false; }
    }

    IEnumerator InstallOnce()
    {
        string tag = latest.tag_name;
        string dl = Path.Combine(gameDir, ".download", gameAsset.name);
        string stage = Path.Combine(gameDir, $".partial-{tag}-{Process.GetCurrentProcess().Id}");
        string final = Path.Combine(gameDir, tag);
        error = "";
        busy = Busy.Downloading; status = $"Downloading SimFlake {tag} ({gameAsset.size >> 20} MB)...";
        Debug.Log($"[Launcher] downloading {gameAsset.browser_download_url} -> {dl}");
        bool ok = false;
        yield return Download(gameAsset, dl, r => ok = r);
        if (!ok) { busy = Busy.None; playWhenDone = false; yield break; }

        busy = Busy.Unpacking; status = $"Unpacking SimFlake {tag}..."; progress = 0;
        string err = null; ZipReader.Result z = null;
        var th = new Thread(() =>
        {
            try
            {
                if (Directory.Exists(stage)) Directory.Delete(stage, true);
                z = ZipReader.Extract(dl, stage, p => progress = p);
            }
            catch (Exception e) { err = e.Message; }
        }) { IsBackground = true };
        th.Start();
        while (th.IsAlive) yield return null;
        if (err == null) err = FixUnix(stage, z);
        if (err == null && FindPlayer(stage) == null) err = "no SimFlake player in " + gameAsset.name;
        if (err == null)
        {
            try
            {
                if (Directory.Exists(final)) Directory.Delete(final, true);      // a reinstall of the same version
                for (int attempt = 0; ; attempt++)
                {
                    try { Directory.Move(stage, final); break; }
                    catch (IOException) when (attempt < 20) { Thread.Sleep(500); }      // Windows: a virus scanner still reading the new files
                    catch (UnauthorizedAccessException) when (attempt < 20) { Thread.Sleep(500); }
                }
                File.WriteAllText(Path.Combine(gameDir, "current.txt"), tag + "\n");
            }
            catch (Exception e) { err = e.Message; }
        }
        TryDelete(dl);
        busy = Busy.None;
        if (err != null) { Fail($"couldn't install {tag}: {err}"); TryDeleteDir(stage); playWhenDone = false; yield break; }
        Debug.Log($"[Launcher] installed {tag} in {final}");
        status = $"SimFlake {tag} installed.";
        Scan();
        yield return WaitForOldGame();
        Cleanup();
        if (playWhenDone && !noPlay) Play(tag);
    }

    /// <summary>Unix modes and symlinks from the zip (our zip reader only writes plain files), and no quarantine flag on macOS.</summary>
    static string FixUnix(string dir, ZipReader.Result z)
    {
        if (Windows || z == null) return null;
        var sb = new StringBuilder("cd " + Q(dir) + " || exit 1\n");
        foreach (var x in z.Executable) sb.Append("chmod +x ").Append(Q(x)).Append('\n');
        foreach (var (link, target) in z.Symlinks) sb.Append("rm -rf ").Append(Q(link)).Append("; ln -s ").Append(Q(target)).Append(' ').Append(Q(link)).Append('\n');
        if (Mac) sb.Append("xattr -dr com.apple.quarantine . 2>/dev/null\n");
        sb.Append("exit 0\n");
        return RunSh(sb.ToString());
    }

    static string RunSh(string script)
    {
        string file = Path.Combine(Application.temporaryCachePath, $"launcher-{Process.GetCurrentProcess().Id}.sh");
        try
        {
            File.WriteAllText(file, script);
            using (var p = Process.Start(new ProcessStartInfo("/bin/sh", Q(file)) { UseShellExecute = false }))
            {
                if (!p.WaitForExit(120000)) return "the install script hangs";
                return p.ExitCode == 0 ? null : $"the install script failed ({p.ExitCode})";
            }
        }
        catch (Exception e) { return e.Message; }
        finally { TryDelete(file); }
    }

    /// <summary>--wait-pid: the game that asked for this update, still quitting (Windows can't delete its files until it's gone).</summary>
    IEnumerator WaitForOldGame()
    {
        if (!int.TryParse(Arg("--wait-pid"), out int pid)) yield break;
        float until = Time.realtimeSinceStartup + 30;
        busy = Busy.Waiting;
        while (Time.realtimeSinceStartup < until && Running(pid)) { status = "Waiting for the old SimFlake to close..."; yield return new WaitForSecondsRealtime(0.3f); }
        busy = Busy.None;
    }

    static bool Running(int pid)
    {
        try { using (var p = Process.GetProcessById(pid)) return !p.HasExited; }
        catch (Exception) { return false; }
    }

    /// <summary>Keep the current version and the newest one older than it (fallback if a release is broken); delete the rest
    /// and leftovers (failed downloads, unpacks). Whatever is in use stays and goes next time.</summary>
    void Cleanup()
    {
        var keep = new HashSet<string>();
        if (current != null) keep.Add(current);
        var prev = installed.FirstOrDefault(v => current != null && Compare(v, current) < 0);
        if (prev != null) keep.Add(prev);
        foreach (var v in installed) if (!keep.Contains(v)) { Debug.Log($"[Launcher] removing old version {v}"); TryDeleteDir(Path.Combine(gameDir, v)); }
        try
        {
            foreach (var d in Directory.GetDirectories(gameDir, ".partial-*"))
            {
                var m = Regex.Match(Path.GetFileName(d), @"-(\d+)$");
                if (m.Success && !Running(int.Parse(m.Groups[1].Value))) TryDeleteDir(d);
            }
            if (active == null) TryDeleteDir(Path.Combine(gameDir, ".download"));
        }
        catch (Exception) { }
        Scan();
    }

    static void TryDelete(string f) { try { if (File.Exists(f)) File.Delete(f); } catch (Exception) { } }
    static void TryDeleteDir(string d) { try { if (Directory.Exists(d)) Directory.Delete(d, true); } catch (Exception e) { Debug.LogWarning($"[Launcher] can't delete {d} yet: {e.Message}"); } }

    // ---------------------------------------------------------------- start the game

    void Play(string version)
    {
        if (launched) return;
        string dir = Path.Combine(gameDir, version), exe = FindPlayer(dir);
        if (exe == null) { Fail($"{version} isn't installed properly"); return; }
        var args = PassArgs();
        string self = LauncherPath;
        if (self != null) { args.Add("--simflake-launcher"); args.Add(self); }
        try { File.WriteAllText(Path.Combine(gameDir, "current.txt"), version + "\n"); } catch (Exception) { }
        ProcessStartInfo psi = Mac
            ? new ProcessStartInfo("/usr/bin/open", "-n " + Q(exe) + (args.Count > 0 ? " --args " + Join(args) : ""))
            : new ProcessStartInfo(exe, Join(args));
        psi.UseShellExecute = false; psi.WorkingDirectory = dir;
        Debug.Log($"[Launcher] starting {exe} {psi.Arguments}");
        try { Process.Start(psi)?.Dispose(); }
        catch (Exception e) { Fail($"couldn't start SimFlake: {e.Message}"); return; }
        launched = true;
        Application.Quit();
    }

    // ---------------------------------------------------------------- the launcher updates itself

    IEnumerator MaybeUpdateSelf()
    {
        Asset ver = latest.assets?.FirstOrDefault(a => a?.name == "launcher-version.txt");
        Asset zip = latest.assets?.FirstOrDefault(a => a?.name == $"SimFlake-Launcher-{Os}.zip");
        if (ver == null || zip == null) yield break;
        int published = 0;
        using (var req = UnityWebRequest.Get(ver.browser_download_url))
        {
            req.SetRequestHeader("User-Agent", "SimFlake-launcher");
            req.timeout = 20;
            yield return req.SendWebRequest();
            if (req.result != UnityWebRequest.Result.Success || !int.TryParse(req.downloadHandler.text.Trim(), out published)) yield break;
        }
        if (published <= Version) yield break;
        string root = LauncherRoot, name = LauncherName;
        if (root == null || name == null || root.Contains("/AppTranslocation/") || !Writable(root))
        {
            Debug.LogWarning($"[Launcher] launcher {published} is out but {root} can't be written: keeping {Version}");
            yield break;
        }
        busy = Busy.SelfUpdate; status = $"Updating the launcher ({Version} -> {published})...";
        string dl = Path.Combine(root, ".launcher-update.zip"), stage = Path.Combine(root, ".launcher-update");
        bool ok = false;
        yield return Download(zip, dl, r => ok = r);
        busy = Busy.SelfUpdate;
        if (!ok) { error = ""; busy = Busy.Checking; yield break; }              // not fatal: carry on with this launcher
        string err = null; ZipReader.Result z = null;
        var th = new Thread(() => { try { if (Directory.Exists(stage)) Directory.Delete(stage, true); z = ZipReader.Extract(dl, stage, null); } catch (Exception e) { err = e.Message; } }) { IsBackground = true };
        th.Start();
        while (th.IsAlive) yield return null;
        if (err == null) err = FixUnix(stage, z);
        string script = null;
        if (err == null) { try { script = WriteSwapScript(root, name, stage, dl); } catch (Exception e) { err = e.Message; } }
        if (err != null) { Debug.LogWarning("[Launcher] self-update failed: " + err); TryDeleteDir(stage); TryDelete(dl); busy = Busy.Checking; yield break; }
        Debug.Log($"[Launcher] replacing launcher {Version} with {published}: restarting");
        status = "Restarting the launcher...";
        yield return null;
        try
        {
            if (Windows) Process.Start(new ProcessStartInfo("cmd.exe", "/c " + Q(script)) { UseShellExecute = false, CreateNoWindow = true })?.Dispose();
            else Process.Start(new ProcessStartInfo("/bin/sh", "-c " + Q("nohup /bin/sh " + Q(script) + " >/dev/null 2>&1 &")) { UseShellExecute = false })?.Dispose();
        }
        catch (Exception e) { Debug.LogWarning("[Launcher] self-update failed: " + e.Message); busy = Busy.Checking; yield break; }
        Application.Quit();
        yield return new WaitForSecondsRealtime(30);                            // quitting
    }

    /// <summary>The launcher's own files in its folder (never game/ or anything else there).</summary>
    static List<string> OwnFiles(string root, string name)
    {
        var list = new List<string>();
        if (Mac) { list.Add(name); return list; }
        foreach (var d in new DirectoryInfo(root).GetDirectories())
            if (d.Name == name + "_Data" || d.Name == "MonoBleedingEdge" || d.Name == "D3D12") list.Add(d.Name);
        foreach (var f in new DirectoryInfo(root).GetFiles())
            if (f.Name == name || f.Name.StartsWith(name + ".") || f.Name.StartsWith("UnityPlayer") || f.Name.StartsWith("UnityCrashHandler")
                || (Windows && f.Name.EndsWith(".dll")))
                list.Add(f.Name);
        return list;
    }

    /// <summary>A script that waits for this launcher to quit, moves its files aside, copies the new ones in (putting the old
    /// ones back if that fails) and starts the new launcher with the same arguments.</summary>
    static string WriteSwapScript(string root, string name, string stage, string zip)
    {
        // the new launcher: the zip's single top folder (SimFlake/), or the zip's top
        string src = stage;
        var tops = Directory.GetDirectories(stage);
        if (tops.Length == 1 && Directory.GetFiles(stage).Length == 0) src = tops[0];
        string old = Path.Combine(root, ".launcher-old");
        int pid = Process.GetCurrentProcess().Id;
        string log = Path.Combine(Application.temporaryCachePath, "launcher-update.log");
        var own = OwnFiles(root, name);
        var args = PassArgs(keepOwn: true);
        args.Add("--self-updated");
        var sb = new StringBuilder();
        if (Windows)
        {
            string W(string s) => "\"" + s + "\"";
            string self = Path.Combine(root, name + ".exe");
            sb.AppendLine("@echo off");
            sb.AppendLine($"echo %date% %time% updating the launcher in {root} >> {W(log)}");
            sb.AppendLine(":wait");
            sb.AppendLine($"tasklist /FI \"PID eq {pid}\" 2>NUL | find \"{pid}\" >NUL && (timeout /t 1 /nobreak >NUL & goto wait)");
            sb.AppendLine($"if exist {W(old)} rmdir /s /q {W(old)}");
            sb.AppendLine($"mkdir {W(old)}");
            foreach (var o in own) sb.AppendLine($"move /y {W(Path.Combine(root, o))} {W(old)} >> {W(log)} 2>&1");
            sb.AppendLine($"robocopy {W(src)} {W(root)} /E /NFL /NDL /NJH /NJS >> {W(log)} 2>&1");
            sb.AppendLine("if errorlevel 8 (");
            sb.AppendLine($"  echo copy failed, restoring >> {W(log)}");
            sb.AppendLine($"  robocopy {W(old)} {W(root)} /E /MOVE /NFL /NDL /NJH /NJS >> {W(log)} 2>&1");
            sb.AppendLine(")");
            sb.AppendLine($"rmdir /s /q {W(stage)}");
            sb.AppendLine($"del /f /q {W(zip)}");
            sb.AppendLine($"rmdir /s /q {W(old)}");
            sb.AppendLine($"start \"\" {W(self)} {Join(args)}");
            sb.AppendLine("(goto) 2>nul & del \"%~f0\"");
            string path = Path.Combine(Application.temporaryCachePath, "simflake-launcher-update.cmd");
            File.WriteAllText(path, sb.ToString());
            return path;
        }
        else
        {
            // macOS: keep the app's name if it was renamed (SimFlake.app in the zip -> whatever the user calls it)
            string newApp = Mac ? Directory.GetDirectories(src, "*.app").FirstOrDefault() : null;
            sb.AppendLine("#!/bin/sh");
            sb.AppendLine("# SimFlake launcher self-update: wait for the old launcher to quit, swap its files, start the new one");
            sb.AppendLine($"exec >> {Q(log)} 2>&1");
            sb.AppendLine($"echo \"$(date) updating the launcher in {root}\"");
            sb.AppendLine($"while kill -0 {pid} 2>/dev/null; do sleep 0.3; done");
            sb.AppendLine($"cd {Q(root)} || exit 1");
            sb.AppendLine($"rm -rf {Q(old)}; mkdir -p {Q(old)}");
            foreach (var o in own) sb.AppendLine($"mv {Q(o)} {Q(old)}/");
            string copy = newApp != null
                ? $"cp -R {Q(newApp)} {Q(Path.Combine(root, name))}"
                : $"cp -R {Q(src)}/. .";
            sb.AppendLine($"if ! {copy}; then echo 'copy failed, restoring'; rm -rf {string.Join(" ", own.Select(Q))}; mv {Q(old)}/* .; fi");
            sb.AppendLine($"rm -rf {Q(old)} {Q(stage)} {Q(zip)}");
            string self = Path.Combine(root, name);
            if (Mac) sb.AppendLine($"open -n {Q(self)} --args {Join(args)}");
            else sb.AppendLine($"if [ -x {Q(self + ".x86_64")} ]; then nohup {Q(self + ".x86_64")} {Join(args)} >/dev/null 2>&1 & else nohup {Q(self)} {Join(args)} >/dev/null 2>&1 & fi");
            sb.AppendLine("echo done");
            sb.AppendLine("rm -f \"$0\"");
            string path = Path.Combine(Application.temporaryCachePath, "simflake-launcher-update.sh");
            File.WriteAllText(path, sb.ToString());
            return path;
        }
    }

    void OnApplicationQuit() { if (active != null) cancel = true; }

    // ---------------------------------------------------------------- window

    GUIStyle sBig, sText, sDim, sAccent, sErr, sBtn, sBtnMain, sSmall;
    Texture2D texBg, texPanel, texBar, texBarBg, texBtn, texBtnHover, texMain, texMainHover;

    static Texture2D Tex(Color c) { var t = new Texture2D(1, 1); t.SetPixel(0, 0, c); t.Apply(); return t; }
    static Color Hex(string h) { ColorUtility.TryParseHtmlString(h, out var c); return c; }

    void Styles()
    {
        texBg = Tex(Hex("#0d1416")); texPanel = Tex(Hex("#152024")); texBar = Tex(Hex("#ffad2e")); texBarBg = Tex(Hex("#24343a"));
        texBtn = Tex(Hex("#24343a")); texBtnHover = Tex(Hex("#2f454c")); texMain = Tex(Hex("#ffad2e")); texMainHover = Tex(Hex("#ffc260"));
        sBig = new GUIStyle(GUI.skin.label) { fontSize = 40, fontStyle = FontStyle.Bold, normal = { textColor = Hex("#e8f2f3") } };
        sText = new GUIStyle(GUI.skin.label) { fontSize = 16, richText = true, wordWrap = true, normal = { textColor = Hex("#d8e6e8") } };
        sDim = new GUIStyle(sText) { fontSize = 13, normal = { textColor = Hex("#7a9499") } };
        sSmall = new GUIStyle(sDim) { fontSize = 12 };
        sAccent = new GUIStyle(sText) { normal = { textColor = Hex("#ffad2e") } };
        sErr = new GUIStyle(sText) { fontSize = 14, normal = { textColor = Hex("#ff6050") } };
        sBtn = new GUIStyle(GUI.skin.button) { fontSize = 14, fontStyle = FontStyle.Bold, padding = new RectOffset(14, 14, 6, 6),
            normal = { background = texBtn, textColor = Hex("#d8e6e8") }, hover = { background = texBtnHover, textColor = Color.white },
            active = { background = texBtnHover, textColor = Color.white } };
        sBtnMain = new GUIStyle(sBtn) { fontSize = 18, normal = { background = texMain, textColor = Hex("#10181a") },
            hover = { background = texMainHover, textColor = Hex("#10181a") }, active = { background = texMainHover, textColor = Hex("#10181a") } };
    }

    void OnGUI()
    {
        if (sBig == null) Styles();
        float W = Screen.width, H = Screen.height;
        GUI.DrawTexture(new Rect(0, 0, W, H), texBg);
        GUI.DrawTexture(new Rect(0, 0, 6, H), texBar);
        GUILayout.BeginArea(new Rect(34, 22, W - 64, H - 40));
        GUILayout.BeginHorizontal();
        GUILayout.Label("SIMFLAKE", sBig);
        GUILayout.FlexibleSpace();
        GUILayout.Label($"launcher {Version}", sSmall);
        GUILayout.EndHorizontal();
        GUILayout.Label("UBC Snowbots rover simulator", sDim);
        GUILayout.Space(14);

        string lt = latest?.tag_name;
        bool newer = lt != null && gameAsset != null && (current == null || Compare(lt, current) > 0);
        GUILayout.BeginHorizontal();
        GUILayout.Label(current != null ? $"Installed: <b>{current}</b>" : "Not installed yet", sText, GUILayout.ExpandWidth(false));
        GUILayout.Space(24);
        if (lt != null)
        {
            GUILayout.Label(newer ? $"<color=#ffad2e>Latest: <b>{lt}</b></color>" : $"Latest: {lt} <color=#7a9499>(up to date)</color>", sText, GUILayout.ExpandWidth(false));
            GUILayout.Space(10);
            if (GUILayout.Button("WHAT'S NEW", sBtn, GUILayout.Height(26))) Application.OpenURL(string.IsNullOrEmpty(latest.html_url) ? ReleasesPage : latest.html_url);
        }
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
        GUILayout.Space(14);

        // status + progress
        if (status != "") GUILayout.Label(status, sText);
        if (busy == Busy.Downloading || busy == Busy.Unpacking || busy == Busy.Verifying || (busy == Busy.SelfUpdate && progress > 0))
        {
            var r = GUILayoutUtility.GetRect(W - 64, 14);
            GUI.DrawTexture(r, texBarBg);
            GUI.DrawTexture(new Rect(r.x, r.y, r.width * Mathf.Clamp01(busy == Busy.Verifying ? 1 : progress), r.height), texBar);
            string detail = busy == Busy.Downloading && gameAsset != null
                ? $"{progress * 100:0} %   {progress * gameAsset.size / 1048576f:0} / {gameAsset.size >> 20} MB" : $"{progress * 100:0} %";
            GUILayout.Label(detail, sSmall);
        }
        if (error != "")
        {
            GUILayout.Label(error, sErr);
            if (current == null && GUILayout.Button("OPEN THE RELEASES PAGE", sBtn, GUILayout.Width(240), GUILayout.Height(28))) Application.OpenURL(ReleasesPage);
        }
        GUILayout.FlexibleSpace();

        // buttons
        GUILayout.BeginHorizontal();
        bool idle = busy == Busy.None;
        if (busy == Busy.Downloading)
        {
            if (GUILayout.Button("CANCEL", sBtn, GUILayout.Height(44), GUILayout.Width(140))) cancel = true;
        }
        else if (idle)
        {
            if (newer && GUILayout.Button(current == null ? $"INSTALL {lt} AND PLAY" : $"UPDATE TO {lt} AND PLAY", sBtnMain, GUILayout.Height(52)))
            { playWhenDone = true; StartCoroutine(Install()); }
            else if (!newer && current != null && GUILayout.Button($"PLAY {current}", sBtnMain, GUILayout.Height(52), GUILayout.MinWidth(240))) Play(current);
            if (newer && current != null) { GUILayout.Space(10); if (GUILayout.Button($"PLAY {current}", sBtn, GUILayout.Height(52))) Play(current); }
            if (latest == null && error != "") { GUILayout.Space(10); if (GUILayout.Button("RETRY", sBtn, GUILayout.Height(52), GUILayout.Width(110))) StartCoroutine(Run()); }
        }
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
        GUILayout.Space(12);

        GUILayout.BeginHorizontal();
        if (GUILayout.Button(AutoUpdate ? "AUTO-UPDATE: ON" : "AUTO-UPDATE: OFF", sBtn, GUILayout.Height(24))) AutoUpdate = !AutoUpdate;
        GUILayout.Label(AutoUpdate ? " installs new versions on start" : " new versions wait for UPDATE", sSmall, GUILayout.ExpandWidth(false));
        GUILayout.FlexibleSpace();
        string prev = installed.FirstOrDefault(v => current != null && Compare(v, current) < 0);
        if (idle && prev != null && GUILayout.Button($"PLAY {prev} (previous)", sBtn, GUILayout.Height(24))) Play(prev);
        GUILayout.Space(8);
        if (GUILayout.Button("OPEN FOLDER", sBtn, GUILayout.Height(24)))
        {
            try { Directory.CreateDirectory(gameDir); } catch (Exception) { }
            Application.OpenURL("file://" + (Windows ? "/" + gameDir.Replace('\\', '/') : gameDir));
        }
        GUILayout.EndHorizontal();
        GUILayout.Label(gameDir, sSmall);
        GUILayout.EndArea();
    }
}
