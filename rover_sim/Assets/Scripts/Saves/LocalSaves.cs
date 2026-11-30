using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEngine;

/// <summary>
/// Named saves on this computer, for anything the sim lets people keep: one folder per kind of thing
/// (<see cref="Characters"/> now; rover setups, scenarios, ... later), one JSON file per save:
/// <c>~/.config/unity3d/DefaultCompany/rover_sim/saves/&lt;kind&gt;/&lt;name&gt;.json</c> on Linux (players and the editor share it;
/// <c>--save-dir &lt;dir&gt;</c> uses another folder, for tests). Each file is an <see cref="Envelope{T}"/>: a small header (name, kind,
/// format version, time) around the data, readable and editable by hand, so saves can be copied between people.
/// To save a new kind of thing: a [Serializable] class with JsonUtility-friendly fields, a kind name, and
/// <see cref="Save{T}"/> / <see cref="Load{T}"/> / <see cref="List"/>. All file access is in this class, so a shared or online store
/// later only has to replace it.
/// </summary>
public static class LocalSaves
{
    public const string Characters = "characters";
    const string Format = "simflake-save";

    /// <summary>Header of a save; <see cref="Envelope{T}"/> adds the data.</summary>
    [Serializable]
    public class Info
    {
        public string format = Format;
        public string kind;
        public string name;
        [Tooltip("Version of the data's layout, per kind (bump it when a kind's class changes in a way old files can't follow)")]
        public int version = 1;
        public string saved;          // ISO 8601, UTC
        public string app;            // Application.version that wrote it
        [NonSerialized] public string path, json;   // the file and its text (kept with the cached list: menus redraw every frame)
        public DateTime SavedUtc => DateTime.TryParse(saved, null, System.Globalization.DateTimeStyles.RoundtripKind, out var t) ? t : File.GetLastWriteTimeUtc(path);
    }

    [Serializable]
    public class Envelope<T> : Info { public T data; }

    /// <summary>Some save of this kind was written or deleted (UIs refresh their lists).</summary>
    public static event Action<string> Changed;

    static string root;
    public static string Root
    {
        get
        {
            if (root != null) return root;
            var a = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(a, "--save-dir");
            return root = i >= 0 && i + 1 < a.Length ? a[i + 1] : Path.Combine(Application.persistentDataPath, "saves");
        }
        set { root = value; cache.Clear(); }
    }

    public static string Folder(string kind) => Path.Combine(Root, kind);

    /// <summary>File name for a save name: characters a file system or a shell would trip on become '_'.</summary>
    public static string FileName(string name)
    {
        var sb = new StringBuilder();
        foreach (char c in name.Trim())
            sb.Append(char.IsLetterOrDigit(c) || c == ' ' || c == '-' || c == '_' || c == '.' ? c : '_');
        string s = sb.ToString().Trim('.', ' ');
        if (s.Length > 60) s = s.Substring(0, 60);
        return (s.Length == 0 ? "unnamed" : s) + ".json";
    }

    public static string CleanName(string name)
    {
        name = (name ?? "").Trim();
        return name.Length > 60 ? name.Substring(0, 60) : name;
    }

    // ------------------------------------------------------------------ list

    static readonly Dictionary<string, List<Info>> cache = new Dictionary<string, List<Info>>();

    /// <summary>Saves of a kind, newest first (cached until something of that kind is saved or deleted).</summary>
    public static List<Info> List(string kind)
    {
        if (cache.TryGetValue(kind, out var l)) return l;
        l = new List<Info>();
        try
        {
            var dir = Folder(kind);
            if (Directory.Exists(dir))
                foreach (var f in Directory.GetFiles(dir, "*.json"))
                {
                    try
                    {
                        string text = File.ReadAllText(f);
                        var info = JsonUtility.FromJson<Info>(text);
                        if (info == null || info.format != Format) continue;
                        info.path = f; info.json = text;
                        if (string.IsNullOrEmpty(info.name)) info.name = Path.GetFileNameWithoutExtension(f);
                        l.Add(info);
                    }
                    catch (Exception e) { Debug.LogWarning($"[LocalSaves] skipping {f}: {e.Message}"); }
                }
        }
        catch (Exception e) { Debug.LogWarning($"[LocalSaves] can't list {kind}: {e.Message}"); }
        l.Sort((a, b) => b.SavedUtc.CompareTo(a.SavedUtc));
        cache[kind] = l;
        return l;
    }

    public static Info Find(string kind, string name)
    {
        string f = FileName(CleanName(name));
        foreach (var i in List(kind)) if (string.Equals(Path.GetFileName(i.path), f, StringComparison.OrdinalIgnoreCase)) return i;
        return null;
    }

    public static bool Exists(string kind, string name) => Find(kind, name) != null;

    // ------------------------------------------------------------------ save / load / delete

    /// <summary>Writes (or overwrites) the save; false if it couldn't (logged).</summary>
    public static bool Save<T>(string kind, string name, T data, int version = 1)
    {
        name = CleanName(name);
        if (name.Length == 0) return false;
        var env = new Envelope<T> { kind = kind, name = name, version = version, saved = DateTime.UtcNow.ToString("o"), app = Application.version, data = data };
        var existing = Find(kind, name);
        string path = existing != null ? existing.path : Path.Combine(Folder(kind), FileName(name));
        try
        {
            Directory.CreateDirectory(Folder(kind));
            string tmp = path + ".tmp";
            File.WriteAllText(tmp, JsonUtility.ToJson(env, true));
            if (File.Exists(path)) File.Delete(path);
            File.Move(tmp, path);     // a crash mid-write leaves the old file, not half a new one
        }
        catch (Exception e) { Debug.LogWarning($"[LocalSaves] can't save {kind} '{name}' to {path}: {e.Message}"); return false; }
        Touch(kind);
        return true;
    }

    /// <summary>The save's data, or default (none, unreadable, another kind).</summary>
    public static T Load<T>(string kind, string name) where T : class
    {
        var info = Find(kind, name);
        if (info == null) return null;
        try
        {
            var env = JsonUtility.FromJson<Envelope<T>>(info.json ?? File.ReadAllText(info.path));
            if (env == null || env.kind != kind) return null;
            return env.data;
        }
        catch (Exception e) { Debug.LogWarning($"[LocalSaves] can't read {info.path}: {e.Message}"); return null; }
    }

    public static bool Delete(string kind, string name)
    {
        var info = Find(kind, name);
        if (info == null) return false;
        try { File.Delete(info.path); }
        catch (Exception e) { Debug.LogWarning($"[LocalSaves] can't delete {info.path}: {e.Message}"); return false; }
        Touch(kind);
        return true;
    }

    static void Touch(string kind)
    {
        cache.Remove(kind);
        Changed?.Invoke(kind);
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void ResetStatics() { root = null; cache.Clear(); Changed = null; }
}
