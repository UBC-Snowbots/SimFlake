using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>
/// Builds the SimFlake launcher (see <c>claude/players.md</c>, "Launcher") for Linux, Windows and macOS:
///   Unity -batchmode -nographics -projectPath launcher -executeMethod LauncherBuild.BuildAll -out-dir &lt;dir&gt; -logFile -
/// -> &lt;dir&gt;/Linux/SimFlake.x86_64, &lt;dir&gt;/Windows/SimFlake.exe, &lt;dir&gt;/macOS/SimFlake.app (tools/build_launcher.sh zips them).
/// The scene and player settings are made here (generated, not hand-edited).
/// </summary>
public static class LauncherBuild
{
    const string ScenePath = "Assets/Launcher.unity";

    static readonly (BuildTarget target, string dir, string file)[] Platforms =
    {
        (BuildTarget.StandaloneWindows64, "Windows", "SimFlake.exe"),
        (BuildTarget.StandaloneOSX, "macOS", "SimFlake.app"),
        (BuildTarget.StandaloneLinux64, "Linux", "SimFlake.x86_64"),
    };

    [MenuItem("Launcher/Make Scene and Settings")]
    public static void Setup()
    {
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        var cam = new GameObject("Camera").AddComponent<Camera>();
        cam.clearFlags = CameraClearFlags.SolidColor;
        cam.backgroundColor = new Color32(0x0d, 0x14, 0x16, 0xff);
        cam.cullingMask = 0;
        new GameObject("Launcher").AddComponent<Launcher>();
        EditorSceneManager.SaveScene(scene, ScenePath);
        EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };

        PlayerSettings.companyName = "UBC Snowbots";
        PlayerSettings.productName = "SimFlake Launcher";
        PlayerSettings.fullScreenMode = FullScreenMode.Windowed;
        PlayerSettings.defaultScreenWidth = 780;
        PlayerSettings.defaultScreenHeight = 440;
        PlayerSettings.defaultIsNativeResolution = false;
        PlayerSettings.resizableWindow = false;
        PlayerSettings.runInBackground = true;              // downloads go on when the window is in the background
        PlayerSettings.visibleInBackground = true;
        PlayerSettings.usePlayerLog = true;
        PlayerSettings.SetApiCompatibilityLevel(BuildTargetGroup.Standalone, ApiCompatibilityLevel.NET_Unity_4_8);
        PlayerSettings.SetScriptingBackend(BuildTargetGroup.Standalone, ScriptingImplementation.Mono2x);
        QualitySettings.vSyncCount = 1;
        AssetDatabase.SaveAssets();
        Debug.Log("[Launcher] scene and settings made");
    }

    public static void BuildAll()
    {
        string outDir = Arg("-out-dir") ?? "Builds";
        Setup();
        bool ok = true;
        foreach (var p in Platforms)
        {
            if (!BuildPipeline.IsBuildTargetSupported(BuildTargetGroup.Standalone, p.target)) { Debug.LogError($"[Launcher] {p.target} build support isn't installed"); ok = false; continue; }
            if (p.target == BuildTarget.StandaloneOSX) SetMacUniversal();
            string path = Path.Combine(outDir, p.dir, p.file);
            if (Directory.Exists(Path.Combine(outDir, p.dir))) Directory.Delete(Path.Combine(outDir, p.dir), true);
            Directory.CreateDirectory(Path.Combine(outDir, p.dir));
            var report = BuildPipeline.BuildPlayer(new BuildPlayerOptions
            {
                scenes = new[] { ScenePath }, locationPathName = path, target = p.target, targetGroup = BuildTargetGroup.Standalone,
                options = BuildOptions.None,
            });
            Debug.Log($"[Launcher] Build {p.target} {report.summary.result}: {report.summary.totalSize / 1e6:F0} MB -> {path}");
            ok &= report.summary.result == BuildResult.Succeeded;
        }
        if (EditorUserBuildSettings.activeBuildTarget != BuildTarget.StandaloneLinux64)
            EditorUserBuildSettings.SwitchActiveBuildTarget(BuildTargetGroup.Standalone, BuildTarget.StandaloneLinux64);
        if (Application.isBatchMode) EditorApplication.Exit(ok ? 0 : 1);
    }

    /// <summary>Universal macOS app (Intel + Apple Silicon); set by reflection so this compiles without the Mac module.</summary>
    static void SetMacUniversal()
    {
        var t = AppDomain.CurrentDomain.GetAssemblies()
            .Select(a => a.GetType("UnityEditor.OSXStandalone.UserBuildSettings", false)).FirstOrDefault(x => x != null);
        var prop = t?.GetProperty("architecture", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Static);
        if (prop == null) { Debug.LogWarning("[Launcher] can't set the macOS architecture"); return; }
        try { prop.SetValue(null, Enum.Parse(prop.PropertyType, "x64ARM64")); }
        catch (Exception e) { Debug.LogWarning("[Launcher] can't set the macOS architecture: " + e.Message); }
    }

    static string Arg(string name)
    {
        var a = Environment.GetCommandLineArgs();
        for (int i = 0; i < a.Length - 1; i++) if (a[i] == name) return a[i + 1];
        return null;
    }
}
