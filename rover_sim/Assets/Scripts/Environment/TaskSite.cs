using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// A world that holds more than one URC task (UrcAutonomySite: AUTONOMY, ASTROBIOLOGY, SERVICING), each with its own C2, rover start
/// and objects. The task is picked on the title screen (TASK row), in Esc > ROVER AND WORLD, by the multiplayer host, or with
/// <c>--task astrobiology</c> / <c>--task servicing</c>; the scene's first task is the default. A task may share the first one's C2
/// (servicing: no <see cref="Task.origin"/>, the scene stays where it is saved).
///
/// In Awake, before any other script of the world starts (execution order -10000), the chosen task:
///   - switches its own objects on and the other tasks' off (<see cref="Task.only"/>),
///   - moves the rovers, the camera and the astronaut to its start (same pose relative to the ground as in the first task),
///   - gives the rovers' GNSS the real coordinates of its start (/gps/fix reports true URC coordinates),
///   - and moves every root object of the scene so its C2 (<see cref="Task.origin"/>) is at the Unity origin. Floats lose
///     precision far from the origin (850 m out: ~0.06 mm, enough for sub-mm faces to z-fight), so each task is centred on
///     its own area, as the saved scene is centred on the first task's (claude/urc-site.md, "Shifted scene").
/// Positions are marker transforms under each task's group, so they move with the scene wherever it is shifted (the builder
/// works in site coordinates). Built by UrcSiteBuilder (BuildTasks); see claude/astrobiology.md and claude/servicing.md.
/// </summary>
[DefaultExecutionOrder(-10000)]
public class TaskSite : MonoBehaviour
{
    [Serializable]
    public class Task
    {
        public string id;                   // "autonomy", "astrobiology", "servicing": what --task and the menus use
        [Tooltip("Becomes the Unity origin when this task is chosen (its C2). None = the scene stays where it is saved.")]
        public Transform origin;
        [Tooltip("Rover start: position on the ground, facing the way the rover leaves.")]
        public Transform roverStart;
        public double latitude, longitude, altitude;     // true WGS 84 coordinates of roverStart (the GNSS origin)
        public Transform astronaut;         // where the world's astronaut waits (none = where it is in the scene)
        public Transform viewCamera;        // the spectator camera's pose (none = moved with the rovers)
        [Tooltip("Active only while this task is chosen.")]
        public GameObject[] only;
    }

    public Task[] tasks;

    /// <summary>The task the next world load picks (--task at start-up, the title's TASK row, the Esc menu, the multiplayer host).
    /// Kept, so reloading the world keeps its task. Null = the scene's first task.</summary>
    public static string Pending;
    /// <summary>The task of the world now loaded ("" when the world has no tasks).</summary>
    public static string Current { get; private set; } = "";
    /// <summary>How far this load moved the scene (Unity = saved scene - Shift).</summary>
    public static Vector3 Shift { get; private set; }

    /// <summary>Tasks per scene, for the menus (the title can't look into a scene that isn't loaded). Ids must match the scene's
    /// <see cref="tasks"/>; the first is the default.</summary>
    public static readonly Dictionary<string, (string id, string label, string blurb)[]> Catalog = new Dictionary<string, (string, string, string)[]>
    {
        ["UrcAutonomySite"] = new[]
        {
            ("autonomy", "AUTONOMY", "Route finding to two AR posts, astronaut assistance (rules 1.e). C2 on the URC staging area; the staged servicing lander."),
            ("astrobiology", "ASTROBIOLOGY", "Pick sites of biological interest within 0.5 km of the C2 (rules 1.b): badlands, a wash, a butte. Sites are not marked."),
            ("servicing", "SERVICING", "Equipment servicing (rules 1.d): the mock lander 90 m south of the autonomy C2. Keyboard, locks, valve, controls work; drawer, panel, hose, cache are static stand-ins."),
        },
    };

    public static (string id, string label, string blurb)[] TasksOf(string scene) =>
        scene != null && Catalog.TryGetValue(scene, out var t) ? t : Array.Empty<(string, string, string)>();

    /// <summary>Index of <paramref name="id"/> in the scene's catalog (0 = the default when unknown).</summary>
    public static int IndexOf(string scene, string id)
    {
        var t = TasksOf(scene);
        for (int i = 0; i < t.Length; i++) if (string.Equals(t[i].id, id, StringComparison.OrdinalIgnoreCase)) return i;
        return 0;
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void Hook()
    {
        if (Pending == null) Pending = Arg("--task");
        // a world without tasks has none current (the Esc menu and the network show it)
        SceneManager.sceneLoaded += (s, m) => { if (FindObjectOfType<TaskSite>() == null) { Current = ""; Shift = Vector3.zero; } };
    }

    void Awake()
    {
        if (tasks == null || tasks.Length == 0) return;
        string want = Pending;
        var t = tasks[0];
        if (!string.IsNullOrEmpty(want))
        {
            var found = Array.Find(tasks, k => string.Equals(k.id, want, StringComparison.OrdinalIgnoreCase));
            if (found != null) t = found;
            else Debug.LogWarning($"[TaskSite] no task '{want}' here (have {string.Join(", ", Array.ConvertAll(tasks, k => k.id))}): {t.id}");
        }
        Current = t.id;

        foreach (var k in tasks) if (k != t && k.only != null) foreach (var g in k.only) if (g != null) g.SetActive(false);
        if (t.only != null) foreach (var g in t.only) if (g != null) g.SetActive(true);

        var scene = gameObject.scene;
        var roots = scene.GetRootGameObjects();
        var first = tasks[0];
        if (t != first && first.roverStart != null && t.roverStart != null)
        {
            // rover start of the first task -> this task's: the same pose relative to the start marker (on the ground, heading)
            Quaternion turn = Quaternion.Euler(0, t.roverStart.eulerAngles.y - first.roverStart.eulerAngles.y, 0);
            Vector3 Map(Vector3 p) => t.roverStart.position + turn * (p - first.roverStart.position);
            foreach (var g in roots)
            {
                bool rover = g.GetComponentInChildren<LocationStuff>(true) != null || g.GetComponentInChildren<MotorController>(true) != null;
                var cam = g.GetComponent<Camera>();
                bool astronaut = g.GetComponent<Actor>() != null;
                if (rover)
                {
                    g.transform.SetPositionAndRotation(Map(g.transform.position), turn * g.transform.rotation);
                    foreach (var gps in g.GetComponentsInChildren<LocationStuff>(true))
                    {
                        gps.startLatitude = t.latitude; gps.startLongitude = t.longitude; gps.startAltitude = t.altitude;
                    }
                }
                else if (astronaut && t.astronaut != null) g.transform.SetPositionAndRotation(t.astronaut.position, t.astronaut.rotation);
                else if (cam != null)
                {
                    if (t.viewCamera != null) g.transform.SetPositionAndRotation(t.viewCamera.position, t.viewCamera.rotation);
                    else g.transform.SetPositionAndRotation(Map(g.transform.position), turn * g.transform.rotation);
                }
            }
        }

        Shift = t.origin != null ? t.origin.position : Vector3.zero;
        if (Shift != Vector3.zero)
        {
            foreach (var g in roots) g.transform.position -= Shift;
            // the only world positions stored in a component (stone-free zones round the task points)
            foreach (var g in roots)
                foreach (var sf in g.GetComponentsInChildren<StoneField>(true))
                    if (sf.clearZones != null)
                        for (int i = 0; i < sf.clearZones.Length; i++) sf.clearZones[i] -= new Vector3(Shift.x, Shift.z, 0);
        }
        Physics.SyncTransforms();
        // the rovers' articulations: teleport the roots to where their transforms now are (no velocity, no joint snap)
        foreach (var g in roots)
            foreach (var ab in g.GetComponentsInChildren<ArticulationBody>(true))
                if (ab.isRoot && ab.isActiveAndEnabled) ab.TeleportRoot(ab.transform.position, ab.transform.rotation);
        Debug.Log(string.Format(CultureInfo.InvariantCulture, "[TaskSite] task {0}: scene shifted by ({1:F1}, {2:F1}, {3:F1}), rover start {4:F7}, {5:F7}, {6:F1} m",
            t.id, Shift.x, Shift.y, Shift.z, t.latitude, t.longitude, t.altitude));
    }

    static string Arg(string name)
    {
        var a = Environment.GetCommandLineArgs();
        for (int i = 0; i < a.Length - 1; i++) if (a[i] == name) return a[i + 1];
        return null;
    }
}
