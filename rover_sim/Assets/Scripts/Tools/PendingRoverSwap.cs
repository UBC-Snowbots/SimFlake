using System.Collections;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// After a world is started from the title screen (or with <c>--world ... --rover ...</c>), swaps that world's rover for
/// the kind picked there (<see cref="TitleScreen.PendingRover"/>). Waits a frame so the world's rover has started: its
/// GPS frame (per-scene origin, real coordinates on the URC site) carries over to the new one (<see cref="RoverSwap"/>).
/// </summary>
public class PendingRoverSwap : MonoBehaviour
{
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void Hook()
    {
        SceneManager.sceneLoaded += (s, m) =>
        {
            if ((TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) && Object.FindObjectOfType<TitleScreen>() == null)
                new GameObject("Pending rover swap").AddComponent<PendingRoverSwap>();
        };
    }

    IEnumerator Start()
    {
        yield return null;
        int kind = TitleScreen.PendingRover;
        var cat = RoverCatalog.Load();
        GameObject current = null;
        foreach (var mc in FindObjectsOfType<MotorController>()) { current = mc.transform.root.gameObject; break; }
        TitleScreen.PendingRover = -1;
        bool changed = false;
        if (cat != null && current != null && kind >= 0 && kind < cat.rovers.Count && cat.IndexOf(current) != kind)
        {
            var rover = RoverSwap.Swap(current, kind);
            if (rover != null) { current = rover; changed = true; }
        }
        // then what it carries (the arm joins the rover's articulation)
        int config = TitleScreen.PendingConfig;
        TitleScreen.PendingConfig = -1;
        var payload = current != null ? current.GetComponent<RoverPayload>() : null;
        if (config >= 0 && payload != null && (int)payload.configuration != config)
        {
            if (changed) yield return null;     // the new rover's own Awake mounts its default first
            changed |= payload.Apply((RoverPayload.Configuration)config);
        }
        if (changed && SimMenu.Instance != null) SimMenu.Instance.RoverReplaced();
        Destroy(gameObject);
    }
}
