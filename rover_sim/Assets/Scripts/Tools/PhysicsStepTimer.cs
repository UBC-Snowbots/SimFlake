using System.Diagnostics;
using UnityEngine;

/// <summary>
/// Tests: how long PhysX takes per physics step, from the end of the last script's FixedUpdate to the first coroutine that waited for the step
/// (so with the collision callbacks). Works in release players, which have no profiler markers. <see cref="Force"/> holds an
/// articulation's solver iterations at given values, for comparisons.
/// </summary>
[AddComponentMenu(""), DefaultExecutionOrder(32000)]
public class PhysicsStepTimer : MonoBehaviour
{
    public ArticulationBody root;
    public Vector2Int Force;            // 0 = leave them
    public readonly System.Collections.Generic.List<float> ms = new System.Collections.Generic.List<float>();
    long t0;

    void FixedUpdate()
    {
        if (Force.x > 0 && root != null) { root.solverIterations = Force.x; root.solverVelocityIterations = Force.y; }
        t0 = Stopwatch.GetTimestamp();
    }

    System.Collections.IEnumerator Start()
    {
        for (var wait = new WaitForFixedUpdate(); ;) { yield return wait; if (t0 != 0) ms.Add((Stopwatch.GetTimestamp() - t0) * 1000f / Stopwatch.Frequency); }
    }

    public static float Median(System.Collections.Generic.List<float> l) { if (l.Count == 0) return 0; var s = l.ToArray(); System.Array.Sort(s); return s[s.Length / 2]; }
}
