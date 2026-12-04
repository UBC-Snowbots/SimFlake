using System;
using UnityEngine;

/// <summary>
/// The physics rate (fixed steps per simulated second) for everything: rover, arm, props, soil. Independent of the soil
/// quality (until 2026-12-03 soil ULTRA forced 400 Hz). 200 Hz (5 ms) is the project setting and what the drivetrain, soil
/// and arm were tuned and tested at; the others are there to try. Chosen in Esc > SOIL > PHYSICS RATE or with
/// <c>--physics-hz &lt;n&gt;</c>. Time.fixedDeltaTime is global, so it carries over world loads. The ADVANCED page's "Physics step
/// (ms)" sets the same value freely (then <see cref="Hz"/> may be none of <see cref="Options"/>).
/// ROS publishers run on their own timers (IMU, odometry, arm feedback 50 Hz), so topic rates don't change with it.
/// </summary>
public static class PhysicsRate
{
    public static readonly int[] Options = { 50, 100, 200, 300, 400, 500 };
    public const int Default = 200;

    /// <summary>Current rate, from Time.fixedDeltaTime (rounded).</summary>
    public static int Hz => Mathf.RoundToInt(1f / Mathf.Max(Time.fixedDeltaTime, 1e-5f));

    public static void Set(int hz)
    {
        hz = Mathf.Clamp(hz, 10, 2000);
        if (hz == Hz) return;
        Time.fixedDeltaTime = 1f / hz;
        Debug.Log($"[Physics] rate {hz} Hz ({1000f / hz:0.##} ms steps)");
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void FromCommandLine()
    {
        var a = Environment.GetCommandLineArgs();
        int i = Array.IndexOf(a, "--physics-hz");
        if (i >= 0 && i + 1 < a.Length && int.TryParse(a[i + 1], out int hz) && hz > 0) Set(hz);
    }
}
