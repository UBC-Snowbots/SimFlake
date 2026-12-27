using System.Collections;
using System.Collections.Generic;
using UnityEngine;

// SimMenu: the --parkour-shots test (windowed, like --actor-shots). Takes control of the astronaut, checks that the
// gesture (jump, look down, Ctrl x3 in the air) turns parkour mode on and that it doesn't fire when looking ahead,
// measures jump height and sprint speed with and without it, mantles onto 1.2 m and 2.4 m blocks and checks that a 4 m
// wall is refused, then turns the mode off again. Pictures + [ParkourShots] lines; exit 1 if a check fails.
public partial class SimMenu
{
    bool shotsHideHud;   // pictures of the body: no hotbar over the feet

    IEnumerator ParkourShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[ParkourShots] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        Time.captureDeltaTime = 1f / 60f;        // the same on a busy machine
        a.Hotbar.Select(a.Hotbar.items.Count);   // empty hands
        shotsHideHud = true;
        var fails = new List<string>();
        void Check(bool ok, string what) { Debug.Log($"[ParkourShots] {(ok ? "PASS" : "FAIL")} {what}"); if (!ok) fails.Add(what); }
        yield return Wait(1f);

        // runs and jumps start from where the astronaut stands; the blocks go 30 m to the side
        Vector3 home = a.transform.position;
        parkourHome = home;

        // normal jump and run
        float jump0 = 0; yield return MeasureJump(a, h => jump0 = h);
        float run0 = 0; yield return MeasureRun(a, v => run0 = v);
        Debug.Log($"[ParkourShots] normal: jump {jump0:0.00} m, sprint {run0:0.00} m/s");

        // the gesture looking ahead must not fire
        a.scriptPitch = 0;
        yield return JumpAndTap(a, 3);
        Check(!a.Parkour, "3 taps looking ahead leave parkour off");
        // 2 taps looking down: not enough
        a.scriptPitch = 70;
        yield return JumpAndTap(a, 2);
        Check(!a.Parkour, "2 taps looking down leave parkour off");
        a.scriptPitch = 70;
        yield return JumpAndTap(a, 3);
        Check(a.Parkour, "jump + look down + 3 taps turns parkour on");
        a.scriptPitch = 5;
        yield return Wait(0.8f);

        float jump1 = 0; yield return MeasureJump(a, h => jump1 = h);
        float run1 = 0; yield return MeasureRun(a, v => run1 = v);
        Debug.Log($"[ParkourShots] parkour: jump {jump1:0.00} m (set {a.parkourJumpHeight}), sprint {run1:0.00} m/s (set {a.parkourRunSpeed})");
        Check(jump1 > jump0 * 1.8f, $"parkour jumps higher ({jump1:0.00} vs {jump0:0.00} m)");
        Check(run1 > run0 * 1.7f, $"parkour sprints faster ({run1:0.00} vs {run0:0.00} m/s)");

        // sprint pictures: side and front
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        a.thirdPersonDistance = 3.4f; a.thirdPersonOrbit = 90; a.scriptPitch = 5;
        a.Teleport(Ground(home) + Vector3.up * 0.05f, a.Yaw);
        yield return Wait(0.3f);
        a.scriptMove = new Vector2(0, 1); a.scriptRun = true;
        yield return Wait(1.5f);
        // planted feet: how fast a foot moves over the ground while it is down (within 2 cm of its lowest)
        {
            float tSprint = 0;
            var samples = new List<(int foot, Vector3 p, float above, float dt)>();
            for (float t = 0; t < 1.5f; t += Time.deltaTime)
            {
                yield return null;
                for (int k = 0; k < 2; k++) { Vector3 p = a.FootPosition(k == 1); samples.Add((k, p, p.y - Ground(p).y, Time.deltaTime)); }
                tSprint += a.SprintBlend * Time.deltaTime;
            }
            float low = float.MaxValue;
            foreach (var q in samples) low = Mathf.Min(low, q.above);
            float slipDist = 0, slipTime = 0;
            for (int i = 2; i < samples.Count; i++)
            {
                var (k, p, above, dt) = samples[i]; var prev = samples[i - 2];
                if (above > low + 0.02f || prev.above > low + 0.02f) continue;
                Vector3 d = p - prev.p; d.y = 0;
                slipDist += d.magnitude; slipTime += dt;
            }
            float slip = slipTime > 0 ? slipDist / slipTime : -1;
            Debug.Log($"[ParkourShots] sprint: blend {tSprint / 1.5f:0.00}, ankle lowest {low * 100:0.0} cm, feet down {slipTime / 1.5f * 50:0} % of the time per foot, moving {slip:0.00} m/s over the ground while down");
            Check(tSprint / 1.5f > 0.9f, "full speed uses the procedural sprint");
            Check(slip >= 0 && slip < 1.5f, $"stance feet stay planted ({slip:0.00} m/s while down, running at {a.parkourRunSpeed})");
        }
        // one stride in slow motion, from the side and from the front three-quarters
        Time.timeScale = 0.15f;
        shotsHideHud = true; a.thirdPersonDistance = 4.2f; a.scriptPitch = 14;
        foreach (var (orbit, tag) in new[] { (90f, "side"), (140f, "front") })
        {
            a.thirdPersonOrbit = orbit;
            yield return Wait(0.05f);
            float p0 = a.SprintPhase;
            for (int k = 0; k < 8; k++)
            {
                float want = Mathf.Repeat(p0 + k / 8f, 1f);
                while (Mathf.Abs(Mathf.DeltaAngle(a.SprintPhase * 360f, want * 360f)) > 12f) yield return null;
                yield return Grab(dir, $"sprint_{tag}_{k}");
            }
        }
        a.SetView(AstronautController.ViewMode.FirstPerson); a.scriptPitch = 10;
        yield return Wait(0.05f);
        for (int k = 0; k < 2; k++) { yield return Grab(dir, $"fp_sprint_{k}"); yield return Wait(0.06f); }
        a.scriptPitch = 5; a.thirdPersonDistance = 3.4f;
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        Time.timeScale = 1f;
        a.scriptMove = Vector2.zero; a.scriptRun = false;
        yield return Wait(1f);

        // mantles: a block in front, run at it, jump ~1 m before it
        foreach (var (height, expect) in new[] { (1.2f, true), (2.4f, true), (4f, false) })
        {
            Vector3 start = Ground(home + Vector3.Cross(Vector3.up, a.transform.forward) * 30f) + Vector3.up * 0.05f;
            a.Teleport(start, a.Yaw);
            yield return Wait(0.5f);
            start = a.transform.position;
            Vector3 f = a.transform.forward;
            var block = GameObject.CreatePrimitive(PrimitiveType.Cube);
            block.name = $"Parkour test block {height} m";
            float gy = Ground(start + f * 4f).y;
            block.transform.SetPositionAndRotation(new Vector3(start.x, 0, start.z) + f * 5f + Vector3.up * (gy + height / 2 - 0.25f), Quaternion.LookRotation(f));
            block.transform.localScale = new Vector3(3f, height + 0.5f, 2f);
            float top = gy + height;
            Physics.SyncTransforms();
            int before = a.MantleCount;
            a.thirdPersonOrbit = height > 2f ? 60f : 90f; a.thirdPersonDistance = 4f; a.scriptPitch = 5;
            a.scriptMove = new Vector2(0, 1);
            bool jumped = false, shot = false;
            for (float t = 0; t < 3f; t += Time.deltaTime)
            {
                float dist = Vector3.Dot(block.transform.position - f * 1f - a.transform.position, f);
                if (!jumped && dist < 1.1f) { a.scriptJump = true; jumped = true; }
                if (a.Mantling && !shot)
                {
                    // the climb in slow motion
                    Time.timeScale = 0.2f;
                    foreach (float u in new[] { 0.08f, 0.22f, 0.36f, 0.5f, 0.62f, 0.74f, 0.86f, 0.97f })
                    {
                        while (a.Mantling && a.MantleProgress < u) yield return null;
                        if (!a.Mantling) break;
                        yield return Grab(dir, $"mantle_{height:0.0}m_{Mathf.RoundToInt(u * 100):00}");
                    }
                    Time.timeScale = 1f;
                    shot = true;
                }
                if (a.MantleCount > before && t > 0.3f) break;
                yield return null;
            }
            a.scriptMove = Vector2.zero;
            yield return Wait(0.5f);
            float feet = a.transform.position.y;
            bool onTop = Mathf.Abs(feet - top) < 0.2f;
            Debug.Log($"[ParkourShots] block {height} m (top {top:0.00}): mantles {a.MantleCount - before}, last {a.LastMantleHeight:0.00} m, feet at {feet:0.00}, grounded {a.Grounded}");
            if (expect) Check(a.MantleCount > before && onTop && a.Grounded, $"mantles onto the {height} m block");
            else Check(a.MantleCount == before && !onTop, $"doesn't mantle the {height} m wall");
            if (expect && height < 2f)
            {
                a.thirdPersonOrbit = 200; a.thirdPersonDistance = 3f;
                yield return Wait(0.2f);
                yield return Grab(dir, $"tp_on_block_{height:0.0}m");
            }
            Destroy(block);
            yield return null;
        }

        // first person mantle look
        a.SetView(AstronautController.ViewMode.FirstPerson);
        {
            Vector3 start = Ground(home) + Vector3.up * 0.05f;
            a.Teleport(start, a.Yaw);
            yield return Wait(0.5f);
            start = a.transform.position;
            Vector3 f = a.transform.forward;
            var block = GameObject.CreatePrimitive(PrimitiveType.Cube);
            float gy = Ground(start + f * 2.5f).y;
            block.transform.SetPositionAndRotation(new Vector3(start.x, 0, start.z) + f * 3f + Vector3.up * (gy + 0.8f), Quaternion.LookRotation(f));
            block.transform.localScale = new Vector3(3f, 2.1f, 2f);   // top 1.85 m
            Physics.SyncTransforms();
            a.scriptMove = new Vector2(0, 1); a.scriptPitch = 15;
            for (float t = 0; t < 2f && Vector3.Dot(block.transform.position - f - a.transform.position, f) > 0.9f; t += Time.deltaTime) yield return null;
            a.scriptJump = true;
            float waited = 0;
            for (; waited < 1.5f && !a.Mantling; waited += Time.deltaTime) yield return null;
            Debug.Log($"[ParkourShots] first person: mantling {a.Mantling} after {waited:0.00} s, feet {a.transform.position.y - gy:0.00} m above the ground");
            yield return Wait(0.08f);
            yield return Grab(dir, "fp_mantle_a");
            yield return Wait(0.15f);
            yield return Grab(dir, "fp_mantle_b");
            a.scriptMove = Vector2.zero;
            yield return Wait(1f);
            Destroy(block);
        }

        // and off again
        a.Teleport(Ground(home) + Vector3.up * 0.05f, a.Yaw);
        yield return Wait(0.5f);
        a.scriptPitch = 70;
        yield return JumpAndTap(a, 3);
        Check(!a.Parkour, "the gesture again turns parkour off");
        a.scriptPitch = 5;
        yield return Wait(0.8f);
        float run2 = 0; yield return MeasureRun(a, v => run2 = v);
        Check(Mathf.Abs(run2 - run0) < 0.4f, $"sprint back to normal ({run2:0.00} m/s)");

        Debug.Log(fails.Count == 0 ? "[ParkourShots] all passed" : "[ParkourShots] FAILED: " + string.Join("; ", fails));
        Time.captureDeltaTime = 0;
        Application.Quit(fails.Count == 0 ? 0 : 1);
    }

    Vector3 Ground(Vector3 p)
    {
        var hits = Physics.RaycastAll(p + Vector3.up * 50f, Vector3.down, 100f, ~0, QueryTriggerInteraction.Ignore);
        float best = float.NaN;
        foreach (var h in hits)
        {
            if (h.collider is CharacterController || h.collider.attachedRigidbody != null && !h.collider.attachedRigidbody.isKinematic) continue;
            if (h.collider.GetComponentInParent<Actor>() != null) continue;
            if (float.IsNaN(best) || h.point.y > best) best = h.point.y;
        }
        return new Vector3(p.x, float.IsNaN(best) ? p.y : best, p.z);
    }

    IEnumerator JumpAndTap(AstronautController a, int taps)
    {
        while (!a.Grounded) yield return null;
        yield return Wait(0.3f);
        a.scriptJump = true;
        yield return Wait(0.08f);
        for (int i = 0; i < taps; i++)
        {
            a.scriptCrouch = true; yield return Wait(0.04f);
            a.scriptCrouch = false; yield return Wait(0.04f);
        }
        while (!a.Grounded) yield return null;
        yield return Wait(0.2f);
        Debug.Log($"[ParkourShots] jumped, {taps} taps at pitch {a.Pitch:0}: parkour {(a.Parkour ? "on" : "off")}");
    }

    Vector3 parkourHome;

    IEnumerator MeasureJump(AstronautController a, System.Action<float> result)
    {
        a.Teleport(Ground(parkourHome) + Vector3.up * 0.05f, a.Yaw);
        yield return Wait(0.3f);
        while (!a.Grounded) yield return null;
        yield return Wait(0.3f);
        float y0 = a.transform.position.y, peak = y0;
        a.scriptJump = true;
        yield return null;
        for (float t = 0; t < 2.5f; t += Time.deltaTime)
        {
            peak = Mathf.Max(peak, a.transform.position.y);
            if (t > 0.2f && a.Grounded) break;
            yield return null;
        }
        result(peak - y0);
    }

    IEnumerator MeasureRun(AstronautController a, System.Action<float> result)
    {
        a.Teleport(Ground(parkourHome) + Vector3.up * 0.05f, a.Yaw);
        yield return Wait(0.3f);
        a.scriptMove = new Vector2(0, 1); a.scriptRun = true;
        yield return Wait(2f);
        Vector3 p0 = a.transform.position; float t0 = Time.time;
        yield return Wait(1f);
        Vector3 d = a.transform.position - p0; d.y = 0;
        result(d.magnitude / Mathf.Max(Time.time - t0, 1e-3f));
        a.scriptMove = Vector2.zero; a.scriptRun = false;
        yield return Wait(1.2f);
    }
}
