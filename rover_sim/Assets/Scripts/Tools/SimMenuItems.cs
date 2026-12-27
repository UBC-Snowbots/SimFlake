using System.Collections;
using System.Collections.Generic;
using UnityEngine;

// SimMenu: the --item-shots test (windowed, like --actor-shots). Close-ups of the hand-held items: the command device
// in first person (its screen must say the command), while sending and changing command, and from the side; the sign
// raised and lowered in slow motion from the side and the front, held while walking, in first person. Every frame
// while the sign is in hand it checks that no part of either hand is inside the board (finger joints and the bones
// between them, with the finger's thickness). [ItemShots] PASS/FAIL lines; exit 1 if a check fails.
public partial class SimMenu
{
    IEnumerator ItemShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[ItemShots] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        yield return null;
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();      // brought in just now
        shotsHideHud = true;
        var fails = new List<string>();
        void Check(bool ok, string what) { Debug.Log($"[ItemShots] {(ok ? "PASS" : "FAIL")} {what}"); if (!ok) fails.Add(what); }
        int Slot<T>() where T : ActorItem { for (int i = 0; i < a.Hotbar.items.Count; i++) if (a.Hotbar.items[i] is T) return i; return -1; }

        // ---- command device
        int dev = Slot<CommandDeviceItem>();
        Check(dev >= 0, "astronaut carries the command device");
        if (dev >= 0)
        {
            a.Hotbar.Select(dev);
            var d = (CommandDeviceItem)a.Hotbar.Current;
            a.SetView(AstronautController.ViewMode.FirstPerson);
            a.scriptPitch = 0;
            yield return Wait(1.2f);
            yield return Grab(dir, "device_fp_ahead");
            a.scriptPitch = 30;
            yield return Wait(0.6f);
            yield return Grab(dir, "device_fp_down30");
            a.scriptPitch = 45;
            yield return Wait(0.6f);
            yield return Grab(dir, "device_fp_down45");
            a.scriptPitch = -25;
            yield return Wait(0.6f);
            yield return Grab(dir, "device_fp_up25");
            a.scriptPitch = 10;
            yield return Wait(0.6f);
            d.Secondary();
            yield return Wait(0.15f);
            yield return Grab(dir, "device_fp_next_command");
            yield return Wait(0.6f);
            d.Primary();
            yield return Wait(0.08f);
            yield return Grab(dir, "device_fp_send_press");
            yield return Wait(0.25f);
            yield return Grab(dir, "device_fp_sent");
            yield return Wait(1.2f);
            yield return Grab(dir, "device_fp_after");
            a.scriptMove = new Vector2(0, 1);
            yield return Wait(1.0f);
            yield return Grab(dir, "device_fp_walking");
            a.scriptMove = Vector2.zero;

            a.SetView(AstronautController.ViewMode.ThirdPerson);
            a.scriptPitch = 10; a.thirdPersonOrbit = 110; a.thirdPersonDistance = 1.3f;
            yield return Wait(0.8f);
            a.logArms = true; yield return null; a.logArms = false;
            yield return Grab(dir, "device_tp_side");
            a.thirdPersonOrbit = 160; a.thirdPersonDistance = 1.6f;
            yield return Wait(0.3f);
            yield return Grab(dir, "device_tp_front");
            a.thirdPersonOrbit = 20; a.thirdPersonDistance = 0.9f; a.scriptPitch = 25;
            yield return Wait(0.3f);
            yield return Grab(dir, "device_tp_over_shoulder");
        }

        // ---- sign
        int sg = Slot<SignItem>();
        Check(sg >= 0, "astronaut carries the sign");
        if (sg >= 0)
        {
            a.SetView(AstronautController.ViewMode.ThirdPerson);
            a.scriptPitch = 5; a.thirdPersonOrbit = 100; a.thirdPersonDistance = 2.2f;
            a.Hotbar.Select(sg);
            var s = (SignItem)a.Hotbar.Current;
            float worst = 0; string worstAt = "";
            void Probe(string when)
            {
                float depth = HandInBoard(a, s, out string bone);
                if (depth > worst) { worst = depth; worstAt = $"{when}: {bone}"; }
            }
            for (float t = 0; t < 1.2f; t += Time.deltaTime) { Probe($"lowered, {t:0.00} s after taking it out"); yield return null; }
            yield return Grab(dir, "sign_tp_side_lowered");

            // raise in slow motion, pictures along the way
            Time.timeScale = 0.2f;
            s.Primary();
            for (int k = 0; k < 6; k++)
            {
                for (float t = 0; t < 0.07f; t += Time.deltaTime) { Probe($"raising {k}"); yield return null; }
                yield return Grab(dir, $"sign_tp_side_raise_{k}");
            }
            Time.timeScale = 1f;
            for (float t = 0; t < 0.8f; t += Time.deltaTime) { Probe("raised"); yield return null; }
            yield return Grab(dir, "sign_tp_side_raised");
            a.thirdPersonOrbit = 165; a.thirdPersonDistance = 2.0f;
            yield return Wait(0.3f);
            yield return Grab(dir, "sign_tp_front_raised");
            a.thirdPersonOrbit = 140; a.thirdPersonDistance = 1.1f; a.scriptPitch = 10;
            yield return Wait(0.3f);
            yield return Grab(dir, "sign_tp_close_raised");
            a.thirdPersonOrbit = 30; a.thirdPersonDistance = 1.0f; a.scriptPitch = 15;
            yield return Wait(0.3f);
            yield return Grab(dir, "sign_tp_behind_raised");
            a.thirdPersonOrbit = 160; a.thirdPersonDistance = 2.4f; a.scriptPitch = 5;
            a.scriptMove = new Vector2(0, 1);
            for (float t = 0; t < 1.5f; t += Time.deltaTime) { Probe("raised, walking"); yield return null; }
            yield return Grab(dir, "sign_tp_front_walking");
            a.scriptMove = Vector2.zero;
            a.SetView(AstronautController.ViewMode.FirstPerson); a.scriptPitch = 15;
            for (float t = 0; t < 0.6f; t += Time.deltaTime) { Probe("raised, first person"); yield return null; }
            yield return Grab(dir, "sign_fp_raised");
            s.Secondary();
            a.scriptPitch = 40;
            for (float t = 0; t < 0.4f; t += Time.deltaTime) { yield return null; }
            yield return Grab(dir, "sign_fp_raised_down40");
            for (float t = 0; t < 1.2f; t += Time.deltaTime) { if (t > 0.9f) Probe("after the sheet"); yield return null; }

            a.SetView(AstronautController.ViewMode.ThirdPerson);
            a.scriptPitch = 5; a.thirdPersonOrbit = 100; a.thirdPersonDistance = 2.2f;
            yield return Wait(0.3f);
            Time.timeScale = 0.2f;
            s.Primary();
            for (int k = 0; k < 4; k++)
            {
                for (float t = 0; t < 0.09f; t += Time.deltaTime) { Probe($"lowering {k}"); yield return null; }
                yield return Grab(dir, $"sign_tp_side_lower_{k}");
            }
            Time.timeScale = 1f;
            for (float t = 0; t < 0.8f; t += Time.deltaTime) { Probe("lowered again"); yield return null; }
            Debug.Log($"[ItemShots] deepest hand point inside the board: {worst * 1000:0.0} mm ({worstAt})");
            Check(worst < 0.004f, "hands stay out of the sign board");
        }

        Time.timeScale = 1f;
        shotsHideHud = false;
        Debug.Log($"[ItemShots] {(fails.Count == 0 ? "all passed" : fails.Count + " failed: " + string.Join("; ", fails))}, shots in {dir}");
        Application.Quit(fails.Count == 0 ? 0 : 1);
    }

    // How far (m) the hands reach into the sign's board: joints and points along the bones between them, each a
    // sphere of finger thickness, against the board's box. 0 = clear.
    static float HandInBoard(AstronautController a, SignItem s, out string where)
    {
        where = "";
        var board = s.BoardTransform;
        if (board == null || !board.gameObject.activeInHierarchy) return 0;
        Vector3 half = new Vector3(s.boardSize / 2, s.boardSize / 2, 0.005f);
        const float radius = 0.008f;   // half a finger
        float worst = 0;
        foreach (bool right in new[] { true, false })
        {
            foreach (var b in a.HandBones(right))
            {
                // sample the bone from its parent (wrist -> finger roots, joint -> joint)
                var from = b.parent != null ? b.parent.position : b.position;
                for (int k = 0; k <= 4; k++)
                {
                    Vector3 p = board.InverseTransformPoint(Vector3.Lerp(from, b.position, k / 4f));
                    Vector3 d = new Vector3(half.x - Mathf.Abs(p.x), half.y - Mathf.Abs(p.y), half.z - Mathf.Abs(p.z)) + Vector3.one * radius;
                    float inside = Mathf.Min(d.x, Mathf.Min(d.y, d.z));
                    if (inside > worst) { worst = inside; where = $"{(right ? "right" : "left")} {b.name}"; }
                }
            }
        }
        return worst;
    }
}
