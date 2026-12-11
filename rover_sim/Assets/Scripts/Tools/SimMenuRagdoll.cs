using System.Collections;
using System.Collections.Generic;
using UnityEngine;

// SimMenu: --ragdoll-shots <dir> [--ragdoll-dt 0.15]: going limp (K) and getting up (AstronautLimp.cs). Run -batchmode with
// a GPU, any world. Three falls from where the astronaut stands:
//   back:  standing, limp, a shove on the chest: lands on the back;
//   front: running, limp, a shove on the back: lands face down;
//   shot:  limp, then two pellets in the right thigh from 3 m: the body moves, health drops, it can still get up;
//   dead (last): limp, then a blast to the chest: dead in the ragdoll it lies in (no second one), K does nothing any more.
// Each: a picture lying ("<case>_lying"), then one every dt through the getting up ("<case>_up_<ms>": side | front-left |
// first person), [Ragdoll] lines and checks: lies down within 4 s (hips < 0.45 m over the ground), gets up from the
// expected side, item put away and back, ends standing (controller on, hips 0.75-1.05 m over the ground), walks after
// (> 0.8 m in 1 s). Exit 1 if a check fails.
public partial class SimMenu
{
    IEnumerator RagdollShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        float dt = float.TryParse(Arg("--ragdoll-dt"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var d0) ? d0 : 0.15f;
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[Ragdoll] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        shotsHideHud = true;
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        a.Hotbar.Select(0);
        Time.captureDeltaTime = 1f / 60f;
        var fails = new List<string>();
        void Check(bool ok, string what) { Debug.Log($"[Ragdoll] {(ok ? "PASS" : "FAIL")} {what}"); if (!ok) fails.Add(what); }
        yield return Wait(1f);
        Vector3 home = Ground(a.transform.position);
        float yaw0 = a.Yaw;

        var view = ViewCamera();
        Camera Cam(string n, float fov)
        {
            var c = new GameObject(n).AddComponent<Camera>();
            c.enabled = false; c.fieldOfView = fov; c.nearClipPlane = 0.05f;
            if (view != null) { c.clearFlags = view.clearFlags; c.backgroundColor = view.backgroundColor; }
            return c;
        }
        var side = Cam("Ragdoll side", 50f);
        var front = Cam("Ragdoll front", 50f);
        const int W = 400, H = 300;
        var rt = new RenderTexture(W, H, 24);
        var tex = new Texture2D(W * 3, H, TextureFormat.RGB24, false);
        Vector3 camFwd = Vector3.forward, camRight = Vector3.right;    // fixed per case: the body moves, the cameras don't turn

        IEnumerator Shot(string n)
        {
            yield return new WaitForEndOfFrame();
            Vector3 c = a.HipsPosition + Vector3.up * 0.25f;
            c.y = Mathf.Max(c.y, Ground(c).y + 0.5f);
            side.transform.position = c + camRight * 3.2f + Vector3.up * 0.5f;
            side.transform.LookAt(c);
            front.transform.position = c + camFwd * 2.8f - camRight * 1.4f + Vector3.up * 0.9f;
            front.transform.LookAt(c);
            var cams = new[] { side, front, ViewCamera() };
            for (int k = 0; k < cams.Length; k++)
            {
                var cam = cams[k];
                if (cam == null) continue;
                var prev = cam.targetTexture;
                cam.targetTexture = rt; cam.aspect = (float)W / H; cam.Render(); cam.targetTexture = prev;
                cam.ResetAspect();
                RenderTexture.active = rt;
                tex.ReadPixels(new Rect(0, 0, W, H), k * W, 0);
                RenderTexture.active = null;
            }
            tex.Apply();
            System.IO.File.WriteAllBytes(System.IO.Path.Combine(dir, n + ".png"), tex.EncodeToPNG());
        }

        float HipsUp() { Vector3 h = a.HipsPosition; return h.y - Ground(h).y; }
        bool ItemShown() { var it = a.Hotbar.Current; return it != null && it.WorldModel != null && it.WorldModel.activeInHierarchy; }
        Transform Bone(string n) { foreach (var t in a.GetComponentsInChildren<Transform>()) if (t.name == n) return t; return null; }
        void Shove(Vector3 at, Vector3 impulse) => Ragdoll.Push(a.Health.RagdollBodies, at, impulse);

        IEnumerator Case(string n, bool? expectFaceUp, System.Func<IEnumerator> fall)
        {
            Debug.Log($"[Ragdoll] ---- {n}");
            a.Teleport(home + Vector3.up * 0.05f, yaw0);
            a.SetView(AstronautController.ViewMode.FirstPerson);
            a.scriptPitch = 5; a.scriptMove = Vector2.zero; a.scriptRun = false;
            camFwd = a.transform.forward; camRight = a.transform.right;
            yield return Wait(0.6f);
            bool hadItem = ItemShown();
            yield return fall();
            Check(a.LimpNow == AstronautController.LimpState.Limp, $"{n}: limp");
            Check(!hadItem || !ItemShown(), $"{n}: the item in hand is put away");
            yield return Wait(0.3f); yield return Shot(n + "_falling");
            float t0 = Time.time; bool lay = false;
            while (Time.time - t0 < 4f) { if (Time.time - t0 > 1f && HipsUp() < 0.45f && a.LimpSpeed < 0.5f) { lay = true; break; } yield return null; }
            Check(lay, $"{n}: lies down (hips {HipsUp():0.00} m over the ground, moving {a.LimpSpeed:0.00} m/s, after {Time.time - t0:0.0} s)");
            yield return Shot(n + "_lying");
            if (n == "back")
            {
                // the camera that orbits the body (V while limp)
                a.SetView(AstronautController.ViewMode.ThirdPerson);
                yield return Wait(0.2f); yield return Shot(n + "_lying_third_person");
                a.SetView(AstronautController.ViewMode.FirstPerson);
            }
            if (n == "shot")
            {
                // two pellets into the right thigh from 3 m: they must find the leg of a body lying away from its root
                var up = Bone("UpperLeg.R"); var lo = Bone("LowerLeg.R");
                Vector3 thigh = (up.position + lo.position) * 0.5f;
                Vector3 from = thigh + (camRight * 2f + Vector3.up * 2.2f).normalized * 3f;
                var pos = new List<Vector3>(); foreach (var rb in a.Health.RagdollBodies) pos.Add(rb.position);
                float hp = a.Health.Health;
                var spec = new ShotgunItem.BlastSpec { pellets = 2, spreadDeg = 0.2f, pelletDamage = 25f, fullDamageRange = 10f, range = 50f, pelletImpulse = 6f };
                string what = ShotgunItem.Blast(from, (thigh - from).normalized, 1234, spec, null, "test", true);
                Debug.Log($"[Ragdoll] shot: {what}");
                yield return Wait(0.3f);
                float moved = 0; for (int i = 0; i < pos.Count; i++) moved = Mathf.Max(moved, Vector3.Distance(pos[i], a.Health.RagdollBodies[i].position));
                Check(a.Health.Health < hp - 10f && !a.Dead, $"{n}: the pellets hurt the limp body ({hp:0} -> {a.Health.Health:0} hp)");
                Check(moved > 0.003f, $"{n}: the pellets moved it ({moved * 1000:0} mm)");
                yield return Wait(1.5f);
            }
            a.GetUp();
            t0 = Time.time;
            while (a.LimpNow == AstronautController.LimpState.Limp && Time.time - t0 < 4f) yield return null;
            Check(a.LimpNow == AstronautController.LimpState.GettingUp, $"{n}: starts getting up ({Time.time - t0:0.00} s after K)");
            if (expectFaceUp.HasValue) Check(a.GetUpFaceUp == expectFaceUp.Value, $"{n}: gets up {(a.GetUpFaceUp ? "from the back" : "from face down")}");
            int k = 0; float g0 = Time.time;
            while (a.IsLimp && Time.time - g0 < 6f)
            {
                float t = Time.time - g0;
                if (t >= k * dt - 1e-4f) { yield return Shot($"{n}_up_{Mathf.RoundToInt(k * dt * 1000):0000}"); k++; }
                else yield return null;
            }
            yield return Wait(0.3f);
            yield return Shot(n + "_up_end");
            Check(!a.IsLimp, $"{n}: up in {Time.time - g0:0.00} s");
            float hh = HipsUp();
            Check(hh > 0.75f && hh < 1.05f, $"{n}: standing (hips {hh:0.00} m over the ground)");
            Check(!hadItem || ItemShown(), $"{n}: the item is back in hand");
            Vector3 p0 = a.transform.position;
            a.scriptMove = new Vector2(0, 1);
            yield return Wait(1f);
            a.scriptMove = Vector2.zero;
            float walked = Vector3.ProjectOnPlane(a.transform.position - p0, Vector3.up).magnitude;
            Check(walked > 0.8f, $"{n}: walks after ({walked:0.00} m in 1 s)");
        }

        yield return Case("back", true, () => Fall(a, false, Shove));
        yield return Case("front", false, () => Fall(a, true, Shove));
        yield return Case("shot", null, () => Fall(a, false, Shove));

        // killed while limp
        Debug.Log("[Ragdoll] ---- dead");
        a.Teleport(home + Vector3.up * 0.05f, yaw0);
        yield return Wait(0.6f);
        a.GoLimp();
        yield return Wait(2f);
        int bodies = a.Health.RagdollBodies.Count, colliders = a.GetComponentsInChildren<Collider>(true).Length;
        {
            var ch = Bone("Chest");
            Vector3 from = ch.position + (camRight * 2f + Vector3.up * 2.5f).normalized * 3f;
            var spec = new ShotgunItem.BlastSpec { pellets = 9, spreadDeg = 1f, pelletDamage = 25f, fullDamageRange = 10f, range = 50f, pelletImpulse = 1.2f };
            Debug.Log($"[Ragdoll] shot: {ShotgunItem.Blast(from, (ch.position - from).normalized, 99, spec, null, "test", true)}");
        }
        yield return Wait(0.5f);
        Check(a.Dead, "dead: a chest blast kills a limp body");
        int colliders2 = a.GetComponentsInChildren<Collider>(true).Length;
        Check(a.Health.RagdollBodies.Count == bodies && colliders2 == colliders, $"dead: in the same ragdoll ({a.Health.RagdollBodies.Count} bodies, {colliders2} colliders; were {bodies}, {colliders})");
        Check(!a.IsLimp && !a.GoLimp() && !a.GetUp(), "dead: K does nothing");
        yield return Wait(1f);
        yield return Shot("dead_lying");

        Time.captureDeltaTime = 0;
        Debug.Log(fails.Count == 0 ? "[Ragdoll] all passed" : "[Ragdoll] FAILED: " + string.Join("; ", fails));
        Application.Quit(fails.Count == 0 ? 0 : 1);
    }

    // Standing (shoved back) or running (shoved forward), then limp.
    IEnumerator Fall(AstronautController a, bool running, System.Action<Vector3, Vector3> shove)
    {
        if (running)
        {
            a.scriptMove = new Vector2(0, 1); a.scriptRun = true;
            yield return Wait(1.2f);
            a.scriptMove = Vector2.zero; a.scriptRun = false;
        }
        a.GoLimp();
        Vector3 chest = a.HeadBone != null ? Vector3.Lerp(a.HipsPosition, a.HeadBone.position, 0.6f) : a.HipsPosition + Vector3.up * 0.4f;
        shove(chest, (running ? 1f : -1f) * a.transform.forward * 45f);
        yield return null;
    }
}
