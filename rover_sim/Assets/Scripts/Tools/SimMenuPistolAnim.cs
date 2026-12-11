using UnityEngine;

// SimMenu: --pistol-anim <dir> [--pistol-anim-dt 0.1] [--pistol-anim-only rack,mag_insert,...] [--pistol-anim-fov 80]
// [--pistol-anim-pitch 4 (deg, + = down)] [--pistol-anim-parkour] [--character-save <look.json>]: the M1911A1's hand and gun
// animations, for looking at them. Every dt of game time (60 fps underneath) one picture of three views side by side: first
// person | close from the right | from the front left (both fixed to the body), over close on the gun's right side | its
// left side | from above (fixed to the gun: how the hands sit on it).
// Files <dir>/<seq>_<ms>.png; tools/pistol_anim_sheet.sh <dir> makes one contact sheet per sequence. No checks (that is
// --pistol-shots). Run -batchmode with a GPU, any rover scene.
public partial class SimMenu
{
    System.Collections.IEnumerator PistolAnim(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        float dt = float.TryParse(Arg("--pistol-anim-dt"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var d) ? d : 0.1f;
        string only = Arg("--pistol-anim-only");
        bool Want(string seq) => only == null || System.Array.IndexOf(only.Split(','), seq) >= 0;
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[PistolAnim] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        yield return null;
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        GiveGun(a, PistolItem.Label);
        yield return null;
        var gun = a.Hotbar.Current as PistolItem;
        if (gun == null) { Debug.LogError("[PistolAnim] no pistol"); Application.Quit(1); yield break; }
        {
            Vector3 p = a.transform.position - a.transform.right * 4f;
            if (Physics.Raycast(p + Vector3.up * 20, Vector3.down, out var g, 60f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) p.y = g.point.y + 0.05f;
            float yaw = a.Yaw;
            var sun = System.Linq.Enumerable.FirstOrDefault(System.Linq.Enumerable.OrderByDescending(
                System.Linq.Enumerable.Where(FindObjectsOfType<Light>(), l => l.type == LightType.Directional), l => l.intensity));
            if (sun != null) { Vector3 toSun = -sun.transform.forward; toSun.y = 0; if (toSun.sqrMagnitude > 1e-4f) yaw = Quaternion.LookRotation(toSun).eulerAngles.y - 50f; }
            a.Teleport(p, yaw);
        }
        a.scriptPitch = float.TryParse(Arg("--pistol-anim-pitch"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var pitch0) ? pitch0 : 4;
        if (System.Array.IndexOf(System.Environment.GetCommandLineArgs(), "--pistol-anim-parkour") >= 0) a.SetParkour(true);
        a.SetView(AstronautController.ViewMode.FirstPerson);
        gun.steady = true;
        Time.captureDeltaTime = 1f / 60f;
        yield return Wait(1.5f);
        {
            // hand size, for fitting grips: wrist to each joint (m)
            var sb = new System.Text.StringBuilder("[PistolAnim] right hand:");
            Transform w = null;
            foreach (var b in a.HandBones(true)) { if (w == null) { w = b; continue; } sb.Append($" {b.name} {Vector3.Distance(w.position, b.position) * 1000:0}"); }
            Debug.Log(sb.ToString());
        }

        var view = ViewCamera();
        Camera Cam(string name, float fov)
        {
            var c = new GameObject(name).AddComponent<Camera>();
            c.enabled = false; c.fieldOfView = fov; c.nearClipPlane = 0.02f;
            if (view != null) { c.clearFlags = view.clearFlags; c.backgroundColor = view.backgroundColor; }
            return c;
        }
        var side = Cam("Pistol anim side", 34f);
        var front = Cam("Pistol anim front", 38f);
        var close = Cam("Pistol anim close", 40f);
        var closeL = Cam("Pistol anim close left", 40f);
        var closeT = Cam("Pistol anim close top", 40f);
        const int W = 400, H = 300;
        var rt = new RenderTexture(W, H, 24);
        var tex = new Texture2D(W * 3, H * 2, TextureFormat.RGB24, false);

        void PlaceCams()
        {
            // fixed to the body (not the gun): centred between the ready and the work poses
            var t = a.transform;
            Vector3 c = a.Look.TransformPoint(new Vector3(0.03f, -0.13f, 0.34f));
            side.transform.position = c + t.right * 0.75f + t.forward * 0.05f + Vector3.up * 0.04f;
            side.transform.LookAt(c);
            front.transform.position = c + t.forward * 0.62f - t.right * 0.42f + Vector3.up * 0.2f;
            front.transform.LookAt(c);
            // fixed to the gun: 0.36 m off its right side, a little above and behind (the gun stays still, the hands move on it)
            if (gun.WorldModel != null)
            {
                var m = gun.WorldModel.transform;
                Vector3 g = m.TransformPoint(new Vector3(0, 0.03f, 0.04f));
                close.transform.position = g + m.TransformDirection(new Vector3(0.34f, 0.08f, -0.06f));
                close.transform.LookAt(g, m.up);
                closeL.transform.position = g + m.TransformDirection(new Vector3(-0.34f, 0.08f, -0.06f));
                closeL.transform.LookAt(g, m.up);
                closeT.transform.position = g + m.TransformDirection(new Vector3(0.05f, 0.36f, -0.12f));
                closeT.transform.LookAt(g, m.forward);
            }
        }

        // --pistol-anim-fov <deg>: also a big first-person picture <name>_fp.png at that field of view (what a player with a
        // wide view sees: near arms stretch towards the edges)
        float bigFov = float.TryParse(Arg("--pistol-anim-fov"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var bf) ? bf : 0f;
        System.Collections.IEnumerator Shot(string name)
        {
            yield return new WaitForEndOfFrame();
            PlaceCams();
            if (bigFov > 0 && ViewCamera() != null)
            {
                var vc = ViewCamera();
                float fov0 = vc.fieldOfView;
                var big = RenderTexture.GetTemporary(1200, 790, 24);
                var bt = new Texture2D(1200, 790, TextureFormat.RGB24, false);
                vc.fieldOfView = bigFov; vc.targetTexture = big; vc.aspect = 1200f / 790f; vc.Render(); vc.targetTexture = null; vc.ResetAspect(); vc.fieldOfView = fov0;
                RenderTexture.active = big; bt.ReadPixels(new Rect(0, 0, 1200, 790), 0, 0); bt.Apply(); RenderTexture.active = null;
                System.IO.File.WriteAllBytes(System.IO.Path.Combine(dir, name + "_fp.png"), bt.EncodeToPNG());
                RenderTexture.ReleaseTemporary(big); Destroy(bt);
            }
            var cams = new[] { ViewCamera(), side, front, close, closeL, closeT };
            for (int k = 0; k < 6; k++)
            {
                if (cams[k] == null) continue;
                var prevTarget = cams[k].targetTexture;
                float prevAspect = cams[k].aspect;
                cams[k].targetTexture = rt; cams[k].aspect = (float)W / H; cams[k].Render(); cams[k].targetTexture = prevTarget;
                if (cams[k] == ViewCamera()) cams[k].ResetAspect();
                RenderTexture.active = rt;
                tex.ReadPixels(new Rect(0, 0, W, H), (k % 3) * W, k < 3 ? H : 0);
                RenderTexture.active = null;
            }
            tex.Apply();
            System.IO.File.WriteAllBytes(System.IO.Path.Combine(dir, name + ".png"), tex.EncodeToPNG());
            // how far each wrist is from where the gun wants it (the arm couldn't reach / bend that far: the hand is off the gun)
            float Miss(bool right, Vector3 target) { foreach (var b in a.HandBones(right)) return Vector3.Distance(b.position, target) * 1000; return 0; }
            float mr = Miss(true, gun.LastWristTargets.right), ml = Miss(false, gun.LastWristTargets.left);
            Debug.Log($"[PistolAnim] {name}: wrist off target R {mr:0} mm, L {ml:0} mm{(mr > 15 || ml > 15 ? "  <-- HAND OFF" : "")}");
        }

        // run a sequence: `start` once, then a picture every dt for `seconds` (game time), `during(t)` each frame
        System.Collections.IEnumerator Seq(string seq, float seconds, System.Action start, System.Action<float> during = null)
        {
            if (!Want(seq)) yield break;
            Debug.Log($"[PistolAnim] {seq}");
            start?.Invoke();
            float t0 = Time.time;
            int k = 0;
            while (true)
            {
                float t = Time.time - t0;
                during?.Invoke(t);
                if (t >= k * dt - 1e-4f) { yield return Shot($"{seq}_{Mathf.RoundToInt(k * dt * 1000):0000}"); k++; }
                else yield return null;
                if (k * dt > seconds + 1e-4f) break;
            }
        }
        System.Collections.IEnumerator Settle(float s) { float t0 = Time.time; while (Time.time - t0 < s) yield return null; }

        if (gun.Safe) { gun.ToggleSafety(); yield return Settle(0.4f); }
        yield return Seq("a_ready", 0.2f, null);
        a.logArms = true; yield return null; yield return null; a.logArms = false;
        yield return Seq("b_aim_in", 0.5f, () => gun.aiming = true);
        a.logArms = true; yield return null; yield return null; a.logArms = false;
        yield return Seq("c_shot_aimed", 0.5f, () => gun.PullTrigger());
        gun.aiming = false; yield return Settle(0.5f);
        yield return Seq("d_shot_ready", 0.5f, () => gun.PullTrigger());
        yield return Settle(0.3f);
        yield return Seq("e_safety", 0.4f, () => gun.ToggleSafety());
        yield return Settle(0.2f); if (gun.Safe) { gun.ToggleSafety(); yield return Settle(0.4f); }
        yield return Seq("f_rack_tap", 0.8f, () => { gun.rackHeld = false; gun.Reload(); });
        yield return Settle(0.3f);
        yield return Seq("g_rack_hold", 1.1f, () => { gun.rackHeld = true; gun.Reload(); }, t => { if (t > 0.6f) gun.rackHeld = false; });
        gun.rackHeld = false; yield return Settle(0.4f);
        yield return Seq("h_mag_drop", 0.6f, () => gun.MagRelease());
        yield return Settle(0.3f);
        yield return Seq("i_mag_insert", 1.5f, () => gun.InsertMag());
        yield return Settle(0.3f);
        // lock it open by hand for the slide stop
        gun.rackHeld = true; gun.Reload(); yield return Settle(0.35f); gun.SlideStop(); yield return Settle(0.1f); gun.rackHeld = false; yield return Settle(0.5f);
        yield return Seq("j_slide_stop", 0.6f, () => gun.SlideStop());
        yield return Settle(0.3f);
        yield return Seq("k_decock", 1.0f, () => gun.Hammer());
        yield return Settle(0.3f);
        yield return Seq("l_cock", 0.6f, () => gun.Hammer());
        yield return Settle(0.3f);
        yield return Seq("m_press_check", 1.0f, () => gun.checkHeld = true, t => { if (t > 0.6f) gun.checkHeld = false; });
        gun.checkHeld = false;
        yield return Settle(0.5f);

        Destroy(side.gameObject); Destroy(front.gameObject); Destroy(close.gameObject); Destroy(closeL.gameObject); Destroy(closeT.gameObject); rt.Release();
        Time.captureDeltaTime = 0;
        Debug.Log($"[PistolAnim] done: pictures in {dir}");
        Application.Quit(0);
    }
}
