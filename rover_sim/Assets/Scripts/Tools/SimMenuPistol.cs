using System.Linq;
using UnityEngine;

// SimMenu: --pistol-shots <dir>: the M1911A1 (PistolItem) from the item menu, every control and what the parts do (checks
// logged as "[PistolShots] PASS / FAIL ...", exit 1 on a fail), the sight picture (rear notch and front blade on the view's
// centre), and frame sequences for tools/gun_anim_sheet.sh: the shot in slow motion (1 ms of game time per frame), recoil,
// magazine drop and change, slide stop, rack, hammer and press check at 30 fps game time, third person from the side and
// first person. Run in a window, or -batchmode with a GPU (camera-only pictures); any rover scene.
public partial class SimMenu
{
    System.Collections.IEnumerator PistolShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[PistolShots] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        yield return null;
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        int fails = 0;
        void Check(string what, bool ok) { Debug.Log($"[PistolShots] {(ok ? "PASS" : "FAIL")} {what}"); if (!ok) fails++; }

        // the item menu (Konami code with the command device in hand)
        int dev = a.Hotbar.items.FindIndex(it => it is CommandDeviceItem);
        if (dev >= 0)
        {
            a.Hotbar.Select(dev);
            foreach (char c in KonamiCode) { a.Hotbar.Typed(c, Time.unscaledTime); float t0 = Time.unscaledTime; while (Time.unscaledTime - t0 < 0.1f) yield return null; }
        }
        Check("the Konami code opens the item menu", ItemMenuOpen);
        int entry = System.Array.FindIndex(ItemEntries, e => e.label == PistolItem.Label);
        if (ItemMenuOpen) PickMenuItem(entry); else GiveGun(a, PistolItem.Label);
        yield return null;
        var gun = a.Hotbar.Current as PistolItem;
        Check($"item menu {entry + 1}: an M1911A1 in hand (got {a.Hotbar.Current?.itemName})", gun != null);
        if (gun == null) { Application.Quit(1); yield break; }
        // somewhere open, looking at the ground a few metres ahead
        {
            Vector3 p = a.transform.position - a.transform.right * 4f;
            if (Physics.Raycast(p + Vector3.up * 20, Vector3.down, out var g, 60f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) p.y = g.point.y + 0.05f;
            // the sun on the astronaut's right (where the side camera stands), a little from the front
            float yaw = a.Yaw - 60f;
            var sun = FindObjectsOfType<Light>().Where(l => l.type == LightType.Directional).OrderByDescending(l => l.intensity).FirstOrDefault();
            if (sun != null)
            {
                Vector3 toSun = -sun.transform.forward; toSun.y = 0;
                if (toSun.sqrMagnitude > 1e-4f) yaw = Quaternion.LookRotation(toSun).eulerAngles.y - 70f;
            }
            a.Teleport(p, yaw);
        }
        a.scriptPitch = 8;
        a.SetView(AstronautController.ViewMode.FirstPerson);
        yield return Wait(1f);

        // the model on its own: right side, left side, slide back, from above-behind (a camera of our own, 1 m in front of the astronaut)
        {
            var t = a.transform;
            var stand = M1911Model.Build(null);
            stand.transform.SetPositionAndRotation(t.position + t.forward * 1.2f + Vector3.up * 1.2f, t.rotation * Quaternion.Euler(0, 90, 0));
            shotCamera = new GameObject("Model camera").AddComponent<Camera>();
            shotCamera.enabled = false; shotCamera.fieldOfView = 30; shotCamera.nearClipPlane = 0.02f;
            var view = ViewCamera();
            if (view != null) { shotCamera.clearFlags = view.clearFlags; shotCamera.backgroundColor = view.backgroundColor; }
            var g = stand.transform;
            Vector3 c = g.TransformPoint(new Vector3(0, 0.02f, 0.05f));
            (string, Vector3)[] views = { ("m1_right", g.right), ("m2_left", -g.right), ("m4_above_behind", (-g.forward * 0.8f + g.up * 0.6f + g.right * 0.3f).normalized) };
            foreach (var (name, dirV) in views)
            {
                shotCamera.transform.position = c + dirV * 0.5f;
                shotCamera.transform.LookAt(c, g.up);
                yield return null;
                yield return Grab(dir, name);
            }
            // slide back, a round on the breech face, hammer cocked, slide stop up, magazine half out
            g.Find("Slide").localPosition = new Vector3(0, 0, -M1911Model.LockBack);
            g.Find("Slide/Breech round").gameObject.SetActive(true);
            g.Find("Hammer").localRotation = Quaternion.Euler(M1911Model.HammerCockedDeg, 0, 0);
            g.Find("Slide stop").localRotation = Quaternion.Euler(M1911Model.StopUpDeg, 0, 0);
            var mg = g.Find("Magazine"); mg.localPosition -= mg.localRotation * Vector3.up * 0.05f;
            shotCamera.transform.position = c + (g.right * 0.9f + g.up * 0.3f).normalized * 0.5f;
            shotCamera.transform.LookAt(c, g.up);
            yield return null;
            yield return Grab(dir, "m3_right_open");
            Destroy(stand);
            // the hands on the gun, close: from the right, the left, above
            Vector3 gp = gun.WorldModel.transform.position;
            foreach (var (name, off) in new[] { ("h1_hands_right", t.right * 0.45f + t.forward * 0.05f), ("h2_hands_left", -t.right * 0.45f + t.forward * 0.05f), ("h3_hands_above", Vector3.up * 0.4f - t.forward * 0.05f + t.right * 0.05f) })
            {
                shotCamera.transform.position = gp + off;
                shotCamera.transform.LookAt(gp, name == "h3_hands_above" ? t.forward : Vector3.up);
                yield return null;
                yield return Grab(dir, name);
            }
            Destroy(shotCamera.gameObject); shotCamera = null;
        }
        Check($"condition one: mag {gun.MagIn} {gun.MagRounds}, chamber {gun.Chamber}, cocked {gun.HammerCocked}, safe {gun.Safe}",
              gun.MagIn && gun.MagRounds == 7 && gun.Chamber == PistolItem.Round.Live && gun.HammerCocked && gun.Safe);
        yield return Grab(dir, "p01_fp_ready");

        float fps = 30f;
        System.Collections.IEnumerator Frames(string seq, float seconds, float rate = 30f, int every = 1)
        {
            float t0 = Time.time, step = every / rate;
            for (int k = 0; Time.time - t0 < seconds - 1e-5f;)
            {
                if (Time.time - t0 >= k * step - 1e-5f) { yield return Grab(dir, $"{seq}_{k:00}"); k++; }
                else yield return null;
            }
        }
        System.Collections.IEnumerator Settle(float s) { float t0 = Time.time; while (Time.time - t0 < s) yield return null; }

        foreach (bool fp in new[] { false, true })
        {
            string v = fp ? "fp" : "tp";
            if (shotCamera != null) { Destroy(shotCamera.gameObject); shotCamera = null; }
            if (!fp)
            {
                // a camera of our own 0.9 m to the right, level with the gun
                var view = ViewCamera();
                shotCamera = new GameObject("Pistol camera").AddComponent<Camera>();
                shotCamera.enabled = false; shotCamera.fieldOfView = 36; shotCamera.nearClipPlane = 0.02f;
                if (view != null) { shotCamera.clearFlags = view.clearFlags; shotCamera.backgroundColor = view.backgroundColor; }
                var t = a.transform;
                Vector3 target = a.Look.position - Vector3.up * 0.2f + t.forward * 0.32f;     // between the ready and the work poses
                shotCamera.transform.position = target + t.right * 1.1f + t.forward * 0.3f - Vector3.up * 0.05f;
                shotCamera.transform.LookAt(target);
            }
            Time.captureDeltaTime = 1f / fps;
            int shots0 = gun.ShotsFired;

            // safety on: the trigger doesn't move
            if (!gun.Safe) { gun.ToggleSafety(); yield return Settle(0.3f); }
            gun.PullTrigger();
            yield return Settle(0.2f);
            Check($"{v} safety on: no shot ({gun.ShotsFired - shots0})", gun.ShotsFired == shots0);
            gun.ToggleSafety();
            yield return Frames($"{v}_a_safety_off", 0.3f);
            Check($"{v} G: safety off", !gun.Safe);

            // one shot in slow motion: 1 ms of game time per frame, a picture every 2 ms
            int mag0 = gun.MagRounds, ej0 = gun.Ejected;
            Time.captureDeltaTime = 0.001f;
            gun.PullTrigger();
            yield return Frames($"{v}_b_shot_slowmo", 0.04f, 1000f, 2);
            Time.captureDeltaTime = 1f / fps;
            yield return Settle(0.5f);
            Check($"{v} shot: slide back at {gun.LastCycleBack * 1000:0.0} ms, home at {gun.LastCycleHome * 1000:0.0} ms (want ~6, ~21); chamber {gun.Chamber}, magazine {mag0} -> {gun.MagRounds}, cases {gun.Ejected - ej0}, hammer cocked {gun.HammerCocked}",
                  gun.Chamber == PistolItem.Round.Live && gun.MagRounds == mag0 - 1 && gun.Ejected == ej0 + 1 && gun.HammerCocked && gun.InBattery
                  && gun.LastCycleBack > 0.002f && gun.LastCycleBack < 0.012f && gun.LastCycleHome > 0.012f && gun.LastCycleHome < 0.04f);
            Debug.Log($"[PistolShots] {v} hit: {gun.LastReport}");

            // recoil at 30 fps
            gun.PullTrigger();
            yield return Frames($"{v}_c_recoil", 0.5f);
            Check($"{v} recoil: muzzle rise peak {gun.LastRecoilPeak:0.0} deg, back under 1 deg after {gun.LastRecoilSettle:0.00} s (want 8-20 deg, < 0.4 s)",
                  gun.LastRecoilPeak > 8f && gun.LastRecoilPeak < 20f && gun.LastRecoilSettle > 0 && gun.LastRecoilSettle < 0.4f);

            // empty it: the follower locks the slide open after the last round
            int guard = 0;
            while (!gun.SlideLocked && guard++ < 12) { gun.PullTrigger(); yield return Settle(0.3f); }
            Check($"{v} last round: slide locked open {gun.SlideLocked}, magazine {gun.MagRounds}, chamber {gun.Chamber}", gun.SlideLocked && gun.MagIn && gun.MagRounds == 0 && gun.Chamber == PistolItem.Round.None);
            int s0 = gun.ShotsFired;
            gun.PullTrigger(); yield return Settle(0.2f);
            Check($"{v} trigger with the slide open: nothing", gun.ShotsFired == s0 && gun.SlideLocked);
            yield return Grab(dir, $"{v}_d_locked_open");
            if (!fp)
            {
                // another player's copy of it (no owner) set from NetState shows the same parts and throws the brass
                var holder = new GameObject("Net copy test").transform;
                holder.position = a.transform.position + a.transform.forward * 2f + Vector3.up;
                var copy = PistolItem.Give(holder);
                yield return null;
                copy.NetState = gun.NetState;
                yield return Settle(0.1f);
                Check($"net copy: slide locked {copy.SlideLocked}, magazine in {copy.MagIn}, hammer {copy.HammerCocked}, safe {copy.Safe}",
                      copy.SlideLocked && copy.MagIn && copy.HammerCocked && !copy.Safe);
                int ns = gun.NetState, e0 = copy.Ejected;
                copy.NetState = (ns & ~0xFF) | ((ns + 1) & 0xFF) | (1 << 8);
                yield return Settle(0.1f);
                Check($"net copy: one more case thrown -> it throws one ({copy.Ejected - e0})", copy.Ejected == e0 + 1);
                copy.NetState = ns & ~(1 << 8);
                yield return null;
                Check($"net copy: magazine bit off -> its magazine drops ({!copy.MagIn})", !copy.MagIn);
                Destroy(holder.gameObject);
            }

            // Q: the empty magazine drops
            int drops = gun.MagsDropped;
            gun.MagRelease();
            yield return Frames($"{v}_e_mag_drop", 0.6f);
            Check($"{v} Q: magazine out ({gun.MagIn}), dropped {gun.MagsDropped - drops}, lying {GameObject.Find("Dropped magazine") != null}",
                  !gun.MagIn && gun.MagsDropped == drops + 1 && GameObject.Find("Dropped magazine") != null);
            // Z: a fresh one
            gun.InsertMag();
            yield return Frames($"{v}_f_mag_insert", 1.4f, 30f, 1);
            Check($"{v} Z: magazine in {gun.MagIn} with {gun.MagRounds}, slide still locked {gun.SlideLocked}", gun.MagIn && gun.MagRounds == 7 && gun.SlideLocked);
            // F: slide stop down: it chambers one
            gun.SlideStop();
            yield return Frames($"{v}_g_slide_stop", 0.5f);
            Check($"{v} F: slide home {gun.InBattery}, chamber {gun.Chamber}, magazine {gun.MagRounds}", gun.InBattery && gun.Chamber == PistolItem.Round.Live && gun.MagRounds == 6);

            // R tapped with a round chambered: it comes out live, the next goes in
            int live0 = gun.LiveEjected;
            gun.rackHeld = false;
            gun.Reload();
            yield return Frames($"{v}_h_rack", 0.7f);
            Check($"{v} R (tap): live rounds out {gun.LiveEjected - live0}, chamber {gun.Chamber}, magazine {gun.MagRounds}", gun.LiveEjected == live0 + 1 && gun.Chamber == PistolItem.Round.Live && gun.MagRounds == 5 && gun.InBattery);
            // R held + F: open and stays open
            gun.rackHeld = true; gun.Reload();
            yield return Settle(0.35f);
            float held = gun.Slide;
            gun.SlideStop();
            yield return Settle(0.1f);
            gun.rackHeld = false;
            yield return Settle(0.5f);
            Check($"{v} R held ({held * 1000:0} mm back) + F: slide locked {gun.SlideLocked}, chamber {gun.Chamber}, magazine {gun.MagRounds}", held > 0.04f && gun.SlideLocked && gun.Chamber == PistolItem.Round.None && gun.MagRounds == 5);
            gun.SlideStop();
            yield return Settle(0.5f);
            Check($"{v} F again: chamber {gun.Chamber}, magazine {gun.MagRounds}", gun.Chamber == PistolItem.Round.Live && gun.MagRounds == 4);

            // hammer: down (thumb + trigger), the trigger does nothing, the safety won't go on; back up
            gun.Hammer();
            yield return Frames($"{v}_i_decock", 0.85f);
            s0 = gun.ShotsFired;
            gun.PullTrigger(); yield return Settle(0.2f);
            gun.ToggleSafety(); yield return Settle(0.3f);
            Check($"{v} H: hammer down {!gun.HammerCocked}, trigger fired {gun.ShotsFired - s0}, safety on {gun.Safe}", !gun.HammerCocked && gun.ShotsFired == s0 && !gun.Safe);
            gun.Hammer();
            yield return Frames($"{v}_j_cock", 0.55f);
            Check($"{v} H: cocked {gun.HammerCocked}", gun.HammerCocked);

            // I held: press check
            gun.checkHeld = true;
            yield return Frames($"{v}_k_press_check", 0.5f);
            if (!fp)
            {
                // close to the port: the round's brass between the breech face and the barrel hood
                var cam0 = shotCamera.transform.position; var rot0 = shotCamera.transform.rotation;
                var m = gun.WorldModel.transform;
                Vector3 port = m.TransformPoint(new Vector3(M1911Model.SlideHalf, M1911Model.Bore, 0.03f));
                shotCamera.transform.position = port + m.right * 0.12f + m.up * 0.03f;
                shotCamera.transform.LookAt(port, m.up);
                yield return Grab(dir, "k_press_check_port");
                shotCamera.transform.SetPositionAndRotation(cam0, rot0);
            }
            Check($"{v} I: slide {gun.Slide * 1000:0.0} mm back, chamber {gun.Chamber}, status shows it {gun.Status.Contains("CHAMBER: ROUND")}",
                  gun.Slide > 0.008f && gun.Slide < 0.012f && gun.Chamber == PistolItem.Round.Live && gun.Status.Contains("CHAMBER: ROUND"));
            gun.checkHeld = false;
            yield return Settle(0.5f);
            Check($"{v} I let go: in battery {gun.InBattery}, chamber {gun.Chamber}, magazine {gun.MagRounds}", gun.InBattery && gun.Chamber == PistolItem.Round.Live && gun.MagRounds == 4);

            // no magazine: the last shot doesn't lock it open, the next press just clicks
            gun.MagRelease(); yield return Settle(0.5f);
            s0 = gun.ShotsFired;
            gun.PullTrigger(); yield return Settle(0.4f);
            Check($"{v} shot without a magazine: fired {gun.ShotsFired - s0}, slide home {gun.InBattery}, chamber {gun.Chamber}, cocked {gun.HammerCocked}",
                  gun.ShotsFired == s0 + 1 && gun.InBattery && gun.Chamber == PistolItem.Round.None && gun.HammerCocked);
            int dry = gun.DryFires;
            gun.PullTrigger(); yield return Settle(0.3f);
            Check($"{v} trigger on an empty chamber: click {gun.DryFires - dry}, hammer down {!gun.HammerCocked}", gun.DryFires == dry + 1 && !gun.HammerCocked);
            // load up again: magazine in, rack
            gun.InsertMag(); yield return Settle(1.5f);
            gun.rackHeld = false; gun.Reload(); yield return Settle(0.8f);
            Check($"{v} Z + R: chamber {gun.Chamber}, magazine {gun.MagRounds}, cocked {gun.HammerCocked}", gun.Chamber == PistolItem.Round.Live && gun.MagRounds == 6 && gun.HammerCocked);
        }

        // the sight picture: notch and blade tops on the view's centre
        if (shotCamera != null) { Destroy(shotCamera.gameObject); shotCamera = null; }
        Time.captureDeltaTime = 1f / fps;
        gun.steady = true; gun.aiming = true;
        a.scriptPitch = 2;
        yield return Settle(0.8f);
        var cam = ViewCamera();
        if (cam != null && gun.WorldModel != null)
        {
            var m = gun.WorldModel.transform;
            Vector3 c = new Vector3(cam.pixelWidth / 2f, cam.pixelHeight / 2f, 0);
            Vector3 front = cam.WorldToScreenPoint(m.TransformPoint(new Vector3(0, M1911Model.SightLine, M1911Model.FrontSightZ))) - c;
            Vector3 rear = cam.WorldToScreenPoint(m.TransformPoint(new Vector3(0, M1911Model.SightLine, M1911Model.RearSightZ))) - c;
            Check($"sights: front blade top {front.x:0.0},{front.y:0.0} px, rear notch top {rear.x:0.0},{rear.y:0.0} px from the centre (want 0,0)",
                  Mathf.Abs(front.x) < 1.5f && Mathf.Abs(front.y) < 1.5f && Mathf.Abs(rear.x) < 1.5f && Mathf.Abs(rear.y) < 1.5f);
        }
        yield return Grab(dir, "p02_fp_sights");
        gun.PullTrigger();
        yield return Frames("fp_z_sights_shot", 0.4f);
        Debug.Log($"[PistolShots] aimed shot: {gun.LastReport}");
        gun.aiming = false; gun.steady = false;
        yield return Settle(0.5f);
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        yield return Settle(0.5f);
        yield return Grab(dir, "p03_third_person");
        a.SetView(AstronautController.ViewMode.FirstPerson);

        GunSounds.WriteWavs(System.IO.Path.Combine(dir, "sounds"));
        Time.captureDeltaTime = 0;
        Debug.Log($"[PistolShots] done: {fails} failed, pictures in {dir}");
        Application.Quit(fails > 0 ? 1 : 0);
    }
}
