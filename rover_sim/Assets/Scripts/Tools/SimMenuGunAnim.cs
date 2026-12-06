using System.Linq;
using UnityEngine;

// SimMenu: --gun-anim-shots <dir>: frame sequences of the shotguns' animations (fire and recoil, break-open reload, pump,
// loading the tube), in third person from the side and in first person, at a fixed 30 frames per game second
// (Time.captureDeltaTime), so the pictures are evenly spaced however slowly the machine renders. Files <seq>_<nn>.png;
// tools/gun_anim_sheet.sh makes one contact sheet per sequence. Also writes the reload sounds as WAVs (<dir>/sounds).
// Any scene with an astronaut (or room for one).
public partial class SimMenu
{
    System.Collections.IEnumerator GunAnimShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[GunAnim] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        yield return null;
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        GiveGun(a, ShotgunItem.Label);
        var dbl = a.Hotbar.Current as ShotgunItem;
        GiveGun(a, ShotgunItem.PumpLabel);
        var pmp = a.Hotbar.Current as ShotgunItem;
        if (dbl == null || pmp == null) { Debug.LogError("[GunAnim] no guns"); Application.Quit(1); yield break; }
        // somewhere open (4 m to the left, away from the rover and the crates), looking at the ground a few metres ahead
        {
            Vector3 p = a.transform.position - a.transform.right * 4f;
            if (Physics.Raycast(p + Vector3.up * 20, Vector3.down, out var g, 60f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) p.y = g.point.y + 0.05f;
            a.Teleport(p, a.Yaw - 60f);
        }
        a.scriptPitch = 8;
        const float Fps = 30f;
        Time.captureDeltaTime = 1f / Fps;

        // a picture every 'every' frames' worth of game time (a grab can take more than one frame)
        System.Collections.IEnumerator Frames(string seq, float seconds, int every = 1)
        {
            float t0 = Time.time, step = every / Fps;
            for (int k = 0; Time.time - t0 < seconds - 1e-4f;)
            {
                if (Time.time - t0 >= k * step - 1e-4f) { yield return Grab(dir, $"{seq}_{k:00}"); k++; }
                else yield return null;
            }
        }

        GunSounds.WriteWavs(System.IO.Path.Combine(dir, "sounds"));
        foreach (bool fp in new[] { false, true })
        {
            string v = fp ? "fp" : "tp";
            if (shotCamera != null) { Destroy(shotCamera.gameObject); shotCamera = null; }
            a.SetView(AstronautController.ViewMode.FirstPerson);
            if (!fp)
            {
                // a camera of our own, 1.4 m to the astronaut's right and a little ahead, level with the gun
                var view = ViewCamera();
                shotCamera = new GameObject("Gun anim camera").AddComponent<Camera>();
                shotCamera.enabled = false;
                shotCamera.fieldOfView = 40;
                if (view != null) { shotCamera.clearFlags = view.clearFlags; shotCamera.backgroundColor = view.backgroundColor; }
                var t = a.transform;
                Vector3 target = t.position + Vector3.up * 1.25f + t.forward * 0.3f;
                shotCamera.transform.position = target + t.right * 1.4f + t.forward * 0.5f + Vector3.up * 0.15f;
                shotCamera.transform.LookAt(target);
            }

            // the double: fire both, then R
            a.Hotbar.Select(a.Hotbar.items.IndexOf(dbl));
            yield return Wait(0.8f);
            dbl.Primary();
            yield return Frames($"{v}_d1_fire", 0.4f);
            dbl.Primary();
            yield return Wait(0.5f);
            dbl.Reload();
            Debug.Log($"[GunAnim] {v} double reload: {dbl.reloadTime:F2} s");
            yield return Frames($"{v}_d2_reload", dbl.reloadTime + 0.3f, 2);
            Debug.Log($"[GunAnim] {v} double after reload: loaded {dbl.Loaded}, ejected {dbl.LastEjected}");

            // the pump: fire, pump, fire everything, load two, pump
            a.Hotbar.Select(a.Hotbar.items.IndexOf(pmp));
            yield return Wait(0.8f);
            pmp.Primary();
            yield return Frames($"{v}_p1_fire", 0.3f);
            pmp.Primary();
            yield return Frames($"{v}_p2_pump", pmp.pumpTime + 0.2f);
            while (pmp.Loaded > 0) { while (pmp.Pumping) yield return null; pmp.Primary(); yield return Wait(0.1f); }
            while (pmp.Pumping) yield return null;
            yield return Wait(0.4f);
            pmp.Reload();
            yield return Frames($"{v}_p3_load", pmp.loadTime * 2.2f, 2);
            pmp.Primary();      // stops loading, then pumps a shell in
            yield return Wait(0.3f);
            while (pmp.Pumping) yield return null;
            if (pmp.Chambered != ShotgunItem.Chamber.Live) pmp.Primary();
            yield return Wait(pmp.pumpTime + 0.2f);
            Debug.Log($"[GunAnim] {v} pump after loading: chamber {pmp.Chambered}, tube {pmp.Tube}");
            // refill for the next view
            pmp.Reload();
            while (pmp.Reloading) yield return null;
        }
        Time.captureDeltaTime = 0;
        if (shotCamera != null) { Destroy(shotCamera.gameObject); shotCamera = null; }
        Debug.Log($"[GunAnim] done, pictures in {dir}");
        Application.Quit(0);
    }
}
