using System.Linq;
using UnityEngine;

// SimMenu: robot damage (the astronaut's shotgun): toasts when a part is destroyed, the ROVER AND WORLD tab's DAMAGE
// section (what is broken, REPAIR ROVER) and the --shotgun-shots test.
public partial class SimMenu
{
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void HookDamage()
    {
        Damageable.PartDestroyed -= OnPartDestroyed;
        Damageable.PartDestroyed += OnPartDestroyed;
    }

    static void OnPartDestroyed(Damageable d)
    {
        if (d.kind == Damageable.Kind.Structure) return;   // ChassisBreakage.Broke says it came off
        string what = d.kind switch
        {
            Damageable.Kind.Camera or Damageable.Kind.Imu or Damageable.Kind.Gps or Damageable.Kind.Lidar => "OFFLINE",
            Damageable.Kind.DriveMotor => "DEAD",
            Damageable.Kind.Electronics => "DESTROYED: POWER LOST",
            _ => "DESTROYED",
        };
        Notify($"{d.label} {what}");
    }

    RobotDamage CurrentRobotDamage()
    {
        if (rovers.Count == 0 || roverIndex >= rovers.Count || rovers[roverIndex] == null) FindRovers();
        var body = rovers.Count > 0 && roverIndex < rovers.Count ? rovers[roverIndex] : null;
        var rd = body != null ? body.GetComponentInParent<RobotDamage>() : null;
        if (rd != null && !rd.IsArm) return rd;
        return FindObjectsOfType<RobotDamage>().FirstOrDefault(r => !r.IsArm && r.isActiveAndEnabled);
    }

    // WORLD tab
    void DrawDamageStatus()
    {
        var rd = CurrentRobotDamage();
        var arm = rd != null ? rd.GetComponentsInChildren<RobotDamage>().FirstOrDefault(r => r.IsArm) : null;
        if (rd == null || !ActorItem.AnySecretCarried) return;   // secret: only while someone carries the shotgun (or another secret item)
        Section("DAMAGE");
        var cb = rd.GetComponent<ChassisBreakage>();
        var broken = rd.DestroyedParts.Concat(arm != null ? arm.DestroyedParts : Enumerable.Empty<Damageable>()).Select(p => p.label)
                       .Concat(cb != null ? cb.joints.Where(j => j.broken).Select(j => j.label) : Enumerable.Empty<string>()).Distinct().ToArray();
        var hurt = rd.parts.Concat(arm != null ? arm.parts : Enumerable.Empty<Damageable>()).Count(p => p != null && !p.Destroyed && p.Fraction < 1f);
        Row("STATE");
        GUILayout.Label(broken.Length == 0 ? (hurt == 0 ? "<color=#5ddcf2>UNDAMAGED</color>" : $"<color=#ffad2e>{hurt} PARTS HIT</color>")
                                           : (rd.PowerLost ? "<color=#ff6050>POWER LOST</color>  " : "<color=#ff6050>BROKEN</color>  ") + string.Join(", ", broken),
                        sLabel, GUILayout.Height(28));
        GUILayout.Space(12);
        if (GUILayout.Button("REPAIR ROVER", sSegOff, GUILayout.Width(150), GUILayout.Height(28))) { rd.RepairAll(); Toast("ROVER REPAIRED"); }
        EndRow();
        Row("SHOT MOTORS");
        int fm = Seg((int)RobotDamage.ShotMotorFailure, new[] { "OPEN", "SHORTED", "SEIZED" });
        if (fm != (int)RobotDamage.ShotMotorFailure)
        {
            RobotDamage.ShotMotorFailure = (DriveWheel.Failure)fm;
            foreach (var r in FindObjectsOfType<RobotDamage>()) r.Apply();
        }
        EndRow();
        Hint("A dead motor is still geared to its wheel. OPEN: terminals open, the wheel only backdrives the gearhead's friction " +
             "(nearly free-rolling, like a rover with its power off). SHORTED: the windings brake like a generator into their own " +
             "resistance, n² kt² / R. SEIZED (default): the gearhead is jammed and the wheel locked.");
        Hint("The astronaut's shotgun (hotbar slot 3) damages the rover: a camera, the IMU, GPS or lidar shot to pieces goes offline " +
             "(its topic stops), a drive motor dies (the wheel coasts), wheels, the camera mast, bogies and rockers are shot off (in that order of " +
             "toughness), the electronics bay in the body takes all power, arm links " +
             "weaken, their stepper dies, then they come off. REPAIR ROVER fixes all of it (the arm comes back in its home pose).");
    }

    // ------------------------------------------------------------------ --shotgun-shots <dir>

    static void AimAt(AstronautController a, Vector3 p)
    {
        Vector3 d = p - a.Look.position;
        a.Teleport(a.transform.position, Mathf.Atan2(d.x, d.z) * Mathf.Rad2Deg);
        a.scriptPitch = -Mathf.Asin(Mathf.Clamp(d.normalized.y, -1, 1)) * Mathf.Rad2Deg;
    }

    // Stand at 'dist' from the part, on the ground, looking at it: from direction 'side' or the nearest direction round it
    // with a clear line of sight (start gate posts, the arm...).
    System.Collections.IEnumerator StandAndAim(AstronautController a, Damageable part, Vector3 side, float dist)
    {
        Vector3 c = PartCentre(part);
        float a0 = Mathf.Atan2(side.x, side.z);
        for (int k = 0; k < 16; k++)
        {
            float ang = a0 + (k % 2 == 0 ? 1 : -1) * ((k + 1) / 2) * Mathf.PI / 8;
            Vector3 p = c + new Vector3(Mathf.Sin(ang), 0, Mathf.Cos(ang)) * dist;
            if (Physics.Raycast(p + Vector3.up * 20, Vector3.down, out var g, 60f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) p.y = g.point.y + 0.05f;
            a.Teleport(p, a.Yaw);
            yield return Wait(0.3f);
            AimAt(a, c);
            yield return Wait(0.3f);
            AimAt(a, c);   // the head moved a little
            yield return Wait(0.1f);
            // clear line from the eyes and from about where the muzzle is
            if (Clear(a.Look.position, c, part) && Clear(a.Look.TransformPoint(new Vector3(0.11f, -0.24f, 0.6f)), c, part)) yield break;
        }
        Debug.LogWarning($"[ShotgunShots] no clear line to {part.label}");
    }

    static bool Clear(Vector3 from, Vector3 to, Damageable part)
    {
        if (!Physics.Raycast(from, (to - from).normalized, out var h, (to - from).magnitude + 0.02f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) return true;
        if (Actor.Current != null && h.collider.transform.IsChildOf(Actor.Current.transform)) return true;
        return h.collider.GetComponentInParent<Damageable>() == part || (to - h.point).magnitude < 0.06f;
    }

    static Vector3 PartCentre(Damageable d) => d.box.size.sqrMagnitude > 0 ? d.transform.TransformPoint(d.box.center)
        : d.GetComponentsInChildren<Collider>().Where(c => c.attachedArticulationBody == null || d.onlyBody == null || c.attachedArticulationBody == d.onlyBody)
           .Select(c => c.bounds).Aggregate((Bounds?)null, (acc, b) => { if (acc == null) return b; var x = acc.Value; x.Encapsulate(b); return x; })?.center ?? d.transform.position;

    static float TubeFill(ShotgunItem g) => ShotgunItem.TubeCapacity - g.Tube + 0.5f;

    System.Collections.IEnumerator FireUntil(ShotgunItem gun, System.Func<bool> done, int maxShots, AstronautController a, Damageable aimAt)
    {
        for (int i = 0; i < maxShots && !done(); i++)
        {
            if (gun.Loaded == 0) gun.Reload();   // no auto-reload: R only
            while (gun.Reloading) yield return null;
            if (aimAt != null) AimAt(a, PartCentre(aimAt));
            yield return null;
            gun.Primary();
            yield return Wait(0.35f);
        }
    }

    System.Collections.IEnumerator ShotgunShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[ShotgunShots] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        yield return null;   // an astronaut brought in just now fills its hotbar in Start
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        // 0. the guns are secret: the Konami code with the command device in hand opens the item menu (arrows as ↑ ↓ ← →)
        if (a.Hotbar.items.Any(it => it is ShotgunItem)) Debug.LogError("[ShotgunShots] the astronaut starts with a shotgun (should be secret)");
        int devIndex = a.Hotbar.items.FindIndex(it => it is CommandDeviceItem), signIndex = a.Hotbar.items.FindIndex(it => it is SignItem);
        System.Func<int> pickups = () => ItemPickup.All.Count(k => k != null && k.label == ShotgunItem.PumpLabel);
        System.Collections.IEnumerator TypeCode(string text, float gap)
        {
            foreach (char c in text) { a.Hotbar.Typed(c, Time.unscaledTime); float t0 = Time.unscaledTime; while (Time.unscaledTime - t0 < gap) yield return null; }
        }
        if (signIndex >= 0) { a.Hotbar.Select(signIndex); yield return TypeCode(KonamiCode, 0.1f); }
        Debug.Log($"[ShotgunShots] Konami code with the sign in hand: item menu {ItemMenuOpen} (want False)");
        if (devIndex < 0) { Debug.LogError("[ShotgunShots] the astronaut has no command device"); Application.Quit(1); yield break; }
        a.Hotbar.Select(devIndex);
        yield return TypeCode(KonamiCode.Substring(0, 5), 0.2f);
        { float t0 = Time.unscaledTime; while (Time.unscaledTime - t0 < 1.6f) yield return null; }
        yield return TypeCode(KonamiCode.Substring(5), 0.2f);
        Debug.Log($"[ShotgunShots] Konami code with a 1.6 s pause: item menu {ItemMenuOpen} (want False)");
        yield return TypeCode(KonamiCode, 1.3f);
        Debug.Log($"[ShotgunShots] Konami code with 1.3 s gaps: item menu {ItemMenuOpen} (want True)");
        if (!ItemMenuOpen) { Debug.LogError("[ShotgunShots] the item menu didn't open"); Application.Quit(1); yield break; }
        yield return Wait(0.3f);
        yield return Grab(dir, "0a_item_menu");
        PickMenuItem(0);
        yield return null;
        var gun = a.Hotbar.Current as ShotgunItem;
        Debug.Log($"[ShotgunShots] item menu 1: in hand {a.Hotbar.Current?.itemName} (slot {a.Hotbar.selected + 1}), menu open {ItemMenuOpen} (want SHOTGUN, False)");
        if (gun == null || gun.pump) { Debug.LogError("[ShotgunShots] no double-barrel in hand from the item menu"); Application.Quit(1); yield break; }
        OpenItemMenu(a); PickMenuItem(0); yield return null;
        Debug.Log($"[ShotgunShots] item menu 1 again: shotguns carried {a.Hotbar.items.Count(it => it is ShotgunItem)} (want 1)");
        // the Mossberg lies in the world like any dropped item: E picks it up
        ShotgunItem.DropFor(a, ShotgunItem.PumpLabel);
        a.scriptPitch = 35;
        yield return Wait(1.5f);
        var drop = ItemPickup.All.FirstOrDefault(k => k != null && k.label == ShotgunItem.PumpLabel);
        if (drop != null)
        {
            Vector3 rel = a.transform.InverseTransformPoint(drop.transform.position);
            Debug.Log($"[ShotgunShots] dropped Mossberg at {rel.x:F2} right, {rel.y:F2} up, {rel.z:F2} ahead, resting {drop.GetComponent<Rigidbody>().IsSleeping()}, in reach {ItemPickup.Nearest(a) == drop}");
        }
        yield return Grab(dir, "0b_mossberg_dropped");
        ShotgunItem.DropFor(a, ShotgunItem.PumpLabel);   // again before picking up: still one on the ground
        yield return null;
        Debug.Log($"[ShotgunShots] dropped again: Mossbergs lying {pickups()} (want 1)");
        yield return Wait(0.5f);
        var got = ItemPickup.Nearest(a)?.PickUp(a);
        yield return null;
        var pumpGun = a.Hotbar.Current as ShotgunItem;
        Debug.Log($"[ShotgunShots] E: picked up {got?.itemName}, selected {a.Hotbar.Current?.itemName}, lying {pickups()} (want MOSSBERG 500, 0), loaded {pumpGun?.Loaded} (want 6)");
        if (pumpGun == null || !pumpGun.pump) { Debug.LogError("[ShotgunShots] no Mossberg in hand"); Application.Quit(1); yield break; }
        a.Hotbar.Select(a.Hotbar.items.IndexOf(gun));
        a.scriptPitch = 0;
        yield return Wait(0.6f);
        yield return Grab(dir, "0b_shotgun_picked_up");
        yield return Wait(0.8f);
        var rd = CurrentRobotDamage();
        if (rd == null) { Debug.LogError("[ShotgunShots] no damage model on the rover"); Application.Quit(1); yield break; }
        var arm = rd.GetComponentsInChildren<RobotDamage>().FirstOrDefault(r => r.IsArm);
        Debug.Log($"[ShotgunShots] rover {rd.name}: parts {string.Join(", ", rd.parts.Select(p => $"{p.label} {p.maxHealth:0}hp{(p.box.size.sqrMagnitude > 0 ? " box" : "")}"))}" +
                  (arm != null ? $"; arm: {string.Join(", ", arm.parts.Select(p => p.label))}" : "; no arm"));
        Transform body = rd.Electronics != null ? rd.Electronics.transform : rd.transform;
        Vector3 fwd = body.forward;

        // 1. the camera, from 5 m in front
        var cam = rd.parts.FirstOrDefault(p => p.kind == Damageable.Kind.Camera);
        if (cam != null)
        {
            yield return StandAndAim(a, cam, fwd + body.right * 0.3f, 3.5f);
            yield return Grab(dir, "1_fp_aim_camera");
            {
                var cols = cam.GetComponentsInChildren<Collider>();
                string ci = string.Join("; ", cols.Select(c => $"{c.GetType().Name} {c.name} layer {c.gameObject.layer} enabled {c.enabled} trigger {c.isTrigger} bounds {c.bounds.center:F2} size {c.bounds.size:F2}"));
                Vector3 e = a.Look.position, t = PartCentre(cam);
                bool h = Physics.Raycast(e, (t - e).normalized, out var hh, 20f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
                Debug.Log($"[ShotgunShots] camera {cam.name} at {cam.transform.position:F2}, centre {t:F2}, colliders: {ci}; eye {e:F2} look fwd {a.Look.forward:F2}, to centre {(t - e).normalized:F2}; " +
                          $"eye ray hits {(h ? hh.collider.name + " at " + hh.point.ToString("F2") + " d " + hh.distance.ToString("F2") : "nothing")}");
            }
            AimAt(a, PartCentre(cam)); yield return null;
            gun.Primary();
            yield return null; yield return null;
            yield return Grab(dir, "2_fp_fire");
            yield return Wait(0.5f);
            yield return FireUntil(gun, () => cam.Destroyed, 8, a, cam);
            var caps = cam.GetComponents<Behaviour>().Where(b => b is RGBCameraCapture || b is CompressedCameraCapture);
            Debug.Log($"[ShotgunShots] camera {cam.label}: destroyed {cam.Destroyed}, health {cam.health:0}, capture scripts enabled: {string.Join(",", caps.Select(b => b.GetType().Name + "=" + b.enabled))}");
            yield return Wait(2f);
            yield return StandAndAim(a, cam, fwd - body.right * 0.6f, 1.3f);
            yield return Wait(1.5f);
            yield return Grab(dir, "3_camera_smoking_close");
        }

        // 1b. iron sights (RMB): the bead sits in the rear notch on the view's centre; fire both barrels from the eye,
        // both cases pop out on the reload
        {
            while (gun.Reloading) yield return null;
            if (gun.Loaded < 2) { gun.Reload(); while (gun.Reloading) yield return null; }
            yield return StandAndAim(a, rd.parts.FirstOrDefault(p => p.kind == Damageable.Kind.Electronics) ?? rd.parts[0], fwd + body.right * 0.8f, 4f);
            gun.aiming = true;
            yield return Wait(0.5f);
            var view = ViewCamera();
            if (view != null)
            {
                Vector3 c = new Vector3(view.pixelWidth / 2f, view.pixelHeight / 2f, 0);
                Vector3 rs = view.WorldToScreenPoint(gun.RearSightTop) - c, fs = view.WorldToScreenPoint(gun.FrontSightTop) - c;
                Debug.Log($"[ShotgunShots] iron sights: aim {gun.Aim:F2}, fov {view.fieldOfView:0.0}, rear notch top {rs.x:0.0},{rs.y:0.0} px, bead top {fs.x:0.0},{fs.y:0.0} px from the centre " +
                          $"(depth {rs.z:F2} / {fs.z:F2} m)");
            }
            yield return Grab(dir, "3b_fp_iron_sights");
            int before = gun.ShellsEjected;
            // fire at the ground off to the side (the electronics must survive for step 5)
            AimAt(a, a.transform.position + a.transform.right * 3f + a.transform.forward * 2f); yield return Wait(0.3f);
            gun.Primary(); yield return Wait(0.06f);
            yield return Grab(dir, "3c_fp_iron_sights_recoil");
            Debug.Log($"[ShotgunShots] aimed shot: {gun.LastReport}");
            yield return Wait(0.4f);
            gun.Primary();
            yield return Wait(0.4f);
            gun.Primary();   // empty: clicks, must not reload by itself
            yield return Wait(gun.reloadTime + 0.2f);
            Debug.Log($"[ShotgunShots] both barrels fired + a click on empty: reloading {gun.Reloading}, loaded {gun.Loaded} (want false, 0)");
            gun.Reload();
            yield return Wait(gun.reloadTime + 0.2f);
            Debug.Log($"[ShotgunShots] R: reload ejected {gun.LastEjected} (total {gun.ShellsEjected - before}), loaded {gun.Loaded}");
            gun.Primary(); yield return Wait(0.4f);
            gun.Reload();
            yield return Wait(gun.reloadTime + 0.2f);
            Debug.Log($"[ShotgunShots] one barrel fired + R, reload ejected {gun.LastEjected}, loaded {gun.Loaded}");
            gun.aiming = false;
            yield return Wait(0.4f);
        }

        // 2. third person, the astronaut holding it (side and front)
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        a.thirdPersonDistance = 2.4f; a.thirdPersonOrbit = 90; a.scriptPitch = 5;
        yield return Wait(0.4f);
        yield return Grab(dir, "4_tp_side");
        a.thirdPersonOrbit = 150;
        yield return Wait(0.3f);
        yield return Grab(dir, "5_tp_front");
        while (gun.Reloading) yield return null;
        gun.Primary();     // one barrel, then reload
        yield return Wait(0.4f);
        gun.Reload();
        yield return Wait(gun.reloadTime * 0.5f);
        yield return Grab(dir, "6_tp_front_reloading");
        yield return Wait(gun.reloadTime * 0.6f);
        a.thirdPersonOrbit = 0; a.thirdPersonDistance = 2.6f;
        a.SetView(AstronautController.ViewMode.FirstPerson);

        // 2b. the Mossberg 500: held, fired, pumped (a case out of the port), emptied, loaded through the bottom, aimed
        {
            a.Hotbar.Select(a.Hotbar.items.IndexOf(pumpGun));
            a.SetView(AstronautController.ViewMode.ThirdPerson);
            a.thirdPersonDistance = 2.2f; a.thirdPersonOrbit = 90; a.scriptPitch = 5;
            yield return Wait(0.6f);
            yield return Grab(dir, "m1_tp_side");
            a.thirdPersonOrbit = 150; yield return Wait(0.3f);
            yield return Grab(dir, "m2_tp_front");
            a.thirdPersonOrbit = 60; yield return Wait(0.3f);
            AimAt(a, a.transform.position + a.transform.forward * 6f - Vector3.up * 0.5f); yield return Wait(0.2f);
            int ej0 = pumpGun.ShellsEjected;
            pumpGun.Primary(); yield return Wait(0.3f);
            var ch1 = pumpGun.Chambered;
            pumpGun.Primary();                                   // fired case chambered: this pumps
            yield return Wait(pumpGun.pumpTime * 0.5f);
            yield return Grab(dir, "m3_tp_pump_back");
            yield return Wait(pumpGun.pumpTime * 0.7f);
            Debug.Log($"[ShotgunShots] mossberg: after a shot chamber {ch1} (want Fired); LMB pumped: ejected {pumpGun.ShellsEjected - ej0}, chamber {pumpGun.Chambered}, tube {pumpGun.Tube} (want 1, Live, 4)");
            // fire it dry: shoot, pump, ... (5 more shots, the last pump leaves the chamber empty)
            int shots = 0;
            for (int k = 0; k < 20 && pumpGun.Loaded > 0; k++)
            {
                while (pumpGun.Pumping) yield return null;
                if (pumpGun.Chambered == ShotgunItem.Chamber.Live) shots++;
                pumpGun.Primary(); yield return Wait(0.15f);
            }
            while (pumpGun.Pumping) yield return null;
            if (pumpGun.Chambered == ShotgunItem.Chamber.Fired) { pumpGun.Primary(); yield return Wait(pumpGun.pumpTime + 0.1f); }
            int ej1 = pumpGun.ShellsEjected;
            pumpGun.Primary(); yield return Wait(0.2f);          // empty: a click
            Debug.Log($"[ShotgunShots] mossberg: {shots} more shots, then empty: loaded {pumpGun.Loaded}, chamber {pumpGun.Chambered}, ejected in all {pumpGun.ShellsEjected - ej0}, " +
                      $"click ejected {pumpGun.ShellsEjected - ej1} (want 5, 0, Empty, 6, 0)");
            pumpGun.Reload();
            yield return Wait(pumpGun.loadTime * 1.5f);
            a.thirdPersonOrbit = 120; yield return Wait(0.1f);
            yield return Grab(dir, "m4_tp_loading");
            yield return Wait(pumpGun.loadTime * TubeFill(pumpGun));
            Debug.Log($"[ShotgunShots] mossberg: R loaded the tube to {pumpGun.Tube}, loading {pumpGun.Reloading} (want 5, False)");
            pumpGun.Primary(); yield return Wait(pumpGun.pumpTime + 0.1f);
            Debug.Log($"[ShotgunShots] mossberg: pumped a shell in: chamber {pumpGun.Chambered}, tube {pumpGun.Tube}, loaded {pumpGun.Loaded} (want Live, 4, 5)");
            // a partial load stopped by LMB: fires at once
            pumpGun.Reload(); yield return Wait(pumpGun.loadTime * 0.5f);
            int sf = pumpGun.ShotsFired; pumpGun.Primary(); yield return Wait(0.2f);
            Debug.Log($"[ShotgunShots] mossberg: LMB while loading: fired {pumpGun.ShotsFired - sf}, loading {pumpGun.Reloading} (want 1, False)");
            while (pumpGun.Pumping) yield return null;
            pumpGun.Primary(); yield return Wait(pumpGun.pumpTime + 0.1f);
            // first person: hip, then the bead on the view's centre down the receiver
            a.SetView(AstronautController.ViewMode.FirstPerson); a.scriptPitch = 0;
            yield return StandAndAim(a, rd.parts.FirstOrDefault(p => p.kind == Damageable.Kind.Electronics) ?? rd.parts[0], fwd + body.right * 0.8f, 4f);
            yield return Wait(0.3f);
            yield return Grab(dir, "m5_fp_hip");
            pumpGun.aiming = true; yield return Wait(0.5f);
            var view = ViewCamera();
            if (view != null)
            {
                Vector3 c = new Vector3(view.pixelWidth / 2f, view.pixelHeight / 2f, 0);
                Vector3 rs = view.WorldToScreenPoint(pumpGun.RearSightTop) - c, fs = view.WorldToScreenPoint(pumpGun.FrontSightTop) - c;
                Debug.Log($"[ShotgunShots] mossberg sights: aim {pumpGun.Aim:F2}, receiver top {rs.x:0.0},{rs.y:0.0} px, bead top {fs.x:0.0},{fs.y:0.0} px from the centre (depth {rs.z:F2} / {fs.z:F2} m)");
            }
            yield return Grab(dir, "m6_fp_aim");
            AimAt(a, a.transform.position + a.transform.right * 3f + a.transform.forward * 2f); yield return Wait(0.3f);
            pumpGun.Primary(); yield return Wait(0.06f);
            yield return Grab(dir, "m7_fp_aim_recoil");
            yield return Wait(0.3f);
            pumpGun.Primary(); yield return Wait(pumpGun.pumpTime * 0.45f);
            yield return Grab(dir, "m8_fp_aim_pump");
            yield return Wait(pumpGun.pumpTime);
            pumpGun.aiming = false;
            Debug.Log($"[ShotgunShots] mossberg: {pumpGun.ShotsFired} shots, {pumpGun.Pumps} pumps, {pumpGun.ShellsEjected} cases out");
            a.Hotbar.Select(a.Hotbar.items.IndexOf(gun));
            a.thirdPersonOrbit = 0; a.thirdPersonDistance = 2.6f;
            yield return Wait(0.5f);
        }

        // 3. a drive motor
        var motor = rd.parts.FirstOrDefault(p => p.kind == Damageable.Kind.DriveMotor);
        if (motor != null)
        {
            yield return StandAndAim(a, motor, motor.transform.position - body.position, 3f);
            yield return FireUntil(gun, () => motor.Destroyed, 8, a, motor);
            var w = motor.GetComponent<DriveWheel>();
            Debug.Log($"[ShotgunShots] motor {motor.label}: destroyed {motor.Destroyed}, wheel failed {(w != null && w.failed)}");
            yield return Wait(1.5f);
            yield return Grab(dir, "7_motor_smoking");
        }

        // 4. the arm (player run with --rover-config arm)
        if (arm != null)
        {
            var link = arm.parts.FirstOrDefault(p => p.label.Contains("FOREARM")) ?? arm.parts.FirstOrDefault();
            if (link != null)
            {
                yield return StandAndAim(a, link, body.right + fwd * 0.3f, 3f);
                yield return Grab(dir, "8_fp_aim_arm");
                yield return FireUntil(gun, () => link.Destroyed, 10, a, link);
                var br = arm.GetComponent<ArmBreakage>();
                Debug.Log($"[ShotgunShots] arm link {link.label}: destroyed {link.Destroyed}, broken links: {(br != null ? string.Join(",", br.links.Where(l => l.broken).Select(l => l.name)) : "-")}");
                yield return Wait(2f);
                yield return Grab(dir, "9_arm_shot_off");
            }
        }

        // 5. the electronics bay: everything goes down
        if (rd.Electronics != null)
        {
            yield return StandAndAim(a, rd.Electronics, -fwd + body.right * 0.5f, 3f);
            yield return FireUntil(gun, () => rd.Electronics.Destroyed, 16, a, rd.Electronics);
            var sensors = rd.GetComponentsInChildren<Behaviour>().Where(b => b is ImuSensor || b is HorizontalLidarScanner || b is LocationStuff || b is RGBCameraCapture);
            Debug.Log($"[ShotgunShots] electronics: destroyed {rd.Electronics.Destroyed}, power lost {rd.PowerLost}, MotorController enabled {rd.GetComponent<MotorController>().enabled}, " +
                      $"wheels failed {rd.GetComponentsInChildren<DriveWheel>().Count(x => x.failed)}/{rd.GetComponentsInChildren<DriveWheel>().Length}, " +
                      $"sensors enabled: {string.Join(",", sensors.Select(b => b.GetType().Name + "=" + b.enabled))}");
            yield return Wait(2f);
            a.SetView(AstronautController.ViewMode.ThirdPerson); a.thirdPersonDistance = 3.5f; a.thirdPersonOrbit = 30; a.scriptPitch = 15;
            yield return Wait(0.5f);
            yield return Grab(dir, "10_rover_burning");
        }

        // 6. repair
        rd.RepairAll();
        yield return Wait(1f);
        RobotDamage.EnsureAll();
        var all = rd.GetComponentsInChildren<Behaviour>(true).Where(b => b is ImuSensor || b is HorizontalLidarScanner || b is LocationStuff || b is RGBCameraCapture);
        Debug.Log($"[ShotgunShots] repaired: destroyed parts {rd.DestroyedCount}, power lost {rd.PowerLost}, MotorController enabled {rd.GetComponent<MotorController>().enabled}, " +
                  $"wheels failed {rd.GetComponentsInChildren<DriveWheel>().Count(x => x.failed)}, sensors enabled: {string.Join(",", all.Select(b => b.GetType().Name + "=" + b.enabled))}, " +
                  $"arm broken: {(rd.GetComponentInChildren<ArmBreakage>()?.AnyBroken.ToString() ?? "no arm")}");
        yield return Grab(dir, "11_repaired");
        a.scripted = false;
        Debug.Log($"[ShotgunShots] done, {gun.ShotsFired} shots, pictures in {dir}");
        Application.Quit(0);
    }
}
