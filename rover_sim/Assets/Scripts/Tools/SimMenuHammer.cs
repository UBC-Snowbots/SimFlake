using System.Linq;
using UnityEngine;

// --hammer-item-shots <dir> (windowed, --world Warehouse): the rock pick hammer easter egg (HammerItem) end to end, the astronaut
// scripted: E picks the floor hammer up, swings break the rover's camera, a throw at the rover, picked up again and put down.
// Pictures of each step (third person: the swing in slow motion). Log lines [HammerShots]; ok/FAIL per check, exit 1 on a FAIL.
public partial class SimMenu
{
    // Like StandAndAim, but the ground is found from just above the part (StandAndAim looks down from 20 m: in the Warehouse that's
    // the roof), and the spot must be clear of the rover (capsule check), as near the wanted side as possible.
    System.Collections.IEnumerator StandIndoors(AstronautController a, Damageable part, Vector3 side, float dist)
    {
        Vector3 c = PartCentre(part);
        float a0 = Mathf.Atan2(side.x, side.z);
        for (int k = 0; k < 16; k++)
        {
            float ang = a0 + (k % 2 == 0 ? 1 : -1) * ((k + 1) / 2) * Mathf.PI / 8;
            Vector3 p = c + new Vector3(Mathf.Sin(ang), 0, Mathf.Cos(ang)) * dist;
            if (!Physics.Raycast(new Vector3(p.x, c.y + 1.5f, p.z), Vector3.down, out var g, 4f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) continue;
            p.y = g.point.y + 0.05f;
            if (g.collider.attachedArticulationBody != null) continue;   // that's the rover, not the floor
            bool blocked = Physics.CheckCapsule(p + Vector3.up * 0.35f, p + Vector3.up * 1.6f, 0.25f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)
                           && Physics.OverlapCapsule(p + Vector3.up * 0.35f, p + Vector3.up * 1.6f, 0.25f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)
                                     .Any(col => !col.transform.IsChildOf(a.transform));
            if (blocked) continue;
            a.Teleport(p, a.Yaw);
            yield return Wait(0.3f);
            AimAt(a, c);
            yield return Wait(0.3f);
            AimAt(a, c);
            yield return Wait(0.1f);
            Debug.Log($"[HammerShots] standing {dist} m from {part.label} at {p:F2} (eye {a.Look.position:F2}, part {c:F2})");
            yield break;
        }
        Debug.LogWarning($"[HammerShots] no clear spot {dist} m from {part.label}");
    }

    System.Collections.IEnumerator HammerItemShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        int fails = 0;
        void Check(bool ok, string what) { Debug.Log($"[HammerShots] {(ok ? "ok  " : "FAIL")} {what}"); if (!ok) { fails++; Debug.LogError("[HammerShots] FAIL " + what); } }
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[HammerShots] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        yield return null;
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        var h = FindObjectsOfType<RockPickHammer>().OrderBy(x => x.GetComponent<HammerRos>() == null ? 1 : 0).FirstOrDefault();
        if (h == null) { Debug.LogError("[HammerShots] no hammer in the scene"); Application.Quit(1); yield break; }
        int slots0 = a.Hotbar.items.Count;

        // walk up to it: 1 m away, looking at it
        System.Collections.IEnumerator GoTo(Vector3 target, float dist)
        {
            Vector3 from = target + Vector3.ProjectOnPlane(a.transform.position - target, Vector3.up).normalized * dist;
            if (Physics.Raycast(from + Vector3.up * 5, Vector3.down, out var g, 20f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) from.y = g.point.y + 0.05f;
            a.Teleport(from, a.Yaw);
            yield return Wait(0.3f);
            AimAt(a, target);
            yield return Wait(0.4f);
        }
        a.SetView(AstronautController.ViewMode.FirstPerson);
        yield return GoTo(h.Body.worldCenterOfMass, 1.0f);
        // in reach but looking away: not offered (the crosshair has to be on it)
        float yawOn = a.Yaw, pitchOn = a.scriptPitch;
        a.Teleport(a.transform.position, yawOn + 70f); a.scriptPitch = -10f;
        yield return Wait(0.4f);
        var away = ItemPickup.Nearest(a);
        Check(away == null || away.label != HammerItem.Label, $"in reach, crosshair off it: E would pick up {(away != null ? away.label : "nothing")} (want not the hammer)");
        a.Teleport(a.transform.position, yawOn); a.scriptPitch = pitchOn;
        yield return Wait(0.4f);
        AimAt(a, h.Body.worldCenterOfMass);   // again: the eye moved with the head
        yield return Wait(0.4f);
        var k = ItemPickup.Nearest(a);
        Check(k != null && k.label == HammerItem.Label, $"standing 1 m from the hammer, crosshair on it, E would pick up {(k != null ? k.label : "nothing")}");
        Check(k == null || k.hidden, "no [E] PICK UP prompt (easter egg)");
        yield return Grab(dir, "0_fp_hammer_in_reach");

        // 1. E
        k?.PickUp(a);
        yield return null;
        var it = a.Hotbar.Current as HammerItem;
        Check(it != null && it.Hammer == h && h.Held && h.Body.isKinematic && h.GetComponentsInChildren<Collider>().All(c => !c.enabled || c is CharacterController),
              $"E: {a.Hotbar.Current?.itemName} in hand, the hammer held (kinematic {h.Body.isKinematic}, colliders off)");
        Check(ItemPickup.Nearest(a) == null || ItemPickup.Nearest(a).label != HammerItem.Label, "carried: no longer offered for pick-up");
        Check(ActorItem.AnySecretCarried, "it's a secret item (the Esc menu's damage section shows)");
        if (it == null) { Application.Quit(1); yield break; }
        for (int i = 0; i < 3; i++) { yield return Wait(0.35f); yield return Grab(dir, "0b_fp_picking_up_" + i); }
        a.scriptPitch = 0;
        yield return Wait(1.2f);
        yield return Grab(dir, "1_fp_carried");
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        a.scriptPitch = 5; a.thirdPersonOrbit = 120; a.thirdPersonDistance = 2.4f;
        yield return Wait(0.5f);
        yield return Grab(dir, "1b_tp_carried");

        // 2. the swing, in slow motion from the side
        a.thirdPersonOrbit = 90;
        Time.timeScale = 0.12f;
        it.Primary();
        foreach (var (at, name) in new[] { (0.15f, "2a_tp_windup"), (0.25f, "2b_tp_top"), (0.44f, "2c_tp_strike"), (0.56f, "2d_tp_follow_through") })
        {
            while (it.Swinging && it.SwingTime < at) yield return null;
            yield return Grab(dir, name);
        }
        Time.timeScale = 1f;
        yield return Wait(1f);

        // 3. blows on the rover's camera
        var rd = CurrentRobotDamage();
        if (rd == null) { Check(false, "a damage model on the rover"); Application.Quit(1); yield break; }
        var cam = rd.parts.FirstOrDefault(p => p.kind == Damageable.Kind.Camera) ?? rd.parts.FirstOrDefault();
        Transform body = rd.Electronics != null ? rd.Electronics.transform : rd.transform;
        float hp0 = rd.parts.Sum(p => p.health);
        int blows0 = it.Blows;
        System.Func<bool> broke = () => rd.parts.Any(p => p.Destroyed);
        a.SetView(AstronautController.ViewMode.FirstPerson);
        foreach (float d in new[] { 0.55f, 0.45f, 0.65f, 0.35f })
        {
            yield return StandIndoors(a, cam, body.forward + body.right * 0.3f, d);
            for (int s = 0; s < 8 && !broke(); s++)
            {
                AimAt(a, PartCentre(cam)); yield return null;
                it.Primary();
                yield return Wait(0.38f);
                if (s == 0 && d == 0.55f) yield return Grab(dir, "3a_fp_blow_on_camera");
                yield return Wait(0.65f);
                Debug.Log($"[HammerShots] swing from {d} m at {cam.label}: {(it.Blows > blows0 ? it.LastReport : "missed")}");
            }
            if (broke() || it.Blows - blows0 >= 6) break;
        }
        Check(it.Blows > blows0, $"blows landed: {it.Blows - blows0} in {it.Swings} swings");
        float hp1 = rd.parts.Sum(p => p.health);
        Check(hp1 < hp0, $"the rover's parts took {hp0 - hp1:0} hp; broken: {string.Join(", ", rd.parts.Where(p => p.Destroyed).Select(p => p.label))}");
        Check(broke(), "the blows broke a part");
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        a.thirdPersonOrbit = 150; a.thirdPersonDistance = 2.6f; a.scriptPitch = 10;
        yield return Wait(1.2f);
        yield return Grab(dir, "3b_tp_camera_after");

        // 4. throw it at the rover's body from 3 m
        a.SetView(AstronautController.ViewMode.FirstPerson);
        var bay = rd.parts.FirstOrDefault(p => p.kind == Damageable.Kind.Electronics) ?? cam;
        yield return StandIndoors(a, bay, body.forward - body.right * 0.5f, 3f);
        AimAt(a, PartCentre(bay));
        yield return null;
        int thrown0 = HammerItem.ThrownBlows;
        it.Secondary();
        yield return Wait(0.53f);
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        a.thirdPersonOrbit = 60; a.thirdPersonDistance = 3f;
        yield return Grab(dir, "4a_tp_thrown");
        yield return Wait(3f);
        Check(!a.Hotbar.items.Any(x => x is HammerItem) && a.Hotbar.items.Count == slots0, $"thrown: off the hotbar ({a.Hotbar.items.Count} items, {slots0} before)");
        Check(!h.Held && !h.Body.isKinematic && h.GetComponentsInChildren<MeshCollider>().All(c => c.enabled), "thrown: a physical object again");
        var k2 = h.GetComponent<ItemPickup>();
        Check(k2 != null && k2.enabled && k2.make != null, "thrown: E can pick it up again");
        Debug.Log($"[HammerShots] the throw hit the rover {HammerItem.ThrownBlows - thrown0} times: {HammerItem.LastThrowReport}; the hammer is at {h.transform.position:F2}, on the ground {h.OnGround}");
        yield return Grab(dir, "4b_tp_landed");

        // 5. pick it up again and put it down (R)
        a.SetView(AstronautController.ViewMode.FirstPerson);
        // it lies wherever the throw left it: from the side it can be seen from (a wheel can be in the way)
        ItemPickup again = null;
        for (int side = 0; side < 4 && again == null; side++)
        {
            if (side > 0) a.Teleport(h.transform.position + Quaternion.Euler(0, 90, 0) * Vector3.ProjectOnPlane(a.transform.position - h.transform.position, Vector3.up), a.Yaw);
            yield return GoTo(h.Body.worldCenterOfMass, 0.9f);
            AimAt(a, h.Body.worldCenterOfMass);   // again: the eye moved with the head
            yield return Wait(0.3f);
            again = ItemPickup.Nearest(a);
            if (again != null && again.label != HammerItem.Label) again = null;
            Debug.Log($"[HammerShots] side {side}: E would pick up {(again != null ? again.label : "nothing")}");
        }
        again?.PickUp(a);
        yield return null;
        var it2 = a.Hotbar.Current as HammerItem;
        Check(it2 != null && h.Held, "picked up again");
        yield return Wait(1.8f);       // up from the ground with it
        it2?.Reload();
        yield return Wait(2.5f);       // bent down, let go, it settles
        Check(!h.Held && h.OnGround && h.Body.velocity.magnitude < 0.05f, $"R: put down, lying on the ground (on ground {h.OnGround}, {h.Body.velocity.magnitude:F3} m/s)");
        a.SetView(AstronautController.ViewMode.ThirdPerson);
        a.thirdPersonOrbit = 140; a.scriptPitch = 25;
        yield return Wait(0.5f);
        yield return Grab(dir, "5_tp_put_down");

        Debug.Log($"[HammerShots] done: {(fails == 0 ? "PASS" : fails + " FAILED")} ({dir})");
        Application.Quit(fails == 0 ? 0 : 1);
    }
}
