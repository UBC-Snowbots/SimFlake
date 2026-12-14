using System.Collections.Generic;
using UnityEngine;

// SimMenu: --gun-run-shots <dir> [--gun-run-only double,pump,pistol]: running with each gun held ready (not aiming), at the
// normal run and in parkour mode (the sprint), at 30 frames per game second. Pictures from the side (a camera that keeps pace,
// 2 m to the right) and in first person: <dir>/<gun>_<run|sprint>_<side|fp>_<nn>.png (tools/gun_anim_sheet.sh <dir> makes
// contact sheets). Logs [GunRun] lines per run: how far each wrist slides on the gun (its place in the gun's frame against the
// one standing still: the hands must stay on it; for the shotguns' left hand, how far short of the forend it is), how far the gun bounces against the chest and against the ground, and how
// far it swings (deg). First, standing (ready and aiming): <gun>_stand_<ready|aim>_<side|front|fp>.png and how far each
// shotgun wrist is from its place on the gun. Exit 1 when a wrist slides more than 3 cm on the gun (or is more than 3 cm short of the forend). Any scene with room to run (ChassisPlayground).
public partial class SimMenu
{
    System.Collections.IEnumerator GunRunShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        string only = Arg("--gun-run-only");
        bool Want(string g) => only == null || System.Array.IndexOf(only.Split(','), g) >= 0;
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[GunRun] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        yield return null;
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        var guns = new List<(string name, ActorItem item)>();
        if (Want("double")) { GiveGun(a, ShotgunItem.Label); guns.Add(("double", a.Hotbar.Current)); }
        if (Want("pump")) { GiveGun(a, ShotgunItem.PumpLabel); guns.Add(("pump", a.Hotbar.Current)); }
        if (Want("pistol")) { GiveGun(a, PistolItem.Label); guns.Add(("pistol", a.Hotbar.Current)); }
        foreach (var g in guns) if (g.item == null) { Debug.LogError($"[GunRun] no {g.name}"); Application.Quit(1); yield break; }
        foreach (var g in guns) if (g.item is PistolItem p) p.steady = true;   // no tremor: the numbers are the run's

        // a start 6 m to the left of where the astronaut came in, running away from the rover
        Vector3 home = a.transform.position - a.transform.right * 6f;
        float yaw = a.Yaw - 90f;
        Vector3 Ground(Vector3 p)
        {
            if (Physics.Raycast(p + Vector3.up * 30, Vector3.down, out var h, 80f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) p.y = h.point.y;
            return p;
        }
        a.scriptPitch = 6;
        shotsHideHud = true;
        var view = ViewCamera();
        var side = new GameObject("Gun run camera").AddComponent<Camera>();
        side.enabled = false; side.fieldOfView = 32; side.nearClipPlane = 0.05f;
        if (view != null) { side.clearFlags = view.clearFlags; side.backgroundColor = view.backgroundColor; }
        const float Fps = 30f;
        Time.captureDeltaTime = 1f / Fps;
        var fails = new List<string>();

        // standing, ready and aiming: each hand on its place on the gun? (pictures from the side, the front left and first person)
        var front = new GameObject("Gun stand camera").AddComponent<Camera>();
        front.enabled = false; front.fieldOfView = 32; front.nearClipPlane = 0.05f;
        if (view != null) { front.clearFlags = view.clearFlags; front.backgroundColor = view.backgroundColor; }
        foreach (var (name, item) in guns)
        {
            a.Hotbar.Select(a.Hotbar.items.IndexOf(item));
            a.SetParkour(false);
            a.SetView(AstronautController.ViewMode.FirstPerson);
            a.Teleport(Ground(home) + Vector3.up * 0.05f, yaw);
            a.scriptMove = Vector2.zero; a.scriptRun = false;
            Transform wr = null, wl = null;
            foreach (var b in a.HandBones(true)) { wr = b; break; }
            foreach (var b in a.HandBones(false)) { wl = b; break; }
            foreach (bool aim in new[] { false, true })
            {
                if (item is ShotgunItem sa) sa.aiming = aim; else if (item is PistolItem pa) pa.aiming = aim;
                yield return Wait(1.0f);
                yield return new WaitForEndOfFrame();
                string st = aim ? "aim" : "ready";
                if (item is ShotgunItem sg)
                {
                    float r = Vector3.Distance(wr.position, sg.RightWristTarget), l = Vector3.Distance(wl.position, sg.LeftWristTarget);
                    Debug.Log($"[GunRun] {name} standing {st}: wrist short of its place R {r * 100:0.0} cm, L {l * 100:0.0} cm");
                    if (r > 0.03f) fails.Add($"{name} standing {st}: right wrist {r * 100:0.0} cm short of the grip");
                    if (l > 0.03f) fails.Add($"{name} standing {st}: left wrist {l * 100:0.0} cm short of the forend");
                }
                var tr = a.transform;
                Vector3 c = tr.position + tr.up * 1.2f + tr.forward * 0.25f;
                side.transform.position = c + tr.right * 2.0f + tr.forward * 0.3f + tr.up * 0.1f; side.transform.LookAt(c);
                front.transform.position = c + tr.forward * 1.9f - tr.right * 0.9f + tr.up * 0.25f; front.transform.LookAt(c);
                foreach (var (cam, tag) in new[] { (side, "side"), (front, "front"), ((Camera)null, "fp") })
                {
                    shotCamera = cam;
                    shotPath = System.IO.Path.Combine(dir, $"{name}_stand_{st}_{tag}.png");
                    BeginShot(); EndShot();
                }
            }
            if (item is ShotgunItem s0) s0.aiming = false; else if (item is PistolItem p0) p0.aiming = false;
            yield return Wait(0.6f);
        }
        Destroy(front.gameObject);

        foreach (var (name, item) in guns)
        {
            a.Hotbar.Select(a.Hotbar.items.IndexOf(item));
            foreach (bool parkour in new[] { false, true })
            {
                a.SetParkour(parkour);
                string run = parkour ? "sprint" : "run";
                foreach (bool fp in new[] { false, true })
                {
                    a.SetView(AstronautController.ViewMode.FirstPerson);
                    shotCamera = fp ? null : side;
                    a.Teleport(Ground(home) + Vector3.up * 0.05f, yaw);
                    a.scriptMove = Vector2.zero; a.scriptRun = false;
                    yield return Wait(1.2f);
                    yield return new WaitForEndOfFrame();
                    var m = item.WorldModel != null ? item.WorldModel.transform : null;
                    if (m == null) { Debug.LogError($"[GunRun] {name} has no model"); Application.Quit(1); yield break; }
                    Transform wr = null, wl = null;
                    foreach (var b in a.HandBones(true)) { wr = b; break; }
                    foreach (var b in a.HandBones(false)) { wl = b; break; }
                    Vector3 r0 = m.InverseTransformPoint(wr.position), l0 = m.InverseTransformPoint(wl.position);
                    if (!parkour && !fp)
                    {
                        // the hold's geometry in the eye frame (x right, y up, z ahead), for fitting holds to the arms
                        var L = a.Look;
                        float rr = a.ArmReach(true, out var shR), rl = a.ArmReach(false, out var shL);
                        string E(Vector3 w) { var v = L.InverseTransformPoint(w); return $"({v.x:0.000}, {v.y:0.000}, {v.z:0.000})"; }
                        var rends = item.WorldModel.GetComponentsInChildren<Renderer>();
                        var bb = new Bounds(m.position, Vector3.zero);
                        float zmin = 0, zmax = 0;
                        foreach (var rd in rends) { var b = rd.bounds; foreach (var c in new[] { b.min, b.max }) { float z = m.InverseTransformPoint(c).z; zmin = Mathf.Min(zmin, z); zmax = Mathf.Max(zmax, z); } }
                        Debug.Log($"[GunRun] {name} geometry (eye frame): shoulder R {E(shR)} L {E(shL)}, reach R {rr:0.000} L {rl:0.000}, gun origin {E(m.position)}, " +
                                  $"wrist R {E(wr.position)} L {E(wl.position)}" + (item is ShotgunItem sgx ? $", left target {E(sgx.LeftWristTarget)}" : "") +
                                  $", gun z {zmin:0.00}..{zmax:0.00} (butt {E(m.TransformPoint(new Vector3(0, 0, zmin)))}), root {E(a.transform.position)}");
                    }
                    float shortStand = item is ShotgunItem sg0 ? Vector3.Distance(wl.position, sg0.LeftWristTarget) : 0, shortRun = 0;

                    a.scriptMove = new Vector2(0, 1); a.scriptRun = true;
                    yield return Wait(parkour ? 1.4f : 1.2f);   // up to speed
                    float slipR = 0, slipL = 0, speed = 0; int n = 0, k = 0;
                    float gMin = float.MaxValue, gMax = float.MinValue, cMin = float.MaxValue, cMax = float.MinValue, yMin = float.MaxValue, yMax = float.MinValue, pMin = float.MaxValue, pMax = float.MinValue;
                    float chMin = float.MaxValue, chMax = float.MinValue, jpMin = float.MaxValue, jpMax = float.MinValue, jyMin = float.MaxValue, jyMax = float.MinValue, joMax = 0, pullMax = 0;
                    Transform chest = a.ChestBone;
                    for (float t0 = Time.time; Time.time - t0 < 0.8f;)
                    {
                        yield return new WaitForEndOfFrame();
                        slipR = Mathf.Max(slipR, Vector3.Distance(m.InverseTransformPoint(wr.position), r0));
                        slipL = Mathf.Max(slipL, Vector3.Distance(m.InverseTransformPoint(wl.position), l0));
                        var tr = a.transform;
                        float gy = Vector3.Dot(m.position - tr.position, tr.up);
                        float cy = chest != null ? Vector3.Dot(m.position - chest.position, tr.up) : 0;
                        Vector3 mf = tr.InverseTransformDirection(m.forward);
                        float gyaw = Mathf.Atan2(mf.x, mf.z) * Mathf.Rad2Deg, gpitch = Mathf.Asin(Mathf.Clamp(mf.y, -1, 1)) * Mathf.Rad2Deg;
                        gMin = Mathf.Min(gMin, gy); gMax = Mathf.Max(gMax, gy); cMin = Mathf.Min(cMin, cy); cMax = Mathf.Max(cMax, cy);
                        yMin = Mathf.Min(yMin, gyaw); yMax = Mathf.Max(yMax, gyaw); pMin = Mathf.Min(pMin, gpitch); pMax = Mathf.Max(pMax, gpitch);
                        if (chest != null)
                        {
                            // the chest's twist: its yaw against the body (which axis is "forward" on the bone doesn't matter for a range)
                            Vector3 cf = tr.InverseTransformDirection(chest.rotation * Vector3.forward); if (Mathf.Abs(cf.y) > 0.9f) cf = tr.InverseTransformDirection(chest.rotation * Vector3.right);
                            float cyaw = Mathf.Atan2(cf.x, cf.z) * Mathf.Rad2Deg; chMin = Mathf.Min(chMin, cyaw); chMax = Mathf.Max(chMax, cyaw);
                        }
                        Vector3 jo = a.HeldSwing(out float jp, out float jy);
                        jpMin = Mathf.Min(jpMin, jp); jpMax = Mathf.Max(jpMax, jp); jyMin = Mathf.Min(jyMin, jy); jyMax = Mathf.Max(jyMax, jy); joMax = Mathf.Max(joMax, jo.magnitude);
                        if (item is ShotgunItem sg) shortRun = Mathf.Max(shortRun, Vector3.Distance(wl.position, sg.LeftWristTarget));
                        else if (item is PistolItem pi) pullMax = Mathf.Max(pullMax, pi.LastPullBack);
                        speed += new Vector2(a.Velocity.x, a.Velocity.z).magnitude; n++;
                        if (!fp)
                        {
                            // keep pace: 2 m off the right side, a little ahead, level with the gun
                            Vector3 c = tr.position + tr.up * 1.15f + tr.forward * 0.25f;
                            side.transform.position = c + tr.right * 2.0f + tr.forward * 0.35f + tr.up * 0.1f;
                            side.transform.LookAt(c);
                        }
                        // one picture every second frame (the run's stride is ~0.6 s: a dozen per stride)
                        if ((k++ & 1) == 0)
                        {
                            shotPath = System.IO.Path.Combine(dir, $"{name}_{run}_{(fp ? "fp" : "side")}_{k / 2:00}.png");
                            BeginShot(); EndShot();
                        }
                        yield return null;
                    }
                    a.scriptMove = Vector2.zero; a.scriptRun = false;
                    if (fp) continue;   // numbers from the side runs (the same run)
                    Debug.Log($"[GunRun] {name} {run}: {speed / Mathf.Max(n, 1):0.0} m/s, wrist slides on the gun R {slipR * 100:0.0} cm L {slipL * 100:0.0} cm, " +
                              $"gun bob vs ground {(gMax - gMin) * 100:0.0} cm, vs chest {(cMax - cMin) * 100:0.0} cm, swing yaw {yMax - yMin:0.0} deg pitch {pMax - pMin:0.0} deg; " +
                              $"chest twist {chMax - chMin:0.0} deg; inertia: pitch {jpMin:0.0}..{jpMax:0.0} yaw {jyMin:0.0}..{jyMax:0.0} deg, lag up to {joMax * 100:0.0} cm" + (item is PistolItem ? $"; drawn back for reach up to {pullMax * 100:0.0} cm" : "") +
                              (item is ShotgunItem ? $"; left wrist short of the forend: standing {shortStand * 100:0.0} cm, running up to {shortRun * 100:0.0} cm" : ""));
                    if (slipR > 0.03f) fails.Add($"{name} {run}: right wrist slides {slipR * 100:0.0} cm on the gun");
                    // the shotguns' left hand can't reach the forend at the hip (these arms are short: it never could), so what
                    // counts for it is reaching it in the run carry
                    if (item is ShotgunItem) { if (shortRun > 0.03f) fails.Add($"{name} {run}: left wrist {shortRun * 100:0.0} cm short of the forend"); }
                    else if (slipL > 0.03f) fails.Add($"{name} {run}: left wrist slides {slipL * 100:0.0} cm on the gun");
                }
            }
        }
        a.SetParkour(false);
        Time.captureDeltaTime = 0;
        shotCamera = null;
        Destroy(side.gameObject);
        foreach (var f in fails) Debug.Log($"[GunRun] FAIL {f}");
        Debug.Log($"[GunRun] {(fails.Count == 0 ? "PASS" : "FAIL")}, pictures in {dir}");
        Application.Quit(fails.Count == 0 ? 0 : 1);
    }
}
