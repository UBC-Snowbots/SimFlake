using System.Collections.Generic;
using System.Globalization;
using UnityEngine;

// SimMenu: --gun-motion <dir> [--gun-motion-only double_reload,pump_fire,...] [--gun-motion-dt 0.04] [--gun-motion-pitch 4] [--gun-motion-body Feminine]
// [--gun-motion-set Class.field=1,2,3;...]: every act of the three guns at 60 frames per game second, with numbers per frame:
//  - <dir>/<act>.csv and one "[GunMotion] <act>: ..." line: how far each wrist is from where the gun wants it (mm, max), how far
//    a hand slides on the part it holds (mm, its place in that part's frame), the wrists' peak and 95 % acceleration and rms jerk
//    (m/s^2, m/s^3, in the body's frame), the most an upper arm turns in one frame (deg: an elbow flip), and the gun's biggest
//    step in one frame (mm, deg) and peak acceleration;
//  - with graphics, a picture every dt of four views in a row: first person | right side | front left (body-fixed) | close on the gun from the front left and above,
//    <dir>/<act>_<ms>.png (tools/gun_motion_sheet.sh makes contact sheets).
// --gun-motion-set changes static fields of the gun classes for the run (trying holds out without a rebuild). Any scene.
public partial class SimMenu
{
    static void SetStatics(string spec)
    {
        if (spec == null) return;
        foreach (var part in spec.Split(';'))
        {
            var kv = part.Split('='); if (kv.Length != 2) continue;
            int dot = kv[0].LastIndexOf('.');
            var type = System.Type.GetType(kv[0].Substring(0, dot));
            var fi = type?.GetField(kv[0].Substring(dot + 1), System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic);
            if (fi == null) { Debug.LogError($"[GunMotion] no static {kv[0]}"); continue; }
            var v = System.Array.ConvertAll(kv[1].Split(','), x => float.Parse(x, CultureInfo.InvariantCulture));
            object o = fi.FieldType == typeof(float) ? v[0] : fi.FieldType == typeof(Vector3) ? new Vector3(v[0], v[1], v[2])
                     : fi.FieldType == typeof(Quaternion) ? (object)Quaternion.Euler(v[0], v[1], v[2]) : null;
            if (o != null) fi.SetValue(null, o);
        }
    }

    System.Collections.IEnumerator GunMotion(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        SetStatics(Arg("--gun-motion-set"));
        string only = Arg("--gun-motion-only");
        bool Want(string act) => only == null || System.Array.Exists(only.Split(','), o => act == o || act.StartsWith(o + "_"));
        float F(string arg, float def) => float.TryParse(Arg(arg), NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ? v : def;
        float dt = F("--gun-motion-dt", 0.04f);
        bool pics = SystemInfo.graphicsDeviceType != UnityEngine.Rendering.GraphicsDeviceType.Null;
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[GunMotion] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        yield return null;
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        GiveGun(a, ShotgunItem.Label); var dbl = a.Hotbar.Current as ShotgunItem;
        GiveGun(a, ShotgunItem.PumpLabel); var pmp = a.Hotbar.Current as ShotgunItem;
        GiveGun(a, PistolItem.Label); var pst = a.Hotbar.Current as PistolItem;
        {
            Vector3 p = a.transform.position - a.transform.right * 12f;      // away from the rover (running goes further)
            if (Physics.Raycast(p + Vector3.up * 20, Vector3.down, out var g, 60f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) p.y = g.point.y + 0.05f;
            float yaw = a.Yaw;
            foreach (var l in FindObjectsOfType<Light>())
                if (l.type == LightType.Directional && l.intensity > 0.3f) { Vector3 s = -l.transform.forward; s.y = 0; if (s.sqrMagnitude > 1e-4f) yaw = Quaternion.LookRotation(s).eulerAngles.y - 20f; break; }
            a.Teleport(p, yaw);
        }
        Vector3 home = a.transform.position; float homeYaw = a.Yaw;
        if (Arg("--gun-motion-body") is string bodyType) WearBody(a, bodyType);
        a.scriptPitch = F("--gun-motion-pitch", 4);
        a.SetView(AstronautController.ViewMode.FirstPerson);
        Time.captureDeltaTime = 1f / 60f;
        yield return Wait(1f);

        Transform Bone(string n) { foreach (var t in a.GetComponentsInChildren<Transform>()) if (t.name == n) return t; return null; }
        Transform upR = Bone("UpperArm.R"), loR = Bone("LowerArm.R"), wrR = Bone("Wrist.R"), upL = Bone("UpperArm.L"), loL = Bone("LowerArm.L"), wrL = Bone("Wrist.L");
        {
            // the skeleton from the chest up and the arms' lengths, for fitting holds
            var sb = new System.Text.StringBuilder("[GunMotion] skeleton (body frame):");
            for (var t = upL; t != null && t != a.transform; t = t.parent) { var v = a.transform.InverseTransformPoint(t.position); sb.Append($" {t.name}{v.ToString("F3")}"); }
            foreach (var n in new[] { "Neck", "Head", "Shoulder.R", "UpperArm.R" }) { var t = Bone(n); if (t != null) sb.Append($" {n}{a.transform.InverseTransformPoint(t.position).ToString("F3")} (in {t.parent.name})"); }
            sb.Append($" eye{a.Look.localPosition.ToString("F3")}");
            Debug.Log(sb.ToString());
        }

        const int W = 400, H = 300;
        Camera[] cams = null; RenderTexture rt = null; Texture2D tex = null;
        if (pics)
        {
            var view = ViewCamera();
            Camera Cam(string name) { var c = new GameObject(name).AddComponent<Camera>(); c.enabled = false; c.fieldOfView = 34; c.nearClipPlane = 0.03f; if (view != null) { c.clearFlags = view.clearFlags; c.backgroundColor = view.backgroundColor; } return c; }
            cams = new[] { view, Cam("Gun motion right"), Cam("Gun motion front"), Cam("Gun motion close") };
            cams[3].nearClipPlane = 0.02f;
            rt = new RenderTexture(W, H, 24); tex = new Texture2D(W * 4, H, TextureFormat.RGB24, false);
            var fill = new GameObject("Gun motion fill light").AddComponent<Light>();
            fill.type = LightType.Directional; fill.intensity = 0.6f; fill.shadows = LightShadows.None;
            fill.transform.rotation = Quaternion.Euler(15, homeYaw - 100f, 0);
        }
        void Picture(string name)
        {
            var t = a.transform;
            Vector3 c = t.position + t.up * 1.3f + t.forward * 0.2f;
            cams[1].transform.position = c + t.right * 1.7f + t.up * 0.1f; cams[1].transform.LookAt(c);
            cams[2].transform.position = c + t.forward * 1.45f - t.right * 0.75f + t.up * 0.25f; cams[2].transform.LookAt(c);
            var item = a.Hotbar.Current; var g = item != null && item.WorldModel != null ? item.WorldModel.transform : null;
            Vector3 w = g != null ? g.TransformPoint(new Vector3(0, 0.02f, item is PistolItem ? 0.03f : 0.17f)) : c;
            float r = item is PistolItem ? 0.42f : 0.75f;
            cams[3].transform.position = w + (-t.right * 0.62f + t.up * 0.55f + t.forward * 0.55f) * r; cams[3].transform.LookAt(w);
            for (int k = 0; k < 4; k++)
            {
                if (cams[k] == null) continue;
                cams[k].targetTexture = rt; cams[k].aspect = (float)W / H; cams[k].Render(); cams[k].targetTexture = null;
                if (k == 0) cams[k].ResetAspect();
                RenderTexture.active = rt; tex.ReadPixels(new Rect(0, 0, W, H), k * W, 0); RenderTexture.active = null;
            }
            System.IO.File.WriteAllBytes(System.IO.Path.Combine(dir, name + ".png"), tex.EncodeToPNG());
        }

        System.Collections.IEnumerator Settle(float s) { float t0 = Time.time; while (Time.time - t0 < s) yield return null; }

        // one act: start, then every frame for `seconds`: numbers, a picture every dt
        System.Collections.IEnumerator Act(string act, float seconds, ActorItem item, System.Action start, System.Action<float> during = null)
        {
            if (!Want(act)) { start?.Invoke(); for (float t0 = Time.time; Time.time - t0 < seconds;) { during?.Invoke(Time.time - t0); yield return null; } yield break; }
            var sgun = item as ShotgunItem; var pgun = item as PistolItem;
            var rows = new List<float[]>();
            var acc = new List<float>[] { new List<float>(), new List<float>() };
            Vector3[] p1 = new Vector3[3], p2 = new Vector3[3], a1 = new Vector3[3]; Vector3[] e1 = new Vector3[2]; Quaternion q1 = Quaternion.identity;
            float[] off = new float[2], elbow = new float[2], jerk = new float[2], slideMax = new float[2]; int[] nj = new int[2];
            float gStep = 0, gTurn = 0, gAcc = 0, pull = 0; var holdMin = new Vector3[2]; var holdMax = new Vector3[2]; var holdOn = new Transform[2];
            var csv = new System.Text.StringBuilder("t_ms,offR_mm,offL_mm,wRx,wRy,wRz,wLx,wLy,wLz,gx,gy,gz,gpitch,gyaw,groll,accR,accL,elbR_deg,elbL_deg\n");
            float tStart = Time.time; int n = 0, k = 0;
            start?.Invoke();
            while (true)
            {
                float t = Time.time - tStart;
                during?.Invoke(t);
                yield return new WaitForEndOfFrame();
                t = Time.time - tStart;
                var T = a.transform;
                var m = item != null && item.WorldModel != null && item.WorldModel.activeInHierarchy ? item.WorldModel.transform : null;
                var target = sgun != null ? sgun.LastWristTargets : pgun != null ? pgun.LastWristTargets : (wrR.position, wrL.position);
                pull = Mathf.Max(pull, sgun != null ? sgun.LastPullBack : pgun != null ? pgun.LastPullBack : 0);
                bool held = item != null && a.Hotbar.Current == item;
                float oR = held ? Vector3.Distance(wrR.position, target.Item1) * 1000 : 0, oL = held ? Vector3.Distance(wrL.position, target.Item2) * 1000 : 0;
                off[0] = Mathf.Max(off[0], oR); off[1] = Mathf.Max(off[1], oL);
                Vector3[] p = { T.InverseTransformPoint(wrR.position), T.InverseTransformPoint(wrL.position), m != null ? T.InverseTransformPoint(m.position) : p1[2] };
                Quaternion q = m != null ? Quaternion.Inverse(T.rotation) * m.rotation : q1;
                Vector3[] e = { T.InverseTransformDirection(loR.position - upR.position).normalized, T.InverseTransformDirection(loL.position - upL.position).normalized };
                float[] ac = new float[3], el = new float[2];
                float h = Mathf.Max(Time.deltaTime, 1e-4f);
                if (n >= 1) for (int i = 0; i < 2; i++) { el[i] = Vector3.Angle(e[i], e1[i]); elbow[i] = Mathf.Max(elbow[i], el[i]); }
                if (n >= 1 && m != null && rows.Count > 0) { gStep = Mathf.Max(gStep, (p[2] - p1[2]).magnitude * 1000); gTurn = Mathf.Max(gTurn, Quaternion.Angle(q, q1)); }
                if (n >= 2)
                    for (int i = 0; i < 3; i++)
                    {
                        Vector3 A = (p[i] - 2 * p1[i] + p2[i]) / (h * h); ac[i] = A.magnitude;
                        if (i < 2) { acc[i].Add(ac[i]); if (n >= 3) { jerk[i] += ((A - a1[i]) / h).sqrMagnitude; nj[i]++; } } else gAcc = Mathf.Max(gAcc, ac[2]);
                        a1[i] = A;
                    }
                // a hand on a part: its place in that part's frame may not change
                Transform[] on = { m, sgun != null ? sgun.LeftHandOn : pgun != null ? pgun.LeftHandOn : null };
                for (int i = 0; i < 2; i++)
                {
                    if (on[i] == null || !held) { holdOn[i] = null; continue; }
                    // in metres whatever the part's scale
                    Vector3 v = Quaternion.Inverse(on[i].rotation) * ((i == 0 ? wrR : wrL).position - on[i].position);
                    if (holdOn[i] != on[i]) { holdOn[i] = on[i]; holdMin[i] = holdMax[i] = v; }
                    holdMin[i] = Vector3.Min(holdMin[i], v); holdMax[i] = Vector3.Max(holdMax[i], v);
                    slideMax[i] = Mathf.Max(slideMax[i], (holdMax[i] - holdMin[i]).magnitude * 1000);
                }
                Vector3 eu = q.eulerAngles; float N(float x) => x > 180 ? x - 360 : x;
                rows.Add(null);
                csv.AppendFormat(CultureInfo.InvariantCulture, "{0:0},{1:0.0},{2:0.0},{3:0.0000},{4:0.0000},{5:0.0000},{6:0.0000},{7:0.0000},{8:0.0000},{9:0.0000},{10:0.0000},{11:0.0000},{12:0.00},{13:0.00},{14:0.00},{15:0.0},{16:0.0},{17:0.00},{18:0.00}\n",
                    t * 1000, oR, oL, p[0].x, p[0].y, p[0].z, p[1].x, p[1].y, p[1].z, p[2].x, p[2].y, p[2].z, N(eu.x), N(eu.y), N(eu.z), ac[0], ac[1], el[0], el[1]);
                for (int i = 0; i < 3; i++) { p2[i] = p1[i]; p1[i] = p[i]; }
                e1[0] = e[0]; e1[1] = e[1]; q1 = q; n++;
                if (pics && t >= k * dt - 1e-4f) { Picture($"{act}_{Mathf.RoundToInt(t * 1000):0000}"); k++; }
                if (t >= seconds) break;
                yield return null;
            }
            float P95(List<float> l) { l.Sort(); return l.Count > 0 ? l[Mathf.Min(l.Count - 1, (int)(l.Count * 0.95f))] : 0; }
            float r95 = P95(acc[0]), l95 = P95(acc[1]);
            Debug.Log($"[GunMotion] {act}: wrist off R {off[0]:0} L {off[1]:0} mm | slide on part R {slideMax[0]:0} L {slideMax[1]:0} mm | wrist acc max R {(acc[0].Count > 0 ? acc[0][acc[0].Count - 1] : 0):0} L {(acc[1].Count > 0 ? acc[1][acc[1].Count - 1] : 0):0}, " +
                      $"95% R {r95:0} L {l95:0} m/s2 | jerk rms R {Mathf.Sqrt(jerk[0] / Mathf.Max(1, nj[0])):0} L {Mathf.Sqrt(jerk[1] / Mathf.Max(1, nj[1])):0} m/s3 | upper arm R {elbow[0]:0.0} L {elbow[1]:0.0} deg/frame | gun step {gStep:0} mm {gTurn:0.0} deg, acc {gAcc:0} m/s2 | drawn back {pull * 1000:0} mm");
            System.IO.File.WriteAllText(System.IO.Path.Combine(dir, act + ".csv"), csv.ToString());
        }
        void Pick(ActorItem it) => a.Hotbar.Select(a.Hotbar.items.IndexOf(it));
        int empty = ActorHotbar.Slots - 1;
        bool Any(string g) { if (only == null) return true; foreach (var o in only.Split(',')) if (o.StartsWith(g)) return true; return false; }

        foreach (var (name, gun) in new[] { ("double", dbl), ("pump", pmp) })
        {
            if (gun == null || !Any(name)) continue;
            a.Hotbar.Select(empty); yield return Settle(0.8f);
            yield return Act($"{name}_draw", 1.3f, gun, () => Pick(gun));
            yield return Settle(0.4f);
            yield return Act($"{name}_idle", 3f, gun, null);
            yield return Act($"{name}_turn", 1.2f, gun, null, t => a.scriptYawRate = t < 0.4f ? 180f * Mathf.Sin(Mathf.PI * t / 0.4f) : 0);
            a.scriptYawRate = 0;
            yield return Act($"{name}_aim", 0.6f, gun, () => gun.aiming = true);
            yield return Act($"{name}_aimidle", 2f, gun, null);
            yield return Act($"{name}_fireaim", 0.8f, gun, () => gun.Primary());
            if (gun.pump) { yield return Act($"{name}_cycleaim", gun.pumpTime + 0.3f, gun, () => gun.Primary()); }
            yield return Act($"{name}_unaim", 0.6f, gun, () => gun.aiming = false);
            yield return Act($"{name}_fire", 0.8f, gun, () => gun.Primary());
            if (gun.pump)
            {
                yield return Act($"{name}_cycle", gun.pumpTime + 0.3f, gun, () => gun.Primary());
                yield return Act($"{name}_load", 2.1f, gun, () => gun.Reload());
                yield return Settle(0.5f); while (gun.Reloading) yield return null; yield return Settle(0.5f);
                gun.Primary(); yield return Settle(0.4f); gun.Primary(); yield return Settle(0.8f);
                yield return Act($"{name}_loadstop", 1.4f, gun, () => gun.Reload(), t => { if (t > 0.4f && gun.Reloading) gun.Primary(); });
                yield return Settle(0.5f);
            }
            else
            {
                yield return Act($"{name}_reload", gun.reloadTime + 0.4f, gun, () => gun.Reload());
                gun.Primary(); yield return Settle(0.6f);
                yield return Act($"{name}_reloadone", gun.reloadTime + 0.4f, gun, () => gun.Reload());
            }
            // running: into the carry, a shot out of it, and stopping
            a.scriptMove = new Vector2(0, 1); a.scriptRun = true;
            yield return Act($"{name}_torun", 1.2f, gun, null);
            yield return Act($"{name}_firerun", 0.9f, gun, () => gun.Primary());
            a.scriptMove = Vector2.zero; a.scriptRun = false;
            yield return Act($"{name}_stop", 0.9f, gun, null);
            yield return Settle(0.4f);
            yield return Act($"{name}_stow", 1.1f, gun, () => a.Hotbar.Select(empty));
            a.Teleport(home, homeYaw); yield return Settle(0.3f);
        }
        if (pst != null && Any("pistol"))
        {
            a.Hotbar.Select(empty); yield return Settle(0.8f);
            pst.steady = false;
            yield return Act("pistol_draw", 1.3f, pst, () => Pick(pst));
            yield return Settle(0.3f);
            if (pst.Safe) pst.ToggleSafety();
            yield return Settle(0.6f);
            yield return Act("pistol_idle", 3f, pst, null);
            yield return Act("pistol_turn", 1.2f, pst, null, t => a.scriptYawRate = t < 0.4f ? 180f * Mathf.Sin(Mathf.PI * t / 0.4f) : 0);
            a.scriptYawRate = 0;
            yield return Act("pistol_aim", 0.6f, pst, () => pst.aiming = true);
            yield return Act("pistol_fireaim", 0.6f, pst, () => pst.PullTrigger());
            yield return Act("pistol_unaim", 0.6f, pst, () => pst.aiming = false);
            yield return Act("pistol_fire", 0.6f, pst, () => pst.PullTrigger());
            yield return Act("pistol_safety", 0.5f, pst, () => pst.ToggleSafety());
            pst.ToggleSafety(); yield return Settle(0.5f);
            yield return Act("pistol_rack", 0.8f, pst, () => { pst.rackHeld = false; pst.Reload(); });
            yield return Act("pistol_magdrop", 0.7f, pst, () => pst.MagRelease());
            yield return Act("pistol_maginsert", 1.6f, pst, () => pst.InsertMag());
            pst.rackHeld = true; pst.Reload(); yield return Settle(0.4f); pst.SlideStop(); yield return Settle(0.1f); pst.rackHeld = false; yield return Settle(0.5f);
            yield return Act("pistol_slidestop", 0.6f, pst, () => pst.SlideStop());
            yield return Act("pistol_decock", 1.1f, pst, () => pst.Hammer());
            yield return Act("pistol_cock", 0.7f, pst, () => pst.Hammer());
            yield return Act("pistol_check", 1f, pst, () => pst.checkHeld = true, t => { if (t > 0.5f) pst.checkHeld = false; });
            a.scriptMove = new Vector2(0, 1); a.scriptRun = true;
            yield return Act("pistol_torun", 1.2f, pst, null);
            yield return Act("pistol_firerun", 0.9f, pst, () => pst.PullTrigger());
            a.scriptMove = Vector2.zero; a.scriptRun = false;
            yield return Act("pistol_stop", 0.9f, pst, null);
            yield return Settle(0.4f);
            yield return Act("pistol_stow", 1.1f, pst, () => a.Hotbar.Select(empty));
        }
        Time.captureDeltaTime = 0;
        Debug.Log($"[GunMotion] done, {dir}");
        Application.Quit(0);
    }
}
