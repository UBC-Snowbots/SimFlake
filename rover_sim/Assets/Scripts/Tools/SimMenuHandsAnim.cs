using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using UnityEngine;

// SimMenu: --hands-anim <dir> [--hands-anim-only a,b*] [--hands-anim-dt 0.06] [--hands-anim-body Feminine]: the astronaut's hands in
// motion, for looking at them and for numbers. Every case (switching items, the device, the sign, the hammer, pick-ups, each
// pose) runs at 60 frames per game second; every dt a column of pictures goes on the case's contact sheet <dir>/<case>_<page>.png:
// first person | front | right side | behind (cameras fixed to the body) | poses: what a rover's camera (640x480, 69 deg wide)
// sees from 7 m, cropped 1:1. <dir>/<case>.csv has every frame's numbers and [HandsAnim] lines the case's peaks:
//   hand speed / acceleration (wrist in the body's frame), elbow swivel speed (how fast the elbow goes round the line from
//   shoulder to wrist: a flip is thousands of deg/s), wrist off its target, how far the thing in the right hand moves inside the
//   hand in one frame (slide) and how far the hand is from where the thing appears / vanishes (a pop).
// -batchmode with graphics, any rover scene with room (ChassisPlayground, WaypointTask). -nographics: numbers only.
public partial class SimMenu
{
    class HandsCase
    {
        public string name; public Action setup; public float wait, seconds; public (float at, Action act)[] events = new (float, Action)[0];
        public bool rover, low; public Action prep, after;   // prep: 1.2 s before setup
    }

    /// <summary>Tests: the first outfit of a body type (Masculine, Feminine).</summary>
    static void WearBody(AstronautController a, string bodyType)
    {
        var look = a.GetComponent<CharacterLook>();
        look.bodyType = bodyType;
        look.head = look.body = look.legs = look.feet = look.library.Outfits(CharacterParts.Slot.Body, bodyType).First();
        look.Apply();
    }

    System.Collections.IEnumerator HandsAnim(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        float dt = float.TryParse(Arg("--hands-anim-dt"), NumberStyles.Float, CultureInfo.InvariantCulture, out var d) ? d : 0.06f;
        var only = Arg("--hands-anim-only")?.Split(',');
        bool Want(string c) => only == null || only.Any(o => o.EndsWith("*") ? c.StartsWith(o.TrimEnd('*')) : o == c);
        bool graphics = SystemInfo.graphicsDeviceType != UnityEngine.Rendering.GraphicsDeviceType.Null;
        for (int i = 0; i < 150; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[HandsAnim] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true;
        yield return null;
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        string bodyType = Arg("--hands-anim-body");
        if (bodyType != null)
        {
            WearBody(a, bodyType);
            yield return null;
        }
        // open ground 5 m left of where it came in, the sun on its front right
        Vector3 home = a.transform.position - a.transform.right * 5f; float yaw = a.Yaw;
        {
            if (Physics.Raycast(home + Vector3.up * 20, Vector3.down, out var g, 60f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) home.y = g.point.y + 0.05f;
            var sun = FindObjectsOfType<Light>().Where(l => l.type == LightType.Directional).OrderByDescending(l => l.intensity).FirstOrDefault();
            if (sun != null) { Vector3 to = -sun.transform.forward; to.y = 0; if (to.sqrMagnitude > 1e-4f) yaw = Quaternion.LookRotation(to).eulerAngles.y - 40f; }
        }
        a.Teleport(home, yaw);
        a.SetView(AstronautController.ViewMode.FirstPerson);
        a.scriptPitch = 12;
        Time.captureDeltaTime = 1f / 60f;
        yield return Wait(1f);

        int Slot<T>() where T : ActorItem => a.Hotbar.items.FindIndex(x => x is T);
        int dev = Slot<CommandDeviceItem>(), sg = Slot<SignItem>(), empty = ActorHotbar.Slots - 1;
        var device = (CommandDeviceItem)a.Hotbar.items[dev]; var sign = (SignItem)a.Hotbar.items[sg];
        HammerItem hammer = null; RockPickHammer rock = null;
        void Sel(int i) => a.Hotbar.Select(i);
        void GiveHammer()
        {
            if (rock == null) rock = HammerItem.Make("Hands anim hammer", home + a.transform.forward * 0.7f + Vector3.up * 0.1f, RockPickHammer.Lying(yaw + 90));
            hammer = a.Hotbar.items.OfType<HammerItem>().FirstOrDefault();
            if (hammer == null) { rock.GetComponent<ItemPickup>().PickUp(a); hammer = a.Hotbar.items.OfType<HammerItem>().FirstOrDefault(); }
            else Sel(a.Hotbar.items.IndexOf(hammer));
        }
        void LayHammer(float ahead, float side, float turn)
        {
            if (rock == null) rock = HammerItem.Make("Hands anim hammer", home, RockPickHammer.Lying(yaw));
            Vector3 p = a.transform.position + a.transform.forward * ahead + a.transform.right * side ;
            if (Physics.Raycast(p + Vector3.up, Vector3.down, out var gh, 2f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) p = gh.point;
            p += Vector3.up * (RockPickHammer.LyingHeight + 0.02f);
            rock.transform.SetPositionAndRotation(p, RockPickHammer.Lying(a.Yaw + turn));
            rock.Body.position = p; rock.Body.rotation = rock.transform.rotation;
            rock.Body.velocity = rock.Body.angularVelocity = Vector3.zero;
            Sel(empty);
        }
        void DropHammer() { if (hammer != null) { if (a.ItemInHand == hammer) hammer.Reload(); else { Sel(a.Hotbar.items.IndexOf(hammer)); hammer.Reload(); } hammer = null; } }
        GameObject wall = null;
        void Wall(bool on)
        {
            if (wall != null) Destroy(wall);
            if (!on) return;
            wall = GameObject.CreatePrimitive(PrimitiveType.Cube);
            wall.transform.localScale = new Vector3(0.5f, 0.12f, 0.12f);
            wall.transform.SetPositionAndRotation(a.transform.position + a.transform.forward * 0.72f + a.transform.up * 1.25f + a.transform.right * 0.02f, a.transform.rotation);
        }
        ActorItem gun = null;
        void Gun(string label) { GiveGun(a, label); gun = a.Hotbar.Current; }
        var cases = new List<HandsCase>
        {
            new HandsCase { name = "sw_dev_sign", setup = () => Sel(dev), wait = 1f, seconds = 0.9f, events = new (float, Action)[] { (0.06f, () => Sel(sg)) } },
            new HandsCase { name = "sw_sign_dev", setup = () => Sel(sg), wait = 1f, seconds = 0.9f, events = new (float, Action)[] { (0.06f, () => Sel(dev)) } },
            new HandsCase { name = "sw_dev_empty", setup = () => Sel(dev), wait = 1f, seconds = 0.8f, events = new (float, Action)[] { (0.06f, () => Sel(empty)) } },
            new HandsCase { name = "sw_empty_dev", setup = () => Sel(empty), wait = 1f, seconds = 0.8f, events = new (float, Action)[] { (0.06f, () => Sel(dev)) } },
            new HandsCase { name = "sw_fast", setup = () => Sel(dev), wait = 1f, seconds = 1.2f, events = new (float, Action)[] { (0.06f, () => Sel(sg)), (0.14f, () => Sel(empty)), (0.22f, () => Sel(sg)), (0.34f, () => Sel(dev)), (0.5f, () => Sel(sg)) } },
            new HandsCase { name = "sw_dev_pump", setup = () => Sel(dev), wait = 1f, seconds = 1f, events = new (float, Action)[] { (0.06f, () => Gun(ShotgunItem.PumpLabel)) } },
            new HandsCase { name = "sw_pump_pistol", setup = () => Gun(ShotgunItem.PumpLabel), wait = 1.2f, seconds = 1f, events = new (float, Action)[] { (0.06f, () => Gun(PistolItem.Label)) } },
            new HandsCase { name = "sw_pistol_dev", setup = () => Gun(PistolItem.Label), wait = 1.2f, seconds = 0.9f, events = new (float, Action)[] { (0.06f, () => Sel(dev)) } },
            new HandsCase { name = "dev_idle", setup = () => Sel(dev), wait = 1.5f, seconds = 1.8f },
            new HandsCase { name = "dev_send", setup = () => { Sel(dev); device.command = 0; }, wait = 1.5f, seconds = 2.6f, events = new (float, Action)[] { (0.1f, () => device.Primary()) } },
            new HandsCase { name = "dev_next", setup = () => Sel(dev), wait = 1.5f, seconds = 1.2f, events = new (float, Action)[] { (0.1f, () => device.Secondary()), (0.5f, () => device.Secondary()) } },
            new HandsCase { name = "sign_raise", setup = () => Sel(sg), wait = 1.2f, seconds = 1.1f, events = new (float, Action)[] { (0.06f, () => sign.Primary()) } },
            new HandsCase { name = "sign_next", setup = () => { Sel(sg); if (!sign.raised) sign.Primary(); }, wait = 1.5f, seconds = 1.2f, events = new (float, Action)[] { (0.06f, () => sign.Secondary()) } },
            new HandsCase { name = "sign_walk", setup = () => { Sel(sg); if (!sign.raised) sign.Primary(); }, wait = 1.5f, seconds = 1.8f, events = new (float, Action)[] { (0f, () => a.scriptMove = Vector2.up), (1.2f, () => { a.scriptMove = Vector2.zero; }) } },
            new HandsCase { name = "sign_turn", setup = () => { Sel(sg); if (!sign.raised) sign.Primary(); }, wait = 1.5f, seconds = 1.2f, events = new (float, Action)[] { (0.06f, () => a.scriptYawRate = 240), (0.43f, () => a.scriptYawRate = 0) } },
            new HandsCase { name = "sign_lower", setup = () => { Sel(sg); if (!sign.raised) sign.Primary(); }, wait = 1.5f, seconds = 1.3f, events = new (float, Action)[] { (0.06f, () => sign.Primary()) } },
            new HandsCase { name = "sign_low_next", setup = () => { Sel(sg); if (sign.raised) sign.Primary(); }, wait = 1.5f, seconds = 1.8f, events = new (float, Action)[] { (0.06f, () => sign.Secondary()) } },
            new HandsCase { name = "sign_low_walk", setup = () => { Sel(sg); if (sign.raised) sign.Primary(); }, wait = 1.5f, seconds = 1.8f, events = new (float, Action)[] { (0f, () => a.scriptMove = Vector2.up), (1.2f, () => { a.scriptMove = Vector2.zero; }) } },
            new HandsCase { name = "ham_pick", low = true, prep = DropHammer, setup = () => LayHammer(0.75f, 0.1f, 90), wait = 1.2f, seconds = 1.7f, events = new (float, Action)[] { (0.06f, GiveHammer) } },
            new HandsCase { name = "ham_pick2", low = true, prep = DropHammer, setup = () => LayHammer(1.1f, -0.25f, -20), wait = 1.2f, seconds = 1.7f, events = new (float, Action)[] { (0.06f, GiveHammer) } },
            new HandsCase { name = "sw_ham_dev", setup = GiveHammer, wait = 2f, seconds = 0.9f, events = new (float, Action)[] { (0.06f, () => Sel(dev)) } },
            new HandsCase { name = "sw_dev_ham", setup = () => { GiveHammer(); Sel(dev); }, wait = 2f, seconds = 0.9f, events = new (float, Action)[] { (0.06f, GiveHammer) } },
            new HandsCase { name = "ham_walk", setup = GiveHammer, wait = 2f, seconds = 1.5f, events = new (float, Action)[] { (0f, () => a.scriptMove = Vector2.up), (1.2f, () => { a.scriptMove = Vector2.zero; }) } },
            new HandsCase { name = "ham_swing", setup = GiveHammer, wait = 2f, seconds = 1.2f, events = new (float, Action)[] { (0.06f, () => hammer.Primary()) } },
            new HandsCase { name = "ham_hit", setup = () => { GiveHammer(); Wall(true); }, wait = 2f, seconds = 1.2f, events = new (float, Action)[] { (0.06f, () => hammer.Primary()) }, after = () => Wall(false) },
            new HandsCase { name = "ham_down", low = true, setup = GiveHammer, wait = 2f, seconds = 1.5f, events = new (float, Action)[] { (0.06f, () => { hammer.Reload(); hammer = null; }) } },
            new HandsCase { name = "ham_throw", setup = GiveHammer, wait = 2f, seconds = 1.0f, events = new (float, Action)[] { (0.06f, () => { hammer.Secondary(); hammer = null; }) } },
        };
        foreach (var p in ActorPose.All)
        {
            var pose = p;
            cases.Add(new HandsCase
            {
                name = "pose_" + pose.Name.ToLowerInvariant().Replace(' ', '_').Replace("'", ""), rover = true, setup = () => { Sel(dev); }, wait = 1.2f, seconds = 3.6f,
                events = new (float, Action)[] { (0.06f, () => a.Pose = pose), (2.6f, () => a.Pose = null) },
            });
        }
        cases.Add(new HandsCase
        {
            name = "pose_walk", rover = true, setup = () => Sel(empty), wait = 1.2f, seconds = 2.4f,
            events = new (float, Action)[] { (0f, () => a.scriptMove = Vector2.up), (0.4f, () => a.Pose = ActorPose.All[Mathf.Min(4, ActorPose.All.Count - 1)]), (2.2f, () => { a.Pose = null; a.scriptMove = Vector2.zero; }) },
        });

        var view = ViewCamera();
        Camera Cam(string name, float fov)
        {
            var c = new GameObject(name).AddComponent<Camera>();
            c.enabled = false; c.fieldOfView = fov; c.nearClipPlane = 0.02f;
            if (view != null) { c.clearFlags = view.clearFlags; c.backgroundColor = view.backgroundColor; }
            return c;
        }
        Camera front = Cam("Hands front", 36f), side = Cam("Hands side", 36f), back = Cam("Hands back", 36f), far = Cam("Hands rover", 2f * Mathf.Atan(Mathf.Tan(69f * 0.5f * Mathf.Deg2Rad) * 0.75f) * Mathf.Rad2Deg);
        const int W = 240, H = 270, Cols = 8;
        var rt = new RenderTexture(W * 2, H * 2, 24); var small = new RenderTexture(W, H, 0);
        var farRt = new RenderTexture(640, 480, 24);
        float worstAcc = 0; string worstAt = "";

        // the item bar and the pose wheel in motion, 1/60 s a picture (IMGUI: only in a window)
        if (!Application.isBatchMode && Want("hud"))
        {
            Sel(dev); yield return Wait(1f);
            for (int i = 0; i < 26; i++)
            {
                if (i == 2) Sel(sg); if (i == 14) Sel(empty); if (i == 18) Sel(dev);
                yield return Grab(dir, $"hud_bar_{i:00}");
            }
            wheelVec = Vector2.zero; wheelSel = -1; wheelOpen = true;
            for (int i = 0; i < 34; i++)
            {
                if (i == 18) { wheelVec = new Vector2(0.7f, 0.7f); wheelSel = WheelSector(wheelVec); }
                if (i == 26) { wheelVec = new Vector2(0, -0.9f); wheelSel = WheelSector(wheelVec); }
                yield return Grab(dir, $"hud_wheel_{i:00}");
            }
            wheelOpen = false; wheelPicked = wheelSel; a.Pose = ActorPose.All[wheelSel];
            for (int i = 0; i < 12; i++) yield return Grab(dir, $"hud_wheel_close_{i:00}");
            a.Pose = null;
        }

        foreach (var c in cases)
        {
            if (!Want(c.name)) continue;
            a.Pose = null; a.scriptMove = Vector2.zero; a.scriptYawRate = 0; a.scriptPitch = 12;
            a.Teleport(home, yaw);
            yield return Wait(0.3f);
            if (c.prep != null) { c.prep(); yield return Wait(1.2f); }
            c.setup?.Invoke();
            yield return Wait(c.wait);
            var csv = new StringBuilder("t,R_speed,R_acc,L_speed,L_acc,R_elbow_dps,L_elbow_dps,R_off_mm,L_off_mm,slide_mm,wristR_dps,wristL_dps,rx,ry,rz,lx,ly,lz,kneeLx,kneeLy,kneeLz,footLx,footLy,footLz,hipsY,feet\n");
            int rows = c.rover ? 5 : 4;
            Texture2D sheet = null; int col = 0, page = 0, shot = 0, ev = 0;
            void FlushSheet()
            {
                if (sheet == null) return;
                sheet.Apply();
                System.IO.File.WriteAllBytes(System.IO.Path.Combine(dir, $"{c.name}_{page}.png"), sheet.EncodeToPNG());
                Destroy(sheet); sheet = null; col = 0; page++;
            }
            var prev = new Vector3[2]; var prevV = new Vector3[2]; var prevE = new Vector3[2]; var prevR = new Quaternion[2];
            Transform prevModel = null; Vector3 prevLocal = Vector3.zero; bool prevShown = false;
            float pkV = 0, pkA = 0, pkAL = 0, pkE = 0, pkOff = 0, pkOffL = 0, pkSlide = 0, pkW = 0; string pops = ""; float atA = 0, atE = 0, atS = 0;
            float t0 = Time.time; int frame = 0;
            while (true)
            {
                float t = Time.time - t0;
                while (ev < c.events.Length && t >= c.events[ev].at - 1e-4f) c.events[ev++].act();
                yield return new WaitForEndOfFrame();
                // ---- numbers
                float fdt = Mathf.Max(Time.deltaTime, 1e-4f);
                var line = new StringBuilder(); var sp = new float[2]; var ac = new float[2]; var el = new float[2]; var off = new float[2]; var wr = new float[2]; var loc = new Vector3[2];
                for (int k = 0; k < 2; k++)
                {
                    bool right = k == 0;
                    a.ArmBones(right, out var up, out var lo, out var w);
                    var T = a.transform;
                    Vector3 p = T.InverseTransformPoint(w.position), e = T.InverseTransformPoint(lo.position), s = T.InverseTransformPoint(up.position);
                    Vector3 axis = (p - s).normalized, bend = Vector3.ProjectOnPlane(e - s, axis);
                    a.HandFrame(right, out _, out var hr); hr = Quaternion.Inverse(T.rotation) * hr;
                    Vector3 v = (p - prev[k]) / fdt;
                    if (frame > 0) { sp[k] = v.magnitude; wr[k] = Quaternion.Angle(prevR[k], hr) / fdt; }
                    if (frame > 1) ac[k] = (v - prevV[k]).magnitude / fdt;
                    if (frame > 0 && bend.magnitude > 0.03f && prevE[k].magnitude > 0.03f) el[k] = Mathf.Abs(Vector3.SignedAngle(Vector3.ProjectOnPlane(prevE[k], axis), bend, axis)) / fdt;
                    prev[k] = p; prevV[k] = v; prevE[k] = bend; prevR[k] = hr; loc[k] = p;
                    off[k] = !a.HandsBusy && a.HandTargetNow(right, out var tw) ? Vector3.Distance(tw, w.position) * 1000f : 0;
                }
                // the thing in the right hand
                float slide = 0;
                var model = a.ItemInHand != null && a.ItemInHand.WorldModel != null ? a.ItemInHand.WorldModel.transform : null;
                bool shown = model != null && model.gameObject.activeInHierarchy;
                a.HandFrame(true, out var hp, out var hq);
                if (shown)
                {
                    Vector3 l = Quaternion.Inverse(hq) * (model.position - hp);
                    if (prevShown && prevModel == model) slide = (l - prevLocal).magnitude * 1000f;
                    prevLocal = l;
                }
                if (frame > 0 && (shown != prevShown || shown && model != prevModel))
                    pops += $" {(shown ? "+" : "-")}{(shown ? model.name : prevModel != null ? prevModel.name : "?")}@{t:0.00}s hand ({loc[0].x:0.00} {loc[0].y:0.00} {loc[0].z:0.00}) {sp[0]:0.0} m/s;";
                prevShown = shown; prevModel = model;
                csv.Append(string.Format(CultureInfo.InvariantCulture, "{0:0.000},{1:0.00},{2:0.0},{3:0.00},{4:0.0},{5:0},{6:0},{7:0.0},{8:0.0},{9:0.0},{10:0},{11:0},{12:0.000},{13:0.000},{14:0.000},{15:0.000},{16:0.000},{17:0.000}\n",
                    t, sp[0], ac[0], sp[1], ac[1], el[0], el[1], off[0], off[1], slide, wr[0], wr[1], loc[0].x, loc[0].y, loc[0].z, loc[1].x, loc[1].y, loc[1].z).TrimEnd('\n') + a.LegsNow() + "\n");
                pkV = Mathf.Max(pkV, sp[0], sp[1]); if (ac[0] > pkA) { pkA = ac[0]; atA = t; } pkAL = Mathf.Max(pkAL, ac[1]);
                if (Mathf.Max(el[0], el[1]) > pkE) { pkE = Mathf.Max(el[0], el[1]); atE = t; }
                pkOff = Mathf.Max(pkOff, off[0]); pkOffL = Mathf.Max(pkOffL, off[1]); if (slide > pkSlide) { pkSlide = slide; atS = t; } pkW = Mathf.Max(pkW, wr[0], wr[1]);
                if (Mathf.Max(ac[0], ac[1]) > worstAcc) { worstAcc = Mathf.Max(ac[0], ac[1]); worstAt = c.name; }
                // ---- pictures
                if (graphics && t >= shot * dt - 1e-4f)
                {
                    shot++;
                    var T = a.transform; float gy = T.position.y;
                    Vector3 m = T.position + T.up * (c.low ? 0.85f : 1.12f) + T.forward * 0.12f; float dist = c.low ? 3.3f : 2.4f;
                    front.transform.position = m + T.forward * dist * 0.92f - T.right * dist * 0.4f + T.up * 0.25f; front.transform.LookAt(m);
                    side.transform.position = m + T.right * dist + T.up * 0.15f + T.forward * 0.2f; side.transform.LookAt(m);
                    back.transform.position = m - T.forward * dist * 0.85f + T.right * dist * 0.5f + T.up * 0.35f; back.transform.LookAt(m);
                    if (sheet == null)
                    {
                        sheet = new Texture2D(W * Cols, H * rows, TextureFormat.RGB24, false);
                        sheet.SetPixels32(Enumerable.Repeat(new Color32(30, 30, 30, 255), W * Cols * H * rows).ToArray());
                    }
                    var cams = new[] { ViewCamera(), front, side, back };
                    for (int r = 0; r < 4; r++)
                    {
                        if (cams[r] == null) continue;
                        cams[r].targetTexture = rt; cams[r].aspect = (float)W / H; cams[r].Render(); cams[r].targetTexture = null;
                        if (r == 0) cams[r].ResetAspect();
                        Graphics.Blit(rt, small);
                        RenderTexture.active = small;
                        sheet.ReadPixels(new Rect(0, 0, W, H), col * W, (rows - 1 - r) * H);
                    }
                    if (c.rover)
                    {
                        far.transform.position = T.position + T.forward * 7f + Vector3.up * 0.8f; far.transform.LookAt(T.position + Vector3.up * 0.95f);
                        far.targetTexture = farRt; far.aspect = 640f / 480f; far.Render(); far.targetTexture = null;
                        RenderTexture.active = farRt;
                        sheet.ReadPixels(new Rect(320 - W / 2, 240 - H / 2, W, H), col * W, 0);
                    }
                    RenderTexture.active = null;
                    if (++col == Cols) FlushSheet();
                }
                frame++;
                if (t >= c.seconds) break;
                yield return null;
            }
            FlushSheet();
            c.after?.Invoke();
            System.IO.File.WriteAllText(System.IO.Path.Combine(dir, c.name + ".csv"), csv.ToString());
            Debug.Log($"[HandsAnim] {c.name}: hand up to {pkV:0.0} m/s, acc R {pkA:0} (at {atA:0.00} s) L {pkAL:0} m/s2, elbow swivel {pkE:0} deg/s (at {atE:0.00} s), wrist turn {pkW:0} deg/s, " +
                      $"off target R {pkOff:0} L {pkOffL:0} mm, thing slides {pkSlide:0.0} mm/frame (at {atS:0.00} s){(pops.Length > 0 ? "; shown/hidden:" + pops : "")}");
        }
        Time.captureDeltaTime = 0;
        Debug.Log($"[HandsAnim] done, highest acceleration {worstAcc:0} m/s2 in {worstAt}; sheets and csv in {dir}");
        Application.Quit(0);
    }
}
