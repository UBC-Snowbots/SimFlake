using System.Collections;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;

// SimMenu: --loco-shots <dir> [--loco-only walk,run,...] [--loco-body Masculine|Feminine] [--loco-nopics] [--loco-every 4]:
// how the astronaut's whole body moves (AstronautGait.cs and friends). Builds its own flat floor, slopes and steps high above
// the world (striped every half metre, so a sliding foot shows), plays each case at 60 frames per game second from scripted
// input and writes one contact sheet per case (<dir>/<case>.png: top rows from the side, bottom rows from the front left, a
// tile every --loco-every frames) and one [Loco] line per case:
//   slide     how far the sole's contact point moves over the ground while the foot is down, mm per step (mean / worst)
//   sole      the sole's lowest point against the ground while down, mm (lowest .. mean; - = in the ground)
//   jump      the largest change of a joint's turning speed from one frame to the next (deg per frame^2 at 60 fps; a pop is
//             a big one), which joint, when; pelvis the same in mm
//   knee      smallest and largest knee angle (180 = straight)
//   eye       the first-person (or third-person) camera's bob against the body: up / sideways mm, pitch / roll deg
// Checks (exit 1) come from the limits in the case table. Any world with graphics (ChassisPlayground is light).
public partial class SimMenu
{
    /// <summary>Per-frame measurements of one astronaut, after everything has posed it.</summary>
    [DefaultExecutionOrder(1000)]
    class LocoProbe : MonoBehaviour
    {
        public AstronautController a;
        public bool on;
        public float t;
        class Joint { public string name; public Transform b, parent; public Quaternion rel; public Vector3 w; public bool primed, primed2; }
        readonly List<Joint> joints = new List<Joint>();
        class Foot { public Transform b; public Vector3[] sole; public readonly List<(float t, Vector3[] p, float h, int low, string gait)> log = new List<(float, Vector3[], float, int, string)>(); }
        readonly Foot[] feet = new Foot[2];
        Transform hips, chest, head, thighL, shinL, thighR, shinR, footL, footR;
        public float jump, jumpAt; public string jumpJoint; public float hipJump, hipJumpAt;
        public float kneeMin, kneeMax, hipLow, hipHigh; public float kneeMinAt;
        public Vector3 chestMin, chestMax, hipMin, hipMax, headMin, headMax, camMin, camMax, camRotMin, camRotMax;
        public float camJump, camJumpAt, camTurnJump;
        public readonly List<string> trace = new List<string>(), slideLog = new List<string>(); public bool tracing;
        Vector3 hipPrev, hipVel, camPrev, camVel; Vector3 camRotPrev, camRotVel; int frames;
        public int Frames => frames;
        public Camera view;
        public float startYaw;
        public Vector3 travelled, startPos; public float topJointSpeed;

        static readonly (string, string)[] Pairs =
        {
            ("Abdomen", "Hips"), ("Torso", "Abdomen"), ("Chest", "Torso"), ("Neck", "Chest"), ("Head", "Neck"),
            ("UpperArm.L", "Chest"), ("LowerArm.L", "UpperArm.L"), ("UpperArm.R", "Chest"), ("LowerArm.R", "UpperArm.R"),
            ("UpperLeg.L", "Hips"), ("LowerLeg.L", "UpperLeg.L"), ("Foot.L", "LowerLeg.L"),
            ("UpperLeg.R", "Hips"), ("LowerLeg.R", "UpperLeg.R"), ("Foot.R", "LowerLeg.R"),
        };

        public void Bind(AstronautController actor)
        {
            a = actor;
            var root = a.GetComponent<CharacterLook>().skeleton;
            var by = new Dictionary<string, Transform>();
            foreach (var x in root.GetComponentsInChildren<Transform>(true)) if (!by.ContainsKey(x.name)) by[x.name] = x;
            joints.Clear();
            joints.Add(new Joint { name = "Hips", b = by["Hips"], parent = a.transform });
            foreach (var (n, p) in Pairs) joints.Add(new Joint { name = n, b = by[n], parent = by[p] });
            hips = by["Hips"]; chest = by["Chest"]; head = by["Head"];
            thighL = by["UpperLeg.L"]; shinL = by["LowerLeg.L"]; footL = by["LowerLeg.L_end"]; thighR = by["UpperLeg.R"]; shinR = by["LowerLeg.R"]; footR = by["LowerLeg.R_end"];
            // the soles: the lowest vertices of the shoes, in each foot bone's frame
            feet[0] = new Foot { b = by["Foot.L"] }; feet[1] = new Foot { b = by["Foot.R"] };
            var pts = new[] { new List<Vector3>(), new List<Vector3>() };
            var m = new Mesh();
            foreach (var smr in a.GetComponentsInChildren<SkinnedMeshRenderer>())
            {
                if (!smr.gameObject.activeInHierarchy || smr.GetComponentInParent<ActorItem>() != null) continue;
                smr.BakeMesh(m, true);
                foreach (var v in m.vertices)
                {
                    Vector3 w = smr.transform.TransformPoint(v);
                    if (w.y - a.transform.position.y > 0.2f) continue;
                    int k = (w - feet[0].b.position).sqrMagnitude < (w - feet[1].b.position).sqrMagnitude ? 0 : 1;
                    pts[k].Add(feet[k].b.InverseTransformPoint(w));
                }
            }
            Destroy(m);
            for (int k = 0; k < 2; k++)
            {
                float low = float.MaxValue;
                foreach (var p in pts[k]) low = Mathf.Min(low, feet[k].b.TransformPoint(p).y);
                feet[k].sole = pts[k].Where(p => feet[k].b.TransformPoint(p).y < low + 0.012f).Distinct().ToArray();
            }
        }

        public string RigFacts()
        {
            string s = "";
            Vector3 L(Transform x) => a.transform.InverseTransformPoint(x.position);
            var root = a.GetComponent<CharacterLook>().skeleton;
            foreach (var x in root.GetComponentsInChildren<Transform>(true))
            {
                if (x.name.Contains("Index") || x.name.Contains("Middle") || x.name.Contains("Ring") || x.name.Contains("Pinky") || x.name.Contains("Thumb") || x.name.StartsWith("Part ") || x.GetComponent<Renderer>() != null) continue;
                Vector3 f = a.transform.InverseTransformDirection(x.forward), u = a.transform.InverseTransformDirection(x.up);
                s += $"\n   {x.parent.name}/{x.name} {L(x):F3} fwd {f:F2} up {u:F2}";
            }
            for (int k = 0; k < 2; k++)
            {
                Vector3 lo = Vector3.one * 9, hi = Vector3.one * -9;
                foreach (var p in feet[k].sole) { var q = a.transform.InverseTransformPoint(feet[k].b.TransformPoint(p)); lo = Vector3.Min(lo, q); hi = Vector3.Max(hi, q); }
                s += $"\n   sole {(k == 0 ? "L" : "R")}: {feet[k].sole.Length} points, {lo:F3} .. {hi:F3}, ankle {L(feet[k].b):F3}";
            }
            return s;
        }

        public void Begin()
        {
            on = true; t = 0; frames = 0; jump = hipJump = camJump = camTurnJump = topJointSpeed = 0; jumpJoint = "-"; kneeMin = 999; kneeMax = 0;
            hipLow = float.MaxValue; hipHigh = float.MinValue; trace.Clear(); slideLog.Clear();
            chestMin = hipMin = headMin = camMin = camRotMin = Vector3.one * 1e9f; chestMax = hipMax = headMax = camMax = camRotMax = Vector3.one * -1e9f;
            foreach (var j in joints) j.primed = j.primed2 = false;
            foreach (var f in feet) f.log.Clear();
            startPos = a.transform.position;
        }

        static Vector3 RotVec(Quaternion q)
        {
            if (q.w < 0) q = new Quaternion(-q.x, -q.y, -q.z, -q.w);
            float s = Mathf.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
            if (s < 1e-9f) return Vector3.zero;
            return new Vector3(q.x, q.y, q.z) / s * (2f * Mathf.Atan2(s, q.w) * Mathf.Rad2Deg);
        }

        public static float GroundUnder(Vector3 p, Transform self)
        {
            float best = float.NaN;
            foreach (var h in Physics.RaycastAll(p + Vector3.up * 0.6f, Vector3.down, 3f, ~0, QueryTriggerInteraction.Ignore))
            {
                if (h.collider.transform.IsChildOf(self)) continue;
                if (float.IsNaN(best) || h.point.y > best) best = h.point.y;
            }
            return best;
        }

        static float Knee(Transform h, Transform k, Transform f) => Vector3.Angle(h.position - k.position, f.position - k.position);

        void LateUpdate()
        {
            if (!on || a == null) return;
            float dt = Time.deltaTime; if (dt <= 0) return;
            t += dt; frames++;
            float js = 0; string jn = "-";
            foreach (var j in joints)
            {
                var rel = Quaternion.Inverse(j.parent.rotation) * j.b.rotation;
                if (j.primed)
                {
                    Vector3 w = RotVec(rel * Quaternion.Inverse(j.rel));
                    topJointSpeed = Mathf.Max(topJointSpeed, w.magnitude);
                    if (j.primed2) { float d = (w - j.w).magnitude; if (d > js) { js = d; jn = j.name; } if (d > jump) { jump = d; jumpAt = t; jumpJoint = j.name; } }
                    j.w = w; j.primed2 = true;
                }
                j.rel = rel; j.primed = true;
            }
            Vector3 hp = a.transform.InverseTransformPoint(hips.position), cp = a.transform.InverseTransformPoint(chest.position), dp = a.transform.InverseTransformPoint(head.position);
            Vector3 hv = hp - hipPrev; if (frames > 2) { float d = (hv - hipVel).magnitude; if (d > hipJump) { hipJump = d; hipJumpAt = t; } }
            hipVel = hv; hipPrev = hp;
            hipMin = Vector3.Min(hipMin, hp); hipMax = Vector3.Max(hipMax, hp); chestMin = Vector3.Min(chestMin, cp); chestMax = Vector3.Max(chestMax, cp);
            headMin = Vector3.Min(headMin, dp); headMax = Vector3.Max(headMax, dp);
            float kl = Knee(thighL, shinL, footL), kr = Knee(thighR, shinR, footR);
            if (Mathf.Min(kl, kr) < kneeMin) { kneeMin = Mathf.Min(kl, kr); kneeMinAt = t; }
            kneeMax = Mathf.Max(kneeMax, Mathf.Max(kl, kr));
            foreach (var f in feet)
            {
                var w = new Vector3[f.sole.Length]; int low = 0; float hl = float.MaxValue;
                for (int i = 0; i < w.Length; i++) { w[i] = f.b.TransformPoint(f.sole[i]); if (w[i].y < w[low].y) low = i; }
                // on a slope the lowest point isn't the closest one: check the ends too
                for (int i = 0; i < w.Length; i += Mathf.Max(1, w.Length / 8)) { float g = GroundUnder(w[i], a.transform); if (!float.IsNaN(g) && w[i].y - g < hl) { hl = w[i].y - g; low = i; } }
                { float g = GroundUnder(w[low], a.transform); if (!float.IsNaN(g)) hl = Mathf.Min(hl, w[low].y - g); }
                f.log.Add((t, w, hl, low, tracing ? a.FootState(f == feet[0] ? 0 : 1) : null));
            }
            if (view != null)
            {
                Vector3 c = a.transform.InverseTransformPoint(view.transform.position), e = (Quaternion.Inverse(Quaternion.Euler(a.Pitch, a.Yaw, 0)) * view.transform.rotation).eulerAngles;
                for (int i = 0; i < 3; i++) if (e[i] > 180) e[i] -= 360;
                camMin = Vector3.Min(camMin, c); camMax = Vector3.Max(camMax, c); camRotMin = Vector3.Min(camRotMin, e); camRotMax = Vector3.Max(camRotMax, e);
                Vector3 cw = view.transform.position, cv = cw - camPrev; if (frames > 2) { float d = (cv - camVel).magnitude; if (d > camJump) { camJump = d; camJumpAt = t; } }
                camVel = cv; camPrev = cw;
                Vector3 rv = e - camRotPrev; if (frames > 2) camTurnJump = Mathf.Max(camTurnJump, (rv - camRotVel).magnitude);
                camRotVel = rv; camRotPrev = e;
            }
            if (tracing)
                trace.Add($"{t:0.000}\t{a.Velocity.magnitude:0.00}\t{hp.x * 1000:0}\t{hp.y * 1000:0}\t{hp.z * 1000:0}\t{kl:0}\t{kr:0}\t{feet[0].log[feet[0].log.Count - 1].h * 1000:0}\t{feet[1].log[feet[1].log.Count - 1].h * 1000:0}\t{js:0.0} {jn}\t{a.FootState(0)}\t{a.FootState(1)}");
        }

        /// <summary>Slide per step, sole heights while down.</summary>
        public void Contacts(out float mean, out float worst, out float lowest, out float level, out int steps, float contact = 0.012f)
        {
            mean = worst = 0; steps = 0; lowest = float.MaxValue; float sum = 0, hs = 0; int hn = 0;
            var all = feet.SelectMany(f => f.log.Select(x => x.h)).OrderBy(x => x).ToList();
            float lvl = all.Count > 0 ? all[all.Count / 20] : 0;
            foreach (var f in feet)
            {
                float s = 0; int run = 0;
                for (int i = 0; i <= f.log.Count; i++)
                {
                    bool down = i < f.log.Count && f.log[i].h < lvl + contact;
                    if (down)
                    {
                        lowest = Mathf.Min(lowest, f.log[i].h); hs += f.log[i].h; hn++;
                        if (run > 0) { int k = f.log[i - 1].low; Vector3 d = f.log[i].p[k] - f.log[i - 1].p[k]; d.y = 0; s += d.magnitude; if (tracing) slideLog.Add($"{(f == feet[0] ? "L" : "R")}\t{f.log[i].t:0.000}\t{f.log[i].h * 1000:0.0}\t{d.magnitude * 1000:0.0}\t{Vector3.Dot(d, f.b.root.forward) * 1000:0.0}\t{k}\t{f.sole[k] * 1000:F0}\t{f.log[i].gait}"); }
                        run++;
                    }
                    else { if (run >= 3) { steps++; sum += s; worst = Mathf.Max(worst, s); } run = 0; s = 0; }
                }
            }
            mean = steps > 0 ? sum / steps : 0; level = hn > 0 ? hs / hn : 0;
        }
    }

    IEnumerator LocoShots(string dir)
    {
        System.IO.Directory.CreateDirectory(dir);
        string only = Arg("--loco-only"), bodyType = Arg("--loco-body");
        bool Want(string n) => only == null || only.Split(',').Any(o => n == o || o.EndsWith("*") && n.StartsWith(o.TrimEnd('*')));
        bool pics = Arg("--loco-shots") != null && System.Array.IndexOf(System.Environment.GetCommandLineArgs(), "--loco-nopics") < 0
                    && SystemInfo.graphicsDeviceType != UnityEngine.Rendering.GraphicsDeviceType.Null;
        bool traces = System.Array.IndexOf(System.Environment.GetCommandLineArgs(), "--loco-trace") >= 0;
        int every = int.TryParse(Arg("--loco-every"), out var ev) ? ev : 4;
        // --loco-repeat n: every case n times, each after standing 0.53 s longer (weight shift, breathing and gaze are elsewhere then)
        int repeat = int.TryParse(Arg("--loco-repeat"), out var rep) ? Mathf.Max(1, rep) : 1;
        int tw = int.TryParse(Arg("--loco-tile"), out var tw0) ? tw0 : 190;
        for (int i = 0; i < 60; i++) yield return null;
        CycleControl();
        var a = Actor.Current as AstronautController;
        if (a == null) { Debug.LogError("[Loco] no astronaut"); Application.Quit(1); yield break; }
        a.scripted = true; shotsHideHud = true;
        a.GetComponent<ActorHealth>().enabled = true;
        var look = a.GetComponent<CharacterLook>();
        if (bodyType != null)
        {
            look.bodyType = bodyType; look.head = look.body = look.legs = look.feet = bodyType == "Feminine" ? "Worker" : "Casual";
            look.Apply();
        }
        if (a.Hotbar.items.Count == 0) a.Hotbar.Refresh();
        if (System.Array.IndexOf(System.Environment.GetCommandLineArgs(), "--loco-item") < 0) a.Hotbar.Select(a.Hotbar.items.Count);   // empty hands
        int fps = int.TryParse(Arg("--loco-fps"), out var fps0) ? fps0 : 60;      // (the jump limits are for 60)
        Time.captureDeltaTime = 1f / fps;
        for (int i = 0; i < 30; i++) yield return null;

        // the floor: 80 x 40 m, stripes every 0.5 m; a slope up (15 and 25 deg) and a flight of 0.17 m steps
        Vector3 O = new Vector3(300, 120, 300);
        var grey = new Material(a.suitMain) { color = new Color(0.62f, 0.62f, 0.6f) }; var dark = new Material(grey) { color = new Color(0.36f, 0.38f, 0.42f) };
        GameObject Box(string n, Vector3 c, Quaternion r, Vector3 size, Material m, bool solid)
        {
            var g = GameObject.CreatePrimitive(PrimitiveType.Cube); g.name = n;
            g.transform.SetPositionAndRotation(c, r); g.transform.localScale = size; g.GetComponent<Renderer>().sharedMaterial = m;
            if (!solid) DestroyImmediate(g.GetComponent<Collider>());
            return g;
        }
        Box("Loco floor", O + Vector3.down * 0.5f, Quaternion.identity, new Vector3(80, 1, 40), grey, true);
        for (float x = -40; x <= 40; x += 0.5f) Box("stripe", O + new Vector3(x, 0, 0), Quaternion.identity, new Vector3(0.03f, 0.002f, 40), dark, false);
        for (float z = -20; z <= 20; z += 0.5f) Box("stripe", O + new Vector3(0, 0, z), Quaternion.identity, new Vector3(80, 0.002f, 0.03f), dark, false);
        void Slope(Vector3 foot, float deg)
        {
            var r = Quaternion.Euler(-deg, 0, 0); const float L = 14f;
            Box($"Loco slope {deg}", foot + r * new Vector3(0, -0.5f, L / 2), r, new Vector3(4, 1, L), grey, true);
            for (float s = 0; s <= L; s += 0.5f) Box("stripe", foot + r * new Vector3(0, 0, s), r, new Vector3(4, 0.002f, 0.03f), dark, false);
        }
        Slope(O + new Vector3(-30, 0, 5), 15); Slope(O + new Vector3(-20, 0, 5), 25);
        for (int i = 0; i < 12; i++) Box("Loco step", O + new Vector3(-10, 0.17f * (i + 1) - 0.5f, 5 + 0.3f * i + 3f), Quaternion.identity, new Vector3(4, 1, 6), i % 2 == 0 ? grey : dark, true);
        var block = Box("Loco block", O + new Vector3(0, 0.6f, 14), Quaternion.identity, new Vector3(4, 1.2f, 3), grey, true);
        Physics.SyncTransforms();

        var view = ViewCamera();
        Camera Cam(string n)
        {
            var c = new GameObject(n).AddComponent<Camera>();
            c.enabled = false; c.fieldOfView = 17f; c.nearClipPlane = 0.5f; c.farClipPlane = 300;
            if (view != null) { c.clearFlags = CameraClearFlags.SolidColor; c.backgroundColor = new Color(0.62f, 0.72f, 0.82f); }
            return c;
        }
        var side = Cam("Loco side"); var front = Cam("Loco front");
        int th = Mathf.RoundToInt(tw * 1.42f); const int Cols = 10;
        foreach (var (c, inten) in new[] { (side, 0.55f), (front, 0.3f) }) { var l = c.gameObject.AddComponent<Light>(); l.type = LightType.Directional; l.intensity = inten; l.shadows = LightShadows.None; l.color = Color.white; }
        var rt = new RenderTexture(tw, th, 24) { antiAliasing = 4 };
        var probe = gameObject.AddComponent<LocoProbe>();
        probe.view = view; probe.tracing = traces;
        a.Teleport(O + Vector3.up * 0.05f, 0);
        a.SetView(AstronautController.ViewMode.FirstPerson); a.scriptPitch = 0;
        for (int i = 0; i < 90; i++) yield return null;
        probe.Bind(a);
        Debug.Log($"[Loco] rig {look.bodyType}: {probe.RigFacts()}");
        var fails = new List<string>();

        // one case: stand 1 s (unless moving in), then the script (times in s) while measuring
        IEnumerator Case(string n, Vector3 at, float yaw, float dur, bool warm, float maxSlide, float maxJump, params (float t, System.Action act)[] acts)
        {
            if (!Want(n)) yield break;
            for (int k = 0; k < repeat; k++) yield return CaseOnce(repeat > 1 ? $"{n}_{k}" : n, k * 0.53f, at, yaw, dur, warm, maxSlide, maxJump, acts);
        }
        IEnumerator CaseOnce(string n, float wait, Vector3 at, float yaw, float dur, bool warm, float maxSlide, float maxJump, (float t, System.Action act)[] acts)
        {
            a.scriptMove = Vector2.zero; a.scriptRun = a.scriptCrouch = false; a.scriptYawRate = 0; a.scriptPitch = 0;
            a.SetParkour(false); a.SetView(AstronautController.ViewMode.FirstPerson); a.thirdPersonOrbit = 0; a.thirdPersonDistance = 2.6f;
            a.Teleport(at + Vector3.up * 0.03f, yaw);
            for (int i = 0; i < 100 + Mathf.RoundToInt(wait * fps); i++) yield return null;
            int next = 0;
            if (warm)   // steady state: the first act starts it, 1.6 s to settle
            {
                acts[0].act(); next = 1;
                for (int i = 0; i < fps * 8 / 5; i++) yield return null;
            }
            float groundY = at.y;
            probe.startYaw = yaw; probe.Begin();
            int N = Mathf.RoundToInt(dur * fps), tiles = pics ? (N + every - 1) / every : 0, rows = Mathf.Max(1, (tiles + Cols - 1) / Cols);
            var sheet = pics ? new Texture2D(Cols * tw, rows * 2 * th, TextureFormat.RGB24, false) : null;
            Vector3 F = Quaternion.Euler(0, yaw, 0) * Vector3.forward, R = Quaternion.Euler(0, yaw, 0) * Vector3.right;
            Vector3 pos0 = a.transform.position;
            for (int f = 0; f < N; f++)
            {
                while (next < acts.Length && acts[next].t <= f / (float)fps + 1e-4f) acts[next++].act();
                if (pics && f % every == 0)
                {
                    yield return new WaitForEndOfFrame();
                    int k = f / every, col = k % Cols, row = k / Cols;
                    Vector3 c = a.IsLimp ? a.HipsPosition : a.transform.position;
                    float gy = LocoProbe.GroundUnder(c + Vector3.up * 0.2f, a.transform); if (float.IsNaN(gy) || a.transform.position.y - gy > 0.02f && Mathf.Abs(F.y) < 1e-3f) gy = Mathf.Min(float.IsNaN(gy) ? c.y : gy, c.y);
                    c.y = Mathf.Lerp(gy, a.IsLimp ? gy : c.y, 0.0f) + 0.98f;
                    side.transform.position = c + R * 7.5f + Vector3.up * 0.35f; side.transform.LookAt(c);
                    front.transform.position = c + (F * 0.8f - R * 0.6f) * 7.5f + Vector3.up * 0.9f; front.transform.LookAt(c);
                    for (int q = 0; q < 2; q++)
                    {
                        var cam = q == 0 ? side : front;
                        cam.targetTexture = rt; cam.aspect = (float)tw / th; cam.Render(); cam.targetTexture = null;
                        RenderTexture.active = rt;
                        sheet.ReadPixels(new Rect(0, 0, tw, th), col * tw, (2 * rows - 1 - (row + q * rows)) * th, false);
                        RenderTexture.active = null;
                    }
                }
                yield return null;
            }
            probe.on = false;
            if (sheet != null) { sheet.Apply(); System.IO.File.WriteAllBytes(System.IO.Path.Combine(dir, n + ".png"), sheet.EncodeToPNG()); Destroy(sheet); }
            probe.Contacts(out float mean, out float worst, out float low, out float level, out int steps);
            Vector3 cr = probe.camMax - probe.camMin, ce = probe.camRotMax - probe.camRotMin, hr = probe.hipMax - probe.hipMin, chr = probe.chestMax - probe.chestMin, hd = probe.headMax - probe.headMin;
            Debug.Log($"[Loco] {n,-14} slide {mean * 1000,5:0.0} / {worst * 1000,5:0.0} mm ({steps} steps) | sole {low * 1000,5:0.0} .. {level * 1000,5:0.0} mm | jump {probe.jump,5:0.0} {probe.jumpJoint} at {probe.jumpAt:0.00} s, " +
                      $"pelvis {probe.hipJump * 1000:0.0} mm at {probe.hipJumpAt:0.00} | knee {probe.kneeMin:0} (at {probe.kneeMinAt:0.00}) .. {probe.kneeMax:0} | " +
                      $"pelvis up {hr.y * 1000:0} side {hr.x * 1000:0} fwd {hr.z * 1000:0}, chest {chr.y * 1000:0.0}/{chr.x * 1000:0.0}/{chr.z * 1000:0.0}, head {hd.y * 1000:0}/{hd.x * 1000:0}/{hd.z * 1000:0} mm | " +
                      $"eye up {cr.y * 1000:0} side {cr.x * 1000:0} fwd {cr.z * 1000:0} mm, pitch {ce.x:0.0} roll {ce.z:0.0} yaw {ce.y:0.0} deg, jump {probe.camJump * 1000:0.0} mm at {probe.camJumpAt:0.00} | went {(a.transform.position - pos0).magnitude:0.00} m, speed {new Vector2(a.Velocity.x, a.Velocity.z).magnitude:0.00}");
            if (traces) System.IO.File.WriteAllLines(System.IO.Path.Combine(dir, n + ".slide.tsv"), probe.slideLog);
            if (traces) System.IO.File.WriteAllLines(System.IO.Path.Combine(dir, n + ".tsv"), new[] { "t\tv\thipx\thipy\thipz\tkneeL\tkneeR\tsoleL\tsoleR\tjump" }.Concat(probe.trace));
            if (maxSlide > 0 && worst * 1000 > maxSlide) fails.Add($"{n}: a planted foot slides {worst * 1000:0} mm");
            if (maxJump > 0 && probe.jump > maxJump) fails.Add($"{n}: {probe.jumpJoint} jumps {probe.jump:0.0} deg/frame^2 at {probe.jumpAt:0.00} s");
        }
        System.Action Go(float x, float z, bool run = false) => () => { a.scriptMove = new Vector2(x, z); a.scriptRun = run; };
        System.Action Turn(float rate) => () => a.scriptYawRate = rate;
        System.Action Jump = () => a.scriptJump = true;
        System.Action Crouch(bool on) => () => a.scriptCrouch = on;
        Vector3 S0 = O + new Vector3(0, 0, -15), SX = O + new Vector3(20, 0, 0);

        yield return Case("idle", SX, 0, 12f, false, 25, 1.5f);
        // steady gaits
        yield return Case("walk", S0, 0, 2f, true, 15, 12, (0, Go(0, 1)));
        yield return Case("run", S0, 0, 1.33f, true, 25, 18, (0, Go(0, 1, true)));
        yield return Case("back", SX, 0, 2f, true, 15, 12, (0, Go(0, -1)));
        yield return Case("right", SX, 0, 2f, true, 15, 12, (0, Go(1, 0)));
        yield return Case("left", SX, 0, 2f, true, 15, 12, (0, Go(-1, 0)));
        yield return Case("diag_fr", SX, 0, 2f, true, 15, 12, (0, Go(1, 1)));
        yield return Case("diag_bl", SX, 0, 2f, true, 20, 12, (0, Go(-1, -1)));
        yield return Case("run_right", SX, 0, 1.33f, true, 25, 18, (0, Go(1, 0, true)));
        yield return Case("run_back", SX, 0, 1.33f, true, 25, 18, (0, Go(0, -1, true)));
        yield return Case("walk_arc", S0, 0, 2f, true, 25, 14, (0, () => { a.scriptMove = new Vector2(0, 1); a.scriptYawRate = 60; }));
        yield return Case("crouch_walk", S0, 0, 2f, true, 15, 12, (0, () => { a.scriptMove = new Vector2(0, 1); a.scriptCrouch = true; }));
        yield return Case("slope_up", O + new Vector3(-30, 0.8f, 8), 0, 2f, true, 20, 14, (0, Go(0, 1)));
        yield return Case("slope_down", O + new Vector3(-30, 3.4f, 17), 180, 2f, true, 20, 14, (0, Go(0, 1)));
        yield return Case("slope25_up", O + new Vector3(-20, 1.0f, 7), 0, 2f, true, 20, 14, (0, Go(0, 1)));
        yield return Case("slope_side", O + new Vector3(-31.8f, 2.0f, 12), 90, 1.0f, false, 25, 14, (0, Go(0, 1)));
        yield return Case("steps_up", O + new Vector3(-10, 0, 3), 0, 3f, false, 30, 20, (0, Go(0, 1)));
        yield return Case("steps_down", O + new Vector3(-10, 2.04f, 10.6f), 180, 3f, false, 30, 20, (0, Go(0, 1)));
        // transitions
        yield return Case("start_stop", S0, 0, 3f, false, 25, 14, (0.2f, Go(0, 1)), (1.6f, Go(0, 0)));
        yield return Case("tap", S0, 0, 1.6f, false, 25, 14, (0.2f, Go(0, 1)), (0.35f, Go(0, 0)));
        yield return Case("run_stop", S0, 0, 3f, false, 40, 20, (0.2f, Go(0, 1, true)), (1.6f, Go(0, 0)));
        yield return Case("walk_run_walk", S0, 0, 3f, true, 30, 20, (0, Go(0, 1)), (0.4f, Go(0, 1, true)), (1.8f, Go(0, 1)));
        yield return Case("reverse", SX, 0, 2.6f, true, 30, 20, (0, Go(0, 1)), (0.5f, Go(0, -1)));
        yield return Case("left_right", SX, 0, 2.6f, true, 60, 20, (0, Go(-1, 0)), (0.5f, Go(1, 0)));
        yield return Case("turn_slow", SX, 0, 3f, false, 25, 14, (0.2f, Turn(60)), (2.2f, Turn(0)));
        // (turned further than an ankle lets it, a foot swivels on its ball: that counts as slide here)
        yield return Case("turn_fast", SX, 0, 2f, false, 60, 20, (0.2f, Turn(400)), (0.65f, Turn(0)));
        yield return Case("turn_small", SX, 0, 2f, false, 25, 10, (0.2f, Turn(60)), (0.6f, Turn(0)));
        yield return Case("crouch", SX, 0, 2.6f, false, 25, 14, (0.2f, Crouch(true)), (1.4f, Crouch(false)));
        yield return Case("jump", SX, 0, 1.6f, false, 40, 30, (0.2f, Jump));
        yield return Case("jump_run", S0, 0, 1.6f, true, 40, 30, (0, Go(0, 1, true)), (0.2f, Jump));
        yield return Case("jump_walk", S0, 0, 1.6f, true, 40, 30, (0, Go(0, 1)), (0.2f, Jump));
        yield return Case("drop", O + new Vector3(0, 1.2f, 15f), 0, 2f, false, 0, 0, (0f, Go(0, 1)), (0.75f, Go(0, 0)));
        // parkour
        yield return Case("sprint", S0, 0, 1f, true, 30, 25, (0, () => { a.SetParkour(true); a.scriptMove = new Vector2(0, 1); a.scriptRun = true; }));
        yield return Case("sprint_start", S0, 0, 1.6f, false, 40, 30, (0, () => a.SetParkour(true)), (0.1f, Go(0, 1, true)));
        yield return Case("sprint_stop", S0, 0, 2f, true, 40, 30, (0, () => { a.SetParkour(true); a.scriptMove = new Vector2(0, 1); a.scriptRun = true; }), (0.3f, Go(0, 0)));
        yield return Case("mantle", O + new Vector3(0, 0, 9.4f), 0, 2.2f, false, 0, 0, (0, () => a.SetParkour(true)), (0.05f, Go(0, 1)), (1.05f, Jump), (1.75f, Go(0, 0)));
        // limp and up again
        yield return Case("limp_run", S0, 0, 6f, true, 0, 0, (0, Go(0, 1, true)), (0.2f, () => { a.GoLimp(); a.scriptMove = Vector2.zero; }), (1.2f, () => a.GetUp()));
        yield return Case("limp_stand", SX, 0, 6f, false, 0, 0, (0.2f, () => { a.GoLimp(); Ragdoll.Push(a.Health.RagdollBodies, a.HipsPosition + Vector3.up * 0.4f, -a.transform.forward * 45f); }), (1.2f, () => a.GetUp()));
        // cameras: third person starting, stopping, and the switch
        System.Action Third(bool on) => () => a.SetView(on ? AstronautController.ViewMode.ThirdPerson : AstronautController.ViewMode.FirstPerson);
        yield return Case("cam_third", S0, 0, 3f, false, 0, 0, (0, Third(true)), (0.8f, Go(0, 1, true)), (2.0f, Go(0, 0)));
        yield return Case("cam_switch", S0, 0, 2.4f, true, 0, 0, (0, Go(0, 1)), (0.3f, Third(true)), (1.4f, Third(false)));

        Time.captureDeltaTime = 0;
        foreach (var f in fails) Debug.Log("[Loco] FAIL " + f);
        Debug.Log($"[Loco] {(fails.Count == 0 ? "PASS" : $"FAIL ({fails.Count})")}, sheets in {dir}");
        Application.Quit(fails.Count == 0 ? 0 : 1);
    }
}
