using System.Collections;
using System.IO;
using System.Linq;
using UnityEngine;

/// <summary>
/// Stages a picture of the equipment servicing props (any world with the mock lander: the URC site, the Warehouse):
///   - the rover parked in front of the lander, facing its front, its arm raised with the rock pick hammer in the gripper;
///   - the astronaut standing beside it holding the command device.
/// The hammer is CLAMPED to the gripper (kinematic, parented to the gripper, its contacts with the fingers off): the fingers close
/// to ~57 mm at best and the hammer is 34 mm at its thickest, so the arm can't pinch it for real (claude/props.md, "Not done").
/// Start with the arm on the rover: <c>--world UrcAutonomySite --rover chassis2026 --rover-config arm --servicing-photo</c>.
/// Then frame the shot yourself (V / free camera). With <c>--servicing-photo-shots &lt;dir&gt;</c> it takes pictures and frame bursts
/// (a slowly moving camera, to catch flicker) and quits.
/// </summary>
public class ServicingPhoto : MonoBehaviour
{
    // arm pose (deg per axis: base yaw, shoulder, elbow, forearm roll, wrist pitch, wrist roll) holding the hammer up in front
    public static double[] HoldPose = { 0, 10, 10, 0, -60, 0 };   // forearm level, the gripper pointing down (wrist at its -60 limit)
    // where the rover and the astronaut stand, in the lander's frame (x = right seen from the front, z = out of the front is -z)
    public static readonly Vector2 RoverAt = new Vector2(0.45f, -1.7f), AstronautAt = new Vector2(-1.45f, -2.1f);
    const float AstronautYaw = 170f;   // relative to the lander: looking out of its front, a little toward the default camera

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (HasArg("--servicing-photo") || Arg("--servicing-photo-shots") != null)
            TitleScreen.DeferIfTitle(() => new GameObject("Servicing Photo").AddComponent<ServicingPhoto>());
    }

    static string Arg(string n)
    {
        var a = System.Environment.GetCommandLineArgs();
        int i = System.Array.IndexOf(a, n);
        return i >= 0 && i + 1 < a.Length ? a[i + 1] : null;
    }
    static bool HasArg(string n) => System.Array.IndexOf(System.Environment.GetCommandLineArgs(), n) >= 0;

    Transform lander;
    Vector3 mc_forward;
    ArmController arm;
    Transform body;
    RockPickHammer hammer;
    AstronautController astronaut;

    static double[] Numbers(string arg, double[] fallback)
    {
        var a = Arg(arg);
        if (a == null) return fallback;
        return a.Split(',').Select(x => double.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
    }

    IEnumerator Start()
    {
        HoldPose = Numbers("--servicing-photo-pose", HoldPose);   // deg per axis, to try poses without a rebuild
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;
        yield return null;
        var ros = FindObjectOfType<LanderRos>();
        var mc = FindObjectOfType<MotorController>();
        if (ros == null || mc == null) { Debug.LogError("[ServicingPhoto] needs the mock lander and a rover in the scene"); yield break; }
        lander = ros.transform;
        mc_forward = lander.forward;
        body = mc.GetComponentsInChildren<ArticulationBody>().First(b => b.isRoot).transform;
        Vector3 L(float x, float z, float y = 0) => lander.TransformPoint(new Vector3(x, y, z));

        // the rover: in front of the lander, facing it (same way PlayShots moves it: the root body's own axes are the URDF's)
        var bodyToHeading = Quaternion.Inverse(Quaternion.Inverse(mc.transform.root.rotation) * body.rotation);
        var rootBody = body.GetComponent<ArticulationBody>();
        Vector3 to = L(RoverAt.x, RoverAt.y);
        float clearance = body.position.y - GroundY(body.position);
        to.y = GroundY(to) + clearance + 0.1f;
        rootBody.TeleportRoot(to, Quaternion.Euler(0, lander.eulerAngles.y, 0) * Quaternion.Inverse(bodyToHeading));
        rootBody.velocity = Vector3.zero; rootBody.angularVelocity = Vector3.zero;

        // the astronaut: beside the rover, turned half toward the lander's front, holding the command device
        astronaut = FindObjectOfType<AstronautController>();
        if (astronaut != null)
        {
            var p = L(AstronautAt.x, AstronautAt.y); p.y = GroundY(p) + 0.02f;
            astronaut.Teleport(p, lander.eulerAngles.y + AstronautYaw);   // the controller keeps its own heading
            var hb = astronaut.Hotbar;
            if (hb != null)
            {
                int i = hb.items.FindIndex(it => it is CommandDeviceItem);
                if (i >= 0) hb.Select(i);
                else Debug.LogWarning("[ServicingPhoto] the astronaut has no command device");
            }
        }
        else Debug.LogWarning("[ServicingPhoto] no astronaut in the scene");

        // the arm: open the gripper, raise it
        yield return new WaitForSeconds(1.5f);
        arm = mc.transform.root.GetComponentInChildren<ArmController>();
        if (arm == null) Debug.LogWarning("[ServicingPhoto] the rover has no arm: start with --rover-config arm");
        else
        {
            Command('P', HoldPose.Concat(new[] { -30.0 }).ToArray());
            yield return new WaitForSeconds(4f);
            ClampHammer();
        }
        if (arm != null)
        {
            var links = string.Join(" ", Enumerable.Range(0, 6).Select(i => arm.Joint(i) != null ? lander.InverseTransformPoint(arm.Joint(i).transform.position).ToString("F2") : "-"));
            Debug.Log($"[ServicingPhoto] arm readings {string.Join(", ", Enumerable.Range(0, 7).Select(i => arm.Reading(i).ToString("F0")))}; joints in the lander frame {links}; " +
                      $"gripper {lander.InverseTransformPoint(arm.Fingers[1].transform.position):F2}, hammer {(hammer != null ? lander.InverseTransformPoint(hammer.transform.position).ToString("F2") : "-")}, " +
                      $"rover forward in the lander frame {lander.InverseTransformDirection(body.rotation * bodyToHeading * Vector3.forward):F2}");
        }
        Debug.Log($"[ServicingPhoto] staged: rover at {body.position:F2}, lander at {lander.position:F2}, arm {(arm != null ? "posed" : "missing")}, " +
                  $"hammer {(hammer != null ? "in the gripper" : "missing")}, astronaut {(astronaut != null ? "with the command device" : "missing")}");

        string dir = Arg("--servicing-photo-shots");
        if (dir != null)
        {
            yield return new WaitForSeconds(3f);
            yield return Shots(dir);
            Application.Quit(0);
        }
    }

    void Command(char type, double[] deg)
    {
        var p = new double[7];
        for (int i = 0; i < 7; i++) p[i] = i < deg.Length ? deg[i] / 360.0 : double.NaN;
        var v = Enumerable.Repeat(double.NaN, 7).ToArray();
        arm.ArmCommandCallback(new rover_msgs.msg.ArmCommand { cmd_type = (byte)type, positions = p, velocities = v });
    }

    /// <summary>The hammer's head across the fingertips (handle hanging down), kinematic and parented to the gripper.</summary>
    void ClampHammer()
    {
        // the staged copy (no ROS) if there is one, else the nearest
        var all = FindObjectsOfType<RockPickHammer>();
        hammer = all.Where(h => h.GetComponent<HammerRos>() == null).DefaultIfEmpty()
                    .OrderBy(h => h == null ? float.MaxValue : Vector3.Distance(h.transform.position, lander.position)).FirstOrDefault()
                 ?? all.OrderBy(h => Vector3.Distance(h.transform.position, lander.position)).FirstOrDefault();
        if (hammer == null) { Debug.LogWarning("[ServicingPhoto] no hammer in the scene"); return; }
        var fl = arm.Fingers[0]; var fr = arm.Fingers[1];
        FingerTips(fl, fr, out var pl, out var pr);
        Vector3 u = (pr - pl).normalized, mid = (pl + pr) * 0.5f;
        // head along the hammer's x (face -x, pick +x), handle +y up to the head: head centre in the hammer's frame from its renderers
        var rs = hammer.GetComponentsInChildren<Renderer>();
        Bounds lb = new Bounds();
        bool first = true;
        foreach (var r in rs)
        {
            var mf = r.GetComponent<MeshFilter>();
            if (mf == null || mf.sharedMesh == null) continue;
            foreach (var v in mf.sharedMesh.vertices)
            {
                var q = hammer.transform.InverseTransformPoint(r.transform.TransformPoint(v));
                if (first) { lb = new Bounds(q, Vector3.zero); first = false; } else lb.Encapsulate(q);
            }
        }
        Vector3 headCentre = new Vector3(lb.center.x, lb.max.y - 0.012f, 0);
        var rot = Quaternion.LookRotation(Vector3.Cross(u, Vector3.up).normalized, Vector3.up);       // +y up, +z sideways
        rot = Quaternion.FromToRotation(rot * Vector3.right, u) * rot;                                   // +x (pick) along the finger gap
        var rb = hammer.GetComponent<Rigidbody>();
        rb.isKinematic = true;
        rb.interpolation = RigidbodyInterpolation.None;
        foreach (var c in hammer.GetComponentsInChildren<Collider>()) c.enabled = false;
        hammer.transform.SetParent(fr.transform.parent, true);
        hammer.transform.SetPositionAndRotation(mid - rot * headCentre, rot);
        float gap = Vector3.Distance(pl, pr), head = lb.size.x;
        // close the fingers onto the head's ends (open gap ~183 mm, head 170 mm): about 1 deg of the gripper motor per mm
        Command('P', HoldPose.Concat(new[] { arm.Reading(ArmController.EE) + (gap - head) * 1000f * 0.9f }).ToArray());
        Debug.Log($"[ServicingPhoto] hammer clamped: finger gap {gap * 1000:F0} mm, head {head * 1000:F0} mm");
    }

    static void FingerTips(ArticulationBody l, ArticulationBody r, out Vector3 pl, out Vector3 pr)
    {
        var cl = l.GetComponentsInChildren<Collider>().Where(c => c.attachedArticulationBody == l).ToArray();
        var cr = r.GetComponentsInChildren<Collider>().Where(c => c.attachedArticulationBody == r).ToArray();
        float best = float.PositiveInfinity; pl = pr = Vector3.zero;
        foreach (var a in cl)
            foreach (var b in cr)
            {
                Vector3 x = a.bounds.center, y = b.bounds.center;
                for (int i = 0; i < 8; i++) { y = Physics.ClosestPoint(x, b, b.transform.position, b.transform.rotation); x = Physics.ClosestPoint(y, a, a.transform.position, a.transform.rotation); }
                float d = Vector3.Distance(x, y);
                if (d < best) { best = d; pl = x; pr = y; }
            }
    }

    static float GroundY(Vector3 p)
    {
        foreach (var t in Terrain.activeTerrains)
        {
            var o = t.transform.position; var sz = t.terrainData.size;
            if (p.x >= o.x && p.z >= o.z && p.x <= o.x + sz.x && p.z <= o.z + sz.z) return t.SampleHeight(p) + o.y;
        }
        // the floor (Warehouse): the highest hit that isn't the rover, the arm or a person
        float best = float.NegativeInfinity;
        foreach (var h in Physics.RaycastAll(p + Vector3.up * 3f, Vector3.down, 10f, ~0, QueryTriggerInteraction.Ignore))
            if (h.collider.attachedArticulationBody == null && !(h.collider is CharacterController) && h.collider.GetComponentInParent<AstronautController>() == null)
                best = Mathf.Max(best, h.point.y);
        return float.IsNegativeInfinity(best) ? p.y : best;
    }

    // ---- pictures ---------------------------------------------------------------------------------------------------
    IEnumerator Shots(string dir)
    {
        Directory.CreateDirectory(dir);
        var cam = new GameObject("Servicing Photo Camera").AddComponent<Camera>();
        cam.enabled = false; cam.nearClipPlane = 0.05f; cam.farClipPlane = 14000; cam.fieldOfView = 45;
        var main = Camera.main;
        if (main != null) { cam.clearFlags = main.clearFlags; cam.backgroundColor = main.backgroundColor; }
        var rt = new RenderTexture(1600, 900, 24) { antiAliasing = 4 };
        var tex = new Texture2D(1600, 900, TextureFormat.RGB24, false);
        Vector3 L(float x, float y, float z) => lander.TransformPoint(new Vector3(x, y, z));
        IEnumerator Shot(string name, Vector3 from, Vector3 look)
        {
            yield return new WaitForEndOfFrame();
            cam.transform.position = from; cam.transform.LookAt(look);
            cam.targetTexture = rt; cam.Render();
            RenderTexture.active = rt;
            tex.ReadPixels(new Rect(0, 0, 1600, 900), 0, 0); tex.Apply();
            RenderTexture.active = null; cam.targetTexture = null;
            File.WriteAllBytes(Path.Combine(dir, name + ".jpg"), tex.EncodeToJPG(90));
        }
        yield return Shot("photo_front", L(-0.6f, 1.5f, -5.2f), L(0.0f, 0.75f, -0.9f));
        yield return Shot("photo_left", L(-3.6f, 1.4f, -3.6f), L(0.2f, 0.8f, -0.8f));
        yield return Shot("photo_right_low", L(2.8f, 0.7f, -3.3f), L(-0.2f, 0.8f, -0.6f));
        yield return Shot("photo_wide", L(-1.5f, 2.2f, -9f), L(0.0f, 1.0f, 2.5f));
        var tip = arm.Fingers[1].transform.position;
        var side = Vector3.Cross(Vector3.up, mc_forward).normalized;
        yield return Shot("photo_arm_side", body.position + side * 2.2f + Vector3.up * 0.7f, body.position + Vector3.up * 0.6f);
        var held = hammer != null ? hammer.transform.TransformPoint(0, 0.2f, 0) : tip;
        yield return Shot("photo_gripper", held + lander.TransformVector(new Vector3(-0.7f, 0.2f, -0.6f)), held);

        // bursts: 30 frames, 0.1 s apart, the camera drifting a few degrees round the subject (flicker shows between frames)
        IEnumerator Burst(string name, Vector3 centre, Vector3 offset)
        {
            for (int i = 0; i < 30; i++)
            {
                var o = Quaternion.AngleAxis(i * 0.2f, Vector3.up) * offset;
                yield return Shot($"{name}_{i:00}", centre + o, centre);
                yield return new WaitForSeconds(0.1f);
            }
        }
        yield return Burst("burst_rover", body.position + Vector3.up * 0.2f, lander.TransformVector(new Vector3(-1.2f, 0.9f, -1.4f)));
        yield return Burst("burst_epaper", L(0, LanderBuilder_KeyboardCentreY + 0.2f, 0), lander.TransformVector(new Vector3(-0.25f, 0.05f, -0.75f)));
        // the same display from where people and the rover's cameras see it, zoomed in: depth precision falls with distance squared, so
        // layers too close together z-fight here and not in the close burst
        var display = FindObjectsOfType<EPaperDisplay>().FirstOrDefault(d => d.transform.IsChildOf(lander));
        if (display != null)
            foreach (float dist in new[] { 2f, 4f, 8f })
            {
                cam.fieldOfView = 2f * Mathf.Atan(0.075f / dist) * Mathf.Rad2Deg;
                yield return Burst($"burst_epaper_{dist:0}m", display.transform.position, lander.TransformVector(new Vector3(-0.3f, 0.35f, -1f).normalized * dist));
            }
        cam.fieldOfView = 45;
        yield return Burst("burst_scene", L(0, 0.8f, -1f), lander.TransformVector(new Vector3(-1.5f, 1.0f, -4.5f)));
        Debug.Log("[ServicingPhoto] pictures in " + dir);
    }
    const float LanderBuilder_KeyboardCentreY = 0.8f;   // LanderBuilder is editor-only
}
