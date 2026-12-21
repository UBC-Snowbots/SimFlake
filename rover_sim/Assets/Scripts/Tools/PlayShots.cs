using System;
using System.Collections;
using System.IO;
using System.Linq;
using UnityEngine;

/// <summary>
/// Pictures from a running player, for checking how a world looks in Play (soil shader, ruts, sky) without opening the
/// editor. Works in any scene: nothing to add, it starts itself when the player is run with
///   rover_sim.x86_64 -batchmode --play-shots &lt;dir&gt; [--play-shots-drive 1.0] [--play-shots-seconds 12] [--play-shots-heading 135] [--play-shots-at x,z]
/// (-batchmode with graphics, not -nographics). It lets the rover settle, drives it straight at the given speed (m/s,
/// default 0.8) for the given time, logs how rough the ride was, saves a few views of the rover and its tracks as JPG, then quits.
/// </summary>
public class PlayShots : MonoBehaviour
{
    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static float F(string n, float def) => float.TryParse(Arg(n), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var v) ? v : def;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (Arg("--play-shots") != null) TitleScreen.DeferIfTitle(() => new GameObject("Play Shots").AddComponent<PlayShots>());
    }

    Camera cam; RenderTexture rt; Texture2D tex; string dir;

    IEnumerator Start()
    {
        dir = Arg("--play-shots");
        Directory.CreateDirectory(dir);
        // a rover picked on the title screen (or --rover) replaces the world's one a frame after the world loads
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;
        yield return null;
        var mc = FindObjectOfType<MotorController>();
        if (mc == null) { Debug.LogError("[PlayShots] no rover in the scene"); Application.Quit(1); yield break; }
        // A/B: the shrubs' colliders (terrain trees) off
        if (Array.IndexOf(Environment.GetCommandLineArgs(), "--play-shots-no-tree-colliders") >= 0)
            foreach (var tc in FindObjectsOfType<TerrainCollider>())
            {
                var td = tc.terrainData; var protos = td.treePrototypes; int swapped = 0;
                for (int i = 0; i < protos.Length; i++)
                {
                    if (protos[i].prefab == null || protos[i].prefab.GetComponent<Collider>() == null) continue;
                    var small = protos.FirstOrDefault(p => p.prefab != null && p.prefab.name == protos[i].prefab.name + "_small");
                    if (small != null) { protos[i] = new TreePrototype { prefab = small.prefab }; swapped++; }
                }
                td.treePrototypes = protos; td.RefreshPrototypes(); tc.enabled = false; tc.enabled = true;
                Debug.Log($"[PlayShots] {tc.name}: {swapped} solid shrub kinds without their collider");
            }
        var body = mc.GetComponentsInChildren<ArticulationBody>().First(b => b.isRoot).transform;
        // The moving body's own axes are the URDF's, not Unity's. The rover's root object was placed facing its
        // direction of travel and never moves, so the body's rotation relative to it at the start tells which way is forward.
        var bodyToHeading = Quaternion.Inverse(Quaternion.Inverse(mc.transform.root.rotation) * body.rotation);
        float Heading() => (body.rotation * bodyToHeading).eulerAngles.y;
        cam = new GameObject("Play Shots Camera").AddComponent<Camera>();
        cam.enabled = false; cam.nearClipPlane = 0.03f; cam.farClipPlane = 14000; cam.fieldOfView = 55;
        rt = new RenderTexture(1600, 900, 24) { antiAliasing = 4 };
        tex = new Texture2D(1600, 900, TextureFormat.RGB24, false);

        // optional: start somewhere else (world x,z). Moved before the rover has driven, which is when TeleportRoot is safe.
        if (Arg("--play-shots-at") != null)
        {
            var xz = Arg("--play-shots-at").Split(',');
            float x = float.Parse(xz[0], System.Globalization.CultureInfo.InvariantCulture), z = float.Parse(xz[1], System.Globalization.CultureInfo.InvariantCulture);
            float GroundY(Vector3 p) { foreach (var t in Terrain.activeTerrains) { var o = t.transform.position; var sz = t.terrainData.size; if (p.x >= o.x && p.z >= o.z && p.x <= o.x + sz.x && p.z <= o.z + sz.z) return t.SampleHeight(p) + o.y; } return 0; }
            var rootBody = body.GetComponent<ArticulationBody>();
            float clearance = body.position.y - GroundY(body.position);
            var to = new Vector3(x, 0, z); to.y = GroundY(to) + clearance + 0.15f;
            float yaw = Arg("--play-shots-heading") != null ? F("--play-shots-heading", 0) : Heading();
            rootBody.TeleportRoot(to, Quaternion.Euler(0, yaw, 0) * Quaternion.Inverse(bodyToHeading));
            rootBody.velocity = Vector3.zero; rootBody.angularVelocity = Vector3.zero;
        }
        yield return new WaitForSeconds(3f);
        yield return CloseUps(mc.transform.root, body);
        yield return Shot("1_start", body, new Vector3(-2.2f, 1.2f, -3.2f), new Vector3(0, 0.3f, 1f));
        float speed = F("--play-shots-drive", 0.8f), seconds = F("--play-shots-seconds", 12f);
        var cmd = new geometry_msgs.msg.Twist();
        cmd.linear.x = speed;
        // optional: turn on the spot to a compass heading first (0 = north, 90 = east), to leave a prepared start lane
        if (Arg("--play-shots-heading") != null)
        {
            float want = F("--play-shots-heading", 0);
            var turn = new geometry_msgs.msg.Twist();
            float turnFrom = Heading(), turnTime = 0;
            // the rover coasts on after the command stops: turn, stop, look again, finish slowly
            for (int pass = 0; pass < 5 && Mathf.Abs(Mathf.DeltaAngle(Heading(), want)) >= 2f; pass++)
            {
                for (float t = 0; t < 25f; t += Time.deltaTime)
                {
                    float err = Mathf.DeltaAngle(Heading(), want);
                    if (Mathf.Abs(err) < (pass == 0 ? 12f : 2f)) break;
                    turn.angular.z = (err > 0 ? -1 : 1) * (pass == 0 ? 0.6 : 0.25);      // ROS: positive = left = compass heading falling
                    mc.CmdVelCallback(turn);
                    turnTime += Time.deltaTime;
                    yield return null;
                }
                turn.angular.z = 0;
                for (float t = 0; t < 1.2f; t += Time.deltaTime) { mc.CmdVelCallback(turn); yield return null; }
            }
            Debug.Log($"[PlayShots] point turn from heading {turnFrom:F0} to {Heading():F0} (wanted {want:F0}) took {turnTime:F1} s");
            yield return new WaitForSeconds(1f);
        }
        // How hard the ground is to drive, measured on the body every physics step: speed made good, vertical
        // acceleration, and how fast the body is rocked (pitch + roll + yaw rate).
        float h0 = Heading();
        Vector3 p0 = body.position, last = p0, lastUp = body.up, lastFwd = body.forward;
        float vy = 0, sumA = 0, peakA = 0, sumW = 0, peakW = 0, path = 0; int n = 0;
        long soilT0 = SoilWorld.SoilTicks, soilS0 = SoilWorld.SoilSteps;
        var wait = new WaitForFixedUpdate();
        // --play-shots-trace x.csv: every 0.1 s the body and each wheel (contact, load, slip, torque vs what the motor can give)
        var trace = Arg("--play-shots-trace") != null ? new System.Text.StringBuilder("t,x,y,z,pitch,wheel,grounded,load_N,normal_y,slip,speed_rad_s,torque_Nm,avail_Nm,saturated,ground,soil_load_N,soil_rock_N,side_N,force_y,hx,hy,hz,px,py,pz\n") : null;
        var traceWheels = mc.GetComponentsInChildren<DriveWheel>();
        var bodyCols = trace != null ? mc.transform.root.GetComponentsInChildren<Collider>().Where(c => c.enabled && !c.isTrigger && c.GetComponentInParent<DriveWheel>() == null).ToArray() : null;
        // what PhysX pushed any rover link with (wheels and arm included), into the same trace
        if (trace != null)
            foreach (var ab in mc.transform.root.GetComponentsInChildren<ArticulationBody>())
            { var cl = ab.gameObject.AddComponent<ContactLog>(); cl.rover = mc.transform.root; cl.sink = trace; }
        var touchBuf = new Collider[16];
        float nextTrace = 0;
        // --play-shots-manoeuvres: drive as with the arrow keys (1 m/s, 1.2 rad/s; Shift x2) instead of straight on; each piece is
        // logged with what the rover made of it (speed along its heading, yaw rate) and its wheels' slip
        var plan = Array.IndexOf(Environment.GetCommandLineArgs(), "--play-shots-manoeuvres") >= 0 ? Manoeuvres : null;
        if (plan != null) seconds = plan.Sum(m => m.s);
        int seg = -1; float segT0 = 0, segH0 = 0, segYaw = 0, segSlip = 0; int segN = 0; Vector3 segP0 = Vector3.zero; int stuck = 0;
        for (float t = 0; t < seconds; t += Time.fixedDeltaTime)
        {
            if (plan != null)
            {
                int k = 0; for (float acc = plan[0].s; k < plan.Length - 1 && t >= acc; acc += plan[++k].s) { }
                if (k != seg)
                {
                    if (seg >= 0) stuck += LogManoeuvre(plan[seg], t - segT0, body.position - segP0, segYaw, segN > 0 ? segSlip / segN : 0, segP0);
                    seg = k; segT0 = t; segP0 = body.position; segH0 = Heading(); segYaw = 0; segSlip = 0; segN = 0;
                }
                { float hh = Heading(); segYaw += Mathf.DeltaAngle(segH0, hh); segH0 = hh; }      // summed per step: a turn past 180 deg doesn't wrap
                cmd.linear.x = plan[k].v; cmd.angular.z = plan[k].w;
                foreach (var tw in traceWheels) { segSlip += Mathf.Abs(tw.Contact.slipRatio); segN++; }
            }
            mc.CmdVelCallback(cmd);
            yield return wait;
            float dt = Time.fixedDeltaTime;
            float v = (body.position.y - last.y) / dt, a = (v - vy) / dt;
            // rotation rate from how far the body's axes moved (Quaternion.Angle rounds small steps to zero)
            float w = Mathf.Sqrt(0.5f * ((body.up - lastUp).sqrMagnitude + (body.forward - lastFwd).sqrMagnitude + (Vector3.Cross(body.up, body.forward) - Vector3.Cross(lastUp, lastFwd)).sqrMagnitude)) / dt * Mathf.Rad2Deg;
            if (n > 0) { sumA += a * a; sumW += w * w; peakW = Mathf.Max(peakW, w); }
            if (n > 0 && Mathf.Abs(a) > peakA) { peakA = Mathf.Abs(a); peakInfo = JoltInfo(mc, t); }
            path += Vector3.Distance(body.position, last);
            vy = v; last = body.position; lastUp = body.up; lastFwd = body.forward; n++;
            if (trace != null && t >= nextTrace)
            {
                nextTrace = t + F("--play-shots-trace-dt", 0.1f);
                var fwd = body.rotation * bodyToHeading * Vector3.forward;
                float pitch = Mathf.Asin(Mathf.Clamp(fwd.y, -1, 1)) * Mathf.Rad2Deg;
                // which parts of the rover other than wheels touch something (belly on a step edge...)
                var touching = new System.Collections.Generic.HashSet<string>();
                foreach (var bc in bodyCols)
                {
                    var bb = bc.bounds;
                    int nt = Physics.OverlapBoxNonAlloc(bb.center, bb.extents, touchBuf, Quaternion.identity, ~0, QueryTriggerInteraction.Ignore);
                    for (int i = 0; i < nt; i++)
                    {
                        var o = touchBuf[i];
                        if (o.transform.IsChildOf(mc.transform.root)) continue;
                        if (Physics.ComputePenetration(bc, bc.transform.position, bc.transform.rotation, o, o.transform.position, o.transform.rotation, out _, out float dist) && dist > 0)
                            touching.Add($"{bc.attachedArticulationBody?.name ?? bc.name}>{o.name}");
                    }
                }
                if (touching.Count > 0) trace.AppendLine($"# {t:F2} body touches: {string.Join(" ", touching)}");
                foreach (var tw in traceWheels)
                    trace.AppendLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:F2},{1:F3},{2:F3},{3:F3},{4:F1},{5},{6},{7:F1},{8:F2},{9:F2},{10:F2},{11:F2},{12:F2},{13},{14},{15:F1},{16:F1},{17:F1},{18:F1},{19:F3},{20:F3},{21:F3},{22:F3},{23:F3},{24:F3}",
                        t, body.position.x, body.position.y, body.position.z, pitch, tw.name, tw.Contact.grounded ? 1 : 0, tw.Contact.normalForce, tw.Contact.normal.y, tw.Contact.slipRatio,
                        tw.Speed, tw.OutputTorque, tw.TorqueAvailable, tw.Saturated ? 1 : 0, tw.Contact.ground != null ? tw.Contact.ground.name : "-", tw.Soil.grounded ? tw.Soil.load : 0, tw.Soil.rockLoad, tw.Soil.sideLoad, tw.Soil.grounded ? tw.Soil.force.y : 0, tw.HubWorld.x, tw.HubWorld.y, tw.HubWorld.z, tw.Contact.point.x, tw.Contact.point.y, tw.Contact.point.z));
            }
        }
        if (plan != null)
        {
            stuck += LogManoeuvre(plan[seg], seconds - segT0, body.position - segP0, segYaw + Mathf.DeltaAngle(segH0, Heading()), segN > 0 ? segSlip / segN : 0, segP0);
            Debug.Log($"[PlayShots] manoeuvres: {stuck} of {plan.Length} pieces under 40 % of what was asked");
        }
        if (trace != null) File.WriteAllText(Arg("--play-shots-trace"), trace.ToString());
        if (trace != null)
        {
            // suspension joints at the end: angle and limits (a rocker-bogie at its stops can't follow the ground)
            var sj = new System.Text.StringBuilder("[PlayShots] suspension at the end:");
            foreach (var ab in mc.transform.root.GetComponentsInChildren<ArticulationBody>())
                if (!ab.isRoot && ab.jointType == ArticulationJointType.RevoluteJoint && ab.GetComponent<DriveWheel>() == null && ab.jointPosition.dofCount > 0)
                    sj.AppendFormat(System.Globalization.CultureInfo.InvariantCulture, " {0} {1:F1} deg [{2:F0}, {3:F0}]", ab.name, ab.jointPosition[0] * Mathf.Rad2Deg,
                        ab.twistLock == ArticulationDofLock.LimitedMotion ? ab.xDrive.lowerLimit : -999, ab.twistLock == ArticulationDofLock.LimitedMotion ? ab.xDrive.upperLimit : 999);
            Debug.Log(sj.ToString());
        }
        var stones = FindObjectOfType<StoneField>();
        float made = Vector3.Distance(new Vector3(p0.x, 0, p0.z), new Vector3(body.position.x, 0, body.position.z));
        Debug.Log(string.Format(System.Globalization.CultureInfo.InvariantCulture,
            "[PlayShots] from ({11:F0}, {12:F0}) heading {13:F0} to ({14:F0}, {15:F0}) heading {16:F0}. Commanded {0:F2} m/s for {1:F0} s: made {2:F2} m/s good ({3:F1} m, path {4:F1} m), vertical accel RMS {5:F2} peak {6:F1} m/s2, body rocking RMS {7:F1} peak {8:F0} deg/s, climbed {9:+0.0;-0.0} m{10}",
            speed, seconds, made / seconds, made, path, Mathf.Sqrt(sumA / Mathf.Max(n - 1, 1)), peakA, Mathf.Sqrt(sumW / Mathf.Max(n - 1, 1)), peakW,
            body.position.y - p0.y, stones != null && stones.enabled ? $", {stones.Alive} stones alive ({stones.Stamped} stamped into the soil, {stones.RayRocks} met by rays){SinkInfo()}, loose ones pushed out {stones.Freeings} times, back at rest {stones.Recaptures}" : ", no stones",
            p0.x, p0.z, h0, body.position.x, body.position.z, Heading()));
        if (stones != null && stones.enabled) Debug.Log($"[PlayShots] stones: {stones.LooseReport()}");
        Debug.Log("[PlayShots] biggest jolt " + peakInfo);
        if (SoilWorld.SoilSteps > soilS0)
            Debug.Log($"[PlayShots] soil model {(SoilWorld.SoilTicks - soilT0) * 1000.0 / System.Diagnostics.Stopwatch.Frequency / (SoilWorld.SoilSteps - soilS0):F2} ms per physics step (all wheels)");
        yield return Shot("2_driving_tracks", body, new Vector3(-1.6f, 0.9f, -3.4f), new Vector3(0, 0.1f, -0.5f));
        yield return Shot("3_wheel", body, new Vector3(-1.1f, 0.25f, 0.3f), new Vector3(-0.3f, 0.1f, 0f));
        yield return Shot("3b_ground_ahead", body, new Vector3(0.9f, 0.45f, 0.6f), new Vector3(0.2f, 0f, 3.5f));
        yield return Shot("4_ahead", body, new Vector3(0f, 1.0f, 0.2f), new Vector3(0, 0.6f, 30f));
        yield return Shot("5_above", body, new Vector3(-6f, 9f, -9f), new Vector3(0, 0, 2f));
        Debug.Log("[PlayShots] done: " + dir);
        Application.Quit(0);
    }

    string peakInfo = "";
    static readonly Collider[] near = new Collider[16];

    // where the biggest jolt happened and what each wheel was touching (soil model, or PhysX colliders next to it)
    static string JoltInfo(MotorController mc, float t)
    {
        var sb = new System.Text.StringBuilder();
        var b = mc.GetComponentsInChildren<ArticulationBody>().First(x => x.isRoot).transform.position;
        sb.AppendFormat(System.Globalization.CultureInfo.InvariantCulture, "at {0:F2} s ({1:F1}, {2:F1}):", t, b.x, b.z);
        foreach (var w in mc.GetComponentsInChildren<DriveWheel>())
        {
            var hub = w.HubWorld;
            sb.AppendFormat(System.Globalization.CultureInfo.InvariantCulture, " | {0} soil {1:F0} N", w.name, w.Soil.grounded ? w.Soil.load : 0);
            if (w.Soil.grounded && w.Soil.rockLoad > 0) sb.AppendFormat(System.Globalization.CultureInfo.InvariantCulture, " ({0:F0} on rock)", w.Soil.rockLoad);
            if (w.Contact.grounded && !w.Soil.grounded) sb.AppendFormat(System.Globalization.CultureInfo.InvariantCulture, ", PhysX {0:F0} N on {1}", w.Contact.normalForce, w.Contact.ground != null ? w.Contact.ground.name : "?");
            int n = Physics.OverlapSphereNonAlloc(hub, w.Radius + 0.05f, near, ~0, QueryTriggerInteraction.Ignore);
            for (int i = 0; i < n; i++)
            {
                var c = near[i];
                if (c is TerrainCollider || c.transform.IsChildOf(mc.transform.root)) continue;
                sb.AppendFormat(", near {0} ({1}, {2:F2} m)", c.name, LayerMask.LayerToName(c.gameObject.layer), c.bounds.size.y);
            }
        }
        return sb.ToString();
    }

    static string SinkInfo()
    {
        var w = SoilWorld.Instance;
        return w != null && w.Active && w.Field.RocksSunk > 0 ? $", {w.Field.RocksSunk} pressed into the soil ({w.Field.RockSinkTotal * 1000 / w.Field.RocksSunk:F1} mm each on average)" : "";
    }

    /// <summary>Close-ups of the rover itself (front-left, right side, above the back), framed on its renderers' bounds, so they
    /// work for any rover size and wherever its body's origin is.</summary>
    // what the arrow keys send (SimMenu.KeyboardDrive defaults: 1 m/s, 1.2 rad/s, Shift = x2); w > 0 = left (ROS)
    static readonly (string name, float v, float w, float s)[] Manoeuvres =
    {
        ("ahead", 1f, 0, 4), ("turn left on the spot", 0, 1.2f, 3), ("ahead", 1f, 0, 3), ("turn right on the spot", 0, -1.2f, 3),
        ("arc left", 1f, 0.6f, 4), ("back", -1f, 0, 3), ("arc right", 1f, -0.6f, 4), ("ahead, Shift", 2f, 0, 3),
        ("turn left, Shift", 0, 2.4f, 2), ("stop", 0, 0, 2), ("ahead", 1f, 0, 3),
    };

    /// <summary>One piece of <see cref="Manoeuvres"/>: what the rover made of it. 1 if it got under 40 % of what was asked.</summary>
    static int LogManoeuvre((string name, float v, float w, float s) m, float dt, Vector3 moved, float dHeading, float slip, Vector3 at)
    {
        float v = new Vector2(moved.x, moved.z).magnitude / Mathf.Max(dt, 1e-3f), w = -dHeading * Mathf.Deg2Rad / Mathf.Max(dt, 1e-3f);
        float share = m.v != 0 ? v / Mathf.Abs(m.v) : m.w != 0 ? w / m.w : 1;
        bool bad = (m.v != 0 || m.w != 0) && share < 0.4f;
        Debug.Log(string.Format(System.Globalization.CultureInfo.InvariantCulture,
            "[PlayShots] {0} {1,-24} asked {2:F1} m/s {3:F1} rad/s: made {4:F2} m/s {5:F2} rad/s ({6:F0} %), wheels slip {7:F2}, from ({8:F1}, {9:F1})",
            bad ? "STUCK" : "ok   ", m.name, m.v, m.w, v, w, share * 100, slip, at.x, at.z));
        return bad ? 1 : 0;
    }

    IEnumerator CloseUps(Transform rover, Transform body)
    {
        var rs = rover.GetComponentsInChildren<Renderer>().Where(r => r.enabled && r.GetComponent<TMPro.TextMeshPro>() == null).ToArray();
        if (rs.Length == 0) yield break;
        var b = rs[0].bounds; foreach (var r in rs) b.Encapsulate(r.bounds);
        var yaw = Quaternion.Euler(0, body.eulerAngles.y, 0);
        Vector3 c = Quaternion.Inverse(yaw) * (b.center - body.position);   // centre in the heading frame
        float k = Mathf.Max(b.extents.x, b.extents.z) * 2.2f;
        yield return Shot("0a_front_left", body, c + new Vector3(-0.8f, 0.55f, 0.9f) * k, c);
        yield return Shot("0b_right", body, c + new Vector3(1.25f, 0.2f, -0.1f) * k, c);
        yield return Shot("0c_above_back", body, c + new Vector3(-0.35f, 1.0f, -0.8f) * k, c);
    }

    /// <summary>View from a point given in the rover's heading frame (x right, y up, z forward), looking at another.</summary>
    IEnumerator Shot(string name, Transform body, Vector3 from, Vector3 look)
    {
        yield return new WaitForEndOfFrame();
        var yaw = Quaternion.Euler(0, body.eulerAngles.y, 0);
        cam.transform.position = body.position + yaw * from;
        cam.transform.LookAt(body.position + yaw * look);
        cam.targetTexture = rt;
        cam.Render();
        RenderTexture.active = rt;
        tex.ReadPixels(new Rect(0, 0, rt.width, rt.height), 0, 0);
        tex.Apply();
        RenderTexture.active = null;
        File.WriteAllBytes(Path.Combine(dir, name + ".jpg"), tex.EncodeToJPG(88));
    }
}
