using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;

/// <summary>
/// <c>--hammer-test &lt;dir&gt;</c> (with <c>--world Warehouse</c>; works in -batchmode -nographics, pictures need graphics). Checks the
/// <see cref="RockPickHammer"/> through physics, on a copy of the scene's hammer at a clear spot of the floor:
///   1. mass properties from the shape against the listing (0.907 kg), every placed hammer resting on the ground, not lifted;
///   2. lying: settles, doesn't sink into the floor, doesn't roll;
///   3. drops from 1 m (flat, head first, tumbling): comes to rest, never through the floor, first impact energy below m g h;
///   4. drag: break-away and sliding friction against the floor (between the steel's and the grip's, averaged with the floor);
///   5. Lifted: lying on an immovable ArticulationBody tray (= the rover) it is Lifted; the tray gone, it falls and isn't;
///   6. pinch and lift: two gripper pads (40 N each, friction 1.0) on the shank at the centre of mass lift it 20 cm, hold, let go.
/// Sound is rendered offline to a microphone 1 m from the hammer (hammer.wav, full scale 10 Pa = 114 dB; impacts.csv with each
/// impact's sample in it), each impact's level logged.
/// Log lines start with [HammerTest]; exit code 1 if a check fails.
/// </summary>
[DefaultExecutionOrder(-30)]
public class HammerTestRunner : MonoBehaviour
{
    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static string F(float v) => v.ToString("0.###", CultureInfo.InvariantCulture);

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (Arg("--hammer-test") == null) return;
        TitleScreen.DeferIfTitle(() => new GameObject("Hammer Test Runner").AddComponent<HammerTestRunner>());
    }

    readonly List<string> failures = new List<string>();
    string dir;
    const int SR = 48000;
    readonly List<float> rec = new List<float>();
    double rendered;
    Vector3 mic;
    float[] mono = new float[0];
    readonly StringBuilder impacts = new StringBuilder("t,segment,part,hard,energy_J,speed_m_s,peak_dB_1m,wav_sample\n");
    readonly List<(int sample, string what)> pending = new List<(int, string)>();
    readonly List<(string seg, float joules, float db)> impactLog = new List<(string, float, float)>();
    string segment = "settle";
    RockPickHammer h;
    float floorY;
    PhysicMaterial floorMat;
    Vector3 spot;
    Action fixedStep;

    void Awake() => rendered = Time.fixedTime * SR;

    IEnumerator Start()
    {
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;
        dir = Arg("--hammer-test");
        Directory.CreateDirectory(dir);
        var placed = FindObjectsOfType<RockPickHammer>().OrderBy(x => x.name).ToArray();
        if (placed.Length == 0) { Debug.LogError("[HammerTest] no RockPickHammer in the scene"); Application.Quit(1); yield break; }
        RockPickHammer.Impacts += OnImpact;
        yield return Steps(200);   // settle 1 s
        yield return Pictures(placed);

        // 1. mass properties, placed hammers
        var src = placed[0];
        Debug.Log($"[HammerTest] {src.model}: mass from the shape {F(src.ComputedMass)} kg (listed {F(src.listedMass)}), centre of mass {V(src.ComputedCentreOfMass * 1000)} mm from the butt, principal inertia {V(src.Body.inertiaTensor * 1e4f)} kg cm²");
        Check(Mathf.Abs(src.ComputedMass - src.listedMass) < 0.05f * src.listedMass, $"mass {F(src.ComputedMass)} kg within 5 % of the listed {F(src.listedMass)}");
        Check(Mathf.Abs(src.Body.mass - src.ComputedMass) < 1e-4f, $"the body has the computed mass ({F(src.Body.mass)} kg)");
        Check(src.ComputedCentreOfMass.y > 0.2f && src.ComputedCentreOfMass.y < 0.26f, $"centre of mass {F(src.ComputedCentreOfMass.y * 1000)} mm up the handle (head-heavy: 200-260)");
        // what contacts see of each hull: how far its mesh's vertices are outside the cooked hull, by the narrow phase
        // (a small sphere on the vertex: penetration r - d; a big one reads wrong at a thin hull's corners). PhysX's support search
        // on big hulls stalled 12 mm short (RockPickHammer.HullMeshes)
        var ball = new GameObject("hull probe").AddComponent<SphereCollider>(); ball.radius = 0.003f;
        foreach (var c in src.GetComponentsInChildren<MeshCollider>())
        {
            float worst = -1; Vector3 at = default;
            foreach (var v in c.sharedMesh.vertices)
            {
                Vector3 w = c.transform.TransformPoint(v);
                float d = Physics.ComputePenetration(ball, w, Quaternion.identity, c, c.transform.position, c.transform.rotation, out _, out float depth) ? ball.radius - depth : ball.radius;
                if (d > worst) { worst = d; at = v; }
            }
            // PhysX's contacts round a hull's sharp edges and corners by a margin (2.5-3 mm here): fine. Before the hulls were kept to
            // 32 vertices they missed whole ends (12 mm)
            Check(worst < 0.0035f, $"{c.name}: contacts see the whole hull, edges rounded by the contact margin (worst vertex {F(worst * 1000)} mm outside at {V(at * 1000)} mm)");
        }
        DestroyImmediate(ball.gameObject);
        foreach (var p in placed)
            Check(p.OnGround && !p.Lifted && p.Body.velocity.magnitude < 0.01f, $"{p.name} rests on the ground (on ground {p.OnGround}, lifted {p.Lifted}, {F(p.Body.velocity.magnitude * 1000)} mm/s)");

        // a copy at a clear spot of the floor for the rest
        spot = FindSpot();
        var go = Instantiate(src.gameObject);
        go.name = "Hammer (test copy)";
        foreach (var r in go.GetComponents<HammerRos>()) DestroyImmediate(r);
        h = go.GetComponent<RockPickHammer>();
        Check(h.transform.Find("Generated (RockPickHammer)") != null && h.GetComponentsInChildren<MeshCollider>().Length == 6, "a copy rebuilds its parts once (6 hulls)");
        mic = spot + new Vector3(1f, 0.5f, 0f);
        yield return null; var soilProp = h.GetComponent<SoilProp>();      // (made in its Start; null on a floor)

        // 2. lying
        segment = "lying";
        Place(spot + Vector3.up * (RockPickHammer.LyingHeight + 0.02f), RockPickHammer.Lying(30));
        yield return Steps(300);
        float pen = Sink();
        Check(h.Body.velocity.magnitude < 0.002f && h.Body.angularVelocity.magnitude < 0.05f, $"lying: at rest ({F(h.Body.velocity.magnitude * 1000)} mm/s, {F(h.Body.angularVelocity.magnitude)} rad/s)");
        Check(pen < 0.002f, $"lying: sinks {F(pen * 1000)} mm into the ground (< 2 mm)");
        Check(h.OnGround && !h.Lifted && !h.TouchingRover, "lying: on the ground, not lifted");
        Debug.Log($"[HammerTest] lying: centre of mass {F((h.Body.worldCenterOfMass.y - floorY) * 1000)} mm above the floor, tilted {F(Vector3.Angle(h.transform.forward, Vector3.down))} deg from flat");

        // 3. drops from 1 m
        var drops = new (string name, Quaternion rot, Vector3 spin)[]
        {
            ("drop flat", RockPickHammer.Lying(0), Vector3.zero),
            ("drop head first", Quaternion.Euler(170, 20, 0), Vector3.zero),
            ("drop tumbling", RockPickHammer.Lying(60) * Quaternion.Euler(25, 0, 15), new Vector3(3, 9, 2)),
        };
        foreach (var d in drops)
        {
            segment = d.name;
            Place(spot + Vector3.up * 1.0f, d.rot);
            float lift = Lowest() - floorY;
            h.Body.angularVelocity = d.spin;
            int before = impactLog.Count;
            float deepest = 0;
            int deepAt = 0; float deepV = 0, deepW = 0, lastD = 0, lastD2 = 0; Vector3 deepLocal = default;
            for (int s = 0; s < 600; s++)
            {
                yield return new WaitForFixedUpdate();
                // on soil PhysX sees each hull's contact one step late and SoilProp puts it back up before the next (head and handle one after the other): three
                // steps running count
                float d1 = Sink(), dd = soilProp != null ? Mathf.Min(d1, lastD, lastD2) : d1; lastD2 = lastD; lastD = d1;
                if (dd > deepest) { deepest = dd; deepAt = s; deepV = h.Body.velocity.magnitude; deepW = h.Body.angularVelocity.magnitude; deepLocal = lowestLocal; }
            }
            Debug.Log($"[HammerTest] {d.name}: deepest at step {deepAt} ({F(deepV)} m/s, {F(deepW)} rad/s), hull vertex {V(deepLocal * 1000)} mm");
            var hits = impactLog.Skip(before).ToList();
            float e0 = hits.Count > 0 ? hits[0].joules : 0, mgh = h.Body.mass * 9.81f * lift + 0.5f * Vector3.Dot(d.spin, Vector3.Scale(h.Body.inertiaTensor, d.spin));
            Debug.Log($"[HammerTest] {d.name} from {F(lift)} m: {hits.Count} impacts, first {F(e0)} J (m g h + spin {F(mgh)} J), loudest {F(hits.Count > 0 ? hits.Max(q => q.db) : 0)} dB at 1 m, deepest {F(deepest * 1000)} mm into the ground");
            Check(h.Body.velocity.magnitude < 0.005f, $"{d.name}: comes to rest within 3 s ({F(h.Body.velocity.magnitude * 1000)} mm/s)");
            Check(deepest < 0.005f && Sink() < 0.003f, $"{d.name}: never through the ground (deepest {F(deepest * 1000)} mm)");
            Check(hits.Count > 0 && e0 <= mgh * 1.05f, $"{d.name}: first impact {F(e0)} J <= m g h {F(mgh)} J");
        }

        // 4. drag along the floor
        segment = "drag";
        Place(spot + Vector3.up * (RockPickHammer.LyingHeight + 0.005f), RockPickHammer.Lying(90));
        yield return Steps(200);
        float m = h.Body.mass, g = 9.81f, F0 = 0, t0 = Time.fixedTime, breakF = -1;
        Vector3 start = h.Body.worldCenterOfMass;
        while (Time.fixedTime - t0 < 4f && breakF < 0)
        {
            F0 = 12f * (Time.fixedTime - t0) / 4f;
            h.Body.AddForce(Vector3.right * F0);
            yield return new WaitForFixedUpdate();
            if ((h.Body.worldCenterOfMass - start).magnitude > 0.003f) breakF = F0;
        }
        float slideSum = 0, slideN = 0, power = 0, soilSum = 0; Vector3 from = default; var watts = new List<float>();
        for (int s = 0; s < 400; s++)
        {
            // hold 0.3 m/s: the force needed is the sliding friction (plus a small correction)
            float v = Vector3.Dot(h.Body.velocity, Vector3.right);
            float f = Mathf.Clamp(m * (0.3f - v) / 0.05f + (slideN > 0 ? slideSum / slideN : breakF), 0, 30);
            h.Body.AddForce(Vector3.right * f);
            yield return new WaitForFixedUpdate();
            if (s > 100) { slideSum += f; if (slideN == 0) from = h.Body.worldCenterOfMass; slideN++; if (soilProp != null) soilSum += soilProp.Drag.magnitude; power += h.SteelScrapeWatts + h.GripScrapeWatts; watts.Add(h.SteelScrapeWatts); }
        }
        float muBreak = breakF / (m * g), muSlide = slideN > 0 ? slideSum / slideN / (m * g) : -1;
        Debug.Log($"[HammerTest] drag: breaks away at {F(breakF)} N (mu {F(muBreak)}), slides at 0.3 m/s with {F(slideSum / Mathf.Max(slideN, 1))} N (mu {F(muSlide)}), friction power {F(power / Mathf.Max(slideN, 1))} W");
        // PhysX averages the two materials: between steel-on-floor and grip-on-floor (± 0.1, the solver's friction is approximate)
        float fs = floorMat != null ? floorMat.staticFriction : 0.6f, fd = floorMat != null ? floorMat.dynamicFriction : 0.6f;
        float sLo = 0.5f * (h.steelStaticFriction + fs) - 0.1f, sHi = 0.5f * (h.gripStaticFriction + fs) + 0.1f;
        float dLo = 0.5f * (h.steelDynamicFriction + fd) - 0.1f, dHi = 0.5f * (h.gripDynamicFriction + fd) + 0.1f;
        Check(muBreak > sLo && muBreak < sHi, $"drag: break-away mu {F(muBreak)} between steel and grip on {(floorMat != null ? floorMat.name : "the default material")} ({F(sLo)}-{F(sHi)})");
        // on soil it also pushes some of it aside, and the ground isn't level: the friction is the rest
        Vector3 way = h.Body.worldCenterOfMass - from; float soil = soilSum / Mathf.Max(slideN, 1), climb = way.y / Mathf.Max(way.x, 0.01f); muSlide -= soil / (m * g) + climb;
        if (soilProp != null) dHi += 0.1f;     // (the edge of its own dent in front of it, a few mm on 14: up to 0.1 more)
        Check(muSlide > dLo && muSlide < dHi, $"drag: sliding mu {F(muSlide)} (and {F(soil)} N to push the soil aside, {F(climb * m * g)} N uphill) between steel and grip on {(floorMat != null ? floorMat.name : "the default material")} ({F(dLo)}-{F(dHi)})");
        Check(watts.Count > 0 && watts.Average() > 0.1f, $"drag: the steel scrapes ({F(watts.Count > 0 ? watts.Average() : 0)} W)");
        yield return Steps(200);

        // 5. Lifted: on an immovable articulation (what the rover's links are), then off it
        segment = "lifted";
        var tray = new GameObject("Tray (ArticulationBody)");
        tray.transform.position = spot + Vector3.up * 0.1f;
        tray.AddComponent<BoxCollider>().size = new Vector3(0.5f, 0.02f, 0.5f);
        var ab = tray.AddComponent<ArticulationBody>(); ab.immovable = true;
        Place(tray.transform.position + Vector3.up * (0.01f + RockPickHammer.LyingHeight + 0.005f), RockPickHammer.Lying(0));
        yield return Steps(120);
        Check(h.Lifted && h.TouchingRover && !h.OnGround, $"on the rover: lifted {h.Lifted}, touching the rover {h.TouchingRover}, on the ground {h.OnGround}");
        Destroy(tray);
        yield return Steps(200);
        Check(!h.Lifted && h.OnGround, $"dropped: lifted {h.Lifted}, on the ground {h.OnGround}");

        // 6. pinch and lift at the centre of mass
        yield return Pinch();

        yield return Steps(100);
        File.WriteAllText(Path.Combine(dir, "impacts.csv"), impacts.ToString());
        WriteWav();
        foreach (var f in failures) Debug.LogError("[HammerTest] FAIL " + f);
        Debug.Log($"[HammerTest] done: {(failures.Count == 0 ? "PASS" : failures.Count + " FAILED")} ({dir})");
        Application.Quit(failures.Count == 0 ? 0 : 1);
    }

    IEnumerator Pinch()
    {
        segment = "pinch";
        // on a flat slab of the ground's material (on uneven terrain the pads would scrape the ground): the same test everywhere
        var slab = GameObject.CreatePrimitive(PrimitiveType.Cube);
        slab.name = "Test slab";
        slab.transform.localScale = new Vector3(0.8f, 0.1f, 0.8f);
        slab.transform.position = spot + Vector3.up * 0.0f;
        slab.GetComponent<Collider>().sharedMaterial = floorMat;
        float top = spot.y + 0.05f;
        foreach (var hit in Physics.RaycastAll(spot + Vector3.up * 1f + new Vector3(0, 0, 0), Vector3.down, 2f)) if (hit.collider.gameObject != slab) top = Mathf.Max(top, hit.point.y + 0.05f);
        for (int k = 0; k < 9; k++)   // clear the terrain under the slab's corners and middle
        {
            var q = spot + new Vector3((k % 3 - 1) * 0.4f, 1f, (k / 3 - 1) * 0.4f);
            foreach (var hit in Physics.RaycastAll(q, Vector3.down, 2f)) if (hit.collider.gameObject != slab && hit.collider.attachedRigidbody != h.Body) top = Mathf.Max(top, hit.point.y + 0.02f);
        }
        slab.transform.position = new Vector3(spot.x, top - 0.05f, spot.z);
        Physics.SyncTransforms();
        Place(new Vector3(spot.x, top + RockPickHammer.LyingHeight + 0.005f, spot.z), RockPickHammer.Lying(0));
        yield return Steps(200);
        // pads 30 mm along the handle on the straight shank, their top edge level with the centre of mass (above it the neck flares:
        // pads there wedge on the flare and the hammer pivots ~30 deg about the pinch)
        float atY = h.ComputedCentreOfMass.y - 0.015f;
        Vector3 centre = h.Body.position + h.Body.rotation * new Vector3(0, atY, 0), close = h.Body.rotation * Vector3.right;
        var padMat = new PhysicMaterial("Test pad") { staticFriction = 1.0f, dynamicFriction = 0.9f, frictionCombine = PhysicMaterialCombine.Maximum };
        var palm = new GameObject("Test palm").AddComponent<Rigidbody>();
        palm.isKinematic = true; palm.position = centre + Vector3.up * 0.06f; palm.transform.position = palm.position;
        var pads = new List<Rigidbody>();
        foreach (float side in new[] { -1f, 1f })
        {
            var pad = new GameObject("Test pad").AddComponent<Rigidbody>();
            pad.transform.SetPositionAndRotation(centre + close * side * 0.035f, Quaternion.LookRotation(close, Vector3.up));
            var bc = pad.gameObject.AddComponent<BoxCollider>(); bc.size = new Vector3(0.03f, 0.018f, 0.01f); bc.sharedMaterial = padMat;
            pad.mass = 0.3f; pad.useGravity = false; pad.solverIterations = 12;
            pad.position = pad.transform.position; pad.rotation = pad.transform.rotation;
            Physics.SyncTransforms();   // the joint takes its anchors from the body's pose
            var j = pad.gameObject.AddComponent<ConfigurableJoint>();
            j.connectedBody = palm; j.axis = Vector3.forward; j.secondaryAxis = Vector3.up;
            j.xMotion = ConfigurableJointMotion.Free; j.yMotion = j.zMotion = ConfigurableJointMotion.Locked;
            j.angularXMotion = j.angularYMotion = j.angularZMotion = ConfigurableJointMotion.Locked;
            j.xDrive = new JointDrive { positionSpring = 0, positionDamper = 200, maximumForce = float.MaxValue };   // closes at <= 0.2 m/s
            pads.Add(pad);
        }
        const float squeeze = 40f;
        float tStart = Time.fixedTime;
        fixedStep = () =>
        {
            float k = Mathf.SmoothStep(0, 1, (Time.fixedTime - tStart) / 0.4f);
            pads[0].AddForce(close * squeeze * k);
            pads[1].AddForce(-close * squeeze * k);
        };
        yield return Steps(120);
        float gap = Vector3.Dot(pads[1].position - pads[0].position, close) - 0.01f;
        // slip: the hammer's point between the pads, relative to the palm (pivoting about the pinch line doesn't move it)
        Vector3 pinchLocal = new Vector3(0, atY, 0);
        Vector3 PinchPoint() => palm.transform.InverseTransformPoint(h.Body.position + h.Body.rotation * pinchLocal);
        Vector3 rel0 = PinchPoint();
        float com0 = h.Body.worldCenterOfMass.y;
        Quaternion r0 = h.Body.rotation;
        // lift 20 cm at 0.1 m/s, hold 1 s
        for (int s = 0; s < 400; s++) { palm.MovePosition(palm.position + Vector3.up * 0.1f * Time.fixedDeltaTime); yield return new WaitForFixedUpdate(); }
        yield return Steps(200);
        Vector3 rel1 = PinchPoint();
        float slip = (rel1 - rel0).magnitude, tilt = Quaternion.Angle(r0, h.Body.rotation);
        float rise = h.Body.worldCenterOfMass.y - com0, height = Lowest() - floorY;
        Debug.Log($"[HammerTest] pinch on the shank {F(atY * 1000)} mm up the handle ({F(gap * 1000)} mm between the pads), 2 x {F(squeeze)} N: centre of mass up {F(rise * 1000)} mm, lowest point {F(height * 1000)} mm off the floor, slipped {F(slip * 1000)} mm, pivoted {F(tilt)} deg about the pinch");
        Check(rise > 0.18f && slip < 0.005f && tilt < 10f, $"pinch: held and lifted (centre of mass up {F(rise * 1000)} mm, slip {F(slip * 1000)} mm, pivot {F(tilt)} deg)");
        // Give: let go
        segment = "give (let go from 20 cm)";
        fixedStep = null;
        foreach (var p in pads) Destroy(p.gameObject);
        Destroy(palm.gameObject);
        yield return Steps(300);
        Check(h.OnGround && h.Body.velocity.magnitude < 0.005f, "give: back on the ground at rest");
        Destroy(slab);
    }

    // ---- helpers --------------------------------------------------------------------------------------------------------
    static string V(Vector3 v) => $"({F(v.x)}, {F(v.y)}, {F(v.z)})";

    void Check(bool ok, string what)
    {
        Debug.Log($"[HammerTest] {(ok ? "ok  " : "FAIL")} {what}");
        if (!ok) failures.Add(what);
    }

    IEnumerator Steps(int n) { var w = new WaitForFixedUpdate(); for (int i = 0; i < n; i++) yield return w; }

    Vector3 FindSpot()
    {
        // a clear patch of the warehouse floor (or wherever the scene's hammer lies, if there is no floor there)
        var p = new Vector3(-8f, 5f, -6f);
        // (a floor, not terrain: the URC site is shifted so its C2 area is at the origin, and (-8, -6) lands beside the C2)
        if (Physics.Raycast(p, Vector3.down, out var hit, 20f, ~0, QueryTriggerInteraction.Ignore) && !(hit.collider is TerrainCollider))
        { floorY = hit.point.y; floorMat = hit.collider.sharedMaterial; return new Vector3(p.x, floorY, p.z); }
        // the fetch hammer (the one with ground truth), not a staged copy
        var all = FindObjectsOfType<RockPickHammer>();
        var src = (all.FirstOrDefault(x => x.GetComponent<HammerRos>() != null) ?? all.First()).transform.position;
        Physics.Raycast(src + Vector3.up * 2f + Vector3.right * 2f, Vector3.down, out hit, 20f, ~0, QueryTriggerInteraction.Ignore);
        floorY = hit.point.y; floorMat = hit.collider != null ? hit.collider.sharedMaterial : null;
        if (SoilProp.On && SoilWorld.Instance != null && SoilWorld.Instance.Active) floorY = SoilWorld.Instance.SurfaceHeight(new Vector3(src.x + 2f, floorY, src.z));
        Debug.Log($"[HammerTest] no floor at (-8, -6): testing 2 m east of the scene's fetch hammer, on {(hit.collider != null ? hit.collider.name : "nothing")}");
        return new Vector3(src.x + 2f, floorY, src.z);
    }

    void Place(Vector3 pos, Quaternion rot)
    {
        h.Body.velocity = Vector3.zero; h.Body.angularVelocity = Vector3.zero;
        h.transform.SetPositionAndRotation(pos, rot);
        h.Body.position = pos; h.Body.rotation = rot;
        Physics.SyncTransforms();
        h.Body.WakeUp();
    }

    /// <summary>How deep the hull vertices near the bottom are below the ground right under them (m; terrain isn't flat).</summary>
    float Sink()
    {
        float lowest = Lowest(), worst = -1f;
        var body = Matrix4x4.TRS(h.Body.position, h.Body.rotation, Vector3.one);
        foreach (var c in h.GetComponentsInChildren<MeshCollider>())
        {
            var m = body * (h.transform.worldToLocalMatrix * c.transform.localToWorldMatrix);
            foreach (var v in c.sharedMesh.vertices)
            {
                Vector3 w = m.MultiplyPoint3x4(v);
                if (w.y > lowest + 0.02f) continue;
                float ground = float.MinValue;
                foreach (var hit in Physics.RaycastAll(w + Vector3.up * 0.3f, Vector3.down, 0.6f, ~0, QueryTriggerInteraction.Ignore))
                    if (hit.collider.attachedRigidbody != h.Body && Touch(c, hit.collider)) ground = Mathf.Max(ground, hit.point.y);
                if (ground > float.MinValue) { float d = ground - w.y; if (d > worst) { worst = d; lowestLocal = v; } }
            }
        }
        return worst;
    }

    /// <summary>On soil the hammer lies on the ground you see (<see cref="SoilProp"/>), not on the terrain's collider up to some cm over it.</summary>
    static bool Touch(Collider a, Collider b) => !Physics.GetIgnoreLayerCollision(a.gameObject.layer, b.gameObject.layer) && !Physics.GetIgnoreCollision(a, b);

    /// <summary>Lowest point of the collision hulls (their vertices: a rotated hull's bounds are a loose box).</summary>
    Vector3 lowestLocal;
    float Lowest()
    {
        float y = float.MaxValue;
        // from the body's pose: with interpolation the transforms lag the physics between frames
        var body = Matrix4x4.TRS(h.Body.position, h.Body.rotation, Vector3.one);
        foreach (var c in h.GetComponentsInChildren<MeshCollider>())
        {
            var m = body * (h.transform.worldToLocalMatrix * c.transform.localToWorldMatrix);
            foreach (var v in c.sharedMesh.vertices)
            {
                float wy = m.MultiplyPoint3x4(v).y;
                if (wy < y) { y = wy; lowestLocal = v; }
            }
        }
        return y;
    }

    void OnImpact(RockPickHammer hm, RockPickHammer.Impact e)
    {
        if (hm != h) return;
        int s = (int)(Time.fixedTime * SR);
        pending.Add((s, $"{F(Time.fixedTime)},{segment},{e.part},{e.hard},{e.joules:E3},{F(e.speed)}"));
    }

    void FixedUpdate()
    {
        fixedStep?.Invoke();
        RenderAudio();
    }

    void RenderAudio()
    {
        double target = Time.fixedTime * SR;
        int n = (int)(target - rendered);
        if (n <= 0) return;
        rendered += n;
        if (mono.Length < n) mono = new float[n];
        var mix = new float[n];
        foreach (var e in SoundEmitter.All)
        {
            Array.Clear(mono, 0, n);
            e.RenderOffline(mono, n, SR, null);
            float g = 1f / Mathf.Max((e.transform.position - mic).magnitude, 0.2f);
            for (int i = 0; i < n; i++) mix[i] += mono[i] * g;
        }
        rec.AddRange(mix);
        // each impact's peak at the mic within 60 ms, scaled to 1 m
        int end = (int)rendered, w = SR * 60 / 1000;
        for (int i = 0; i < pending.Count; i++)
        {
            var (s0, what) = pending[i];
            if (end < s0 + w) continue;
            int a = s0 - (end - rec.Count);
            float pk = 0;
            for (int j = Mathf.Max(0, a); j < Mathf.Min(rec.Count, a + w); j++) pk = Mathf.Max(pk, Mathf.Abs(rec[j]));
            float d = h != null ? Mathf.Max((h.Body.worldCenterOfMass - mic).magnitude, 0.2f) : 1f;
            float db = Db(pk * d);
            impacts.AppendLine($"{what},{F(db)},{Mathf.Max(0, a)}");
            var parts = what.Split(',');
            impactLog.Add((parts[1], float.Parse(parts[4], CultureInfo.InvariantCulture), db));
            pending.RemoveAt(i--);
        }
    }

    static float Db(float pa) => 20f * Mathf.Log10(Mathf.Max(pa, 1e-9f) / 2e-5f);

    void WriteWav()
    {
        float pk = rec.Count > 0 ? rec.Max(Mathf.Abs) : 0;
        Debug.Log($"[HammerTest] recording: {rec.Count / (float)SR:F1} s, peak {Db(pk):F0} dB SPL at the mic");
        Check(pk > 0, "the hammer makes sound");
        foreach (var grp in impactLog.GroupBy(q => q.seg))
            Debug.Log($"[HammerTest] {grp.Key}: {grp.Count()} impacts, {F(grp.Min(q => q.joules))}-{F(grp.Max(q => q.joules))} J, {F(grp.Min(q => q.db))}-{F(grp.Max(q => q.db))} dB peak at 1 m");
        // full scale 10 Pa (114 dB): drops at 1 m peak ~110 dB and would clip at the sim's 0.4 Pa
        AudioRecorder.WriteWav(Path.Combine(dir, "hammer.wav"), rec, null, 1f / 10f, SR);
    }

    // ---- pictures (only with a graphics device) -------------------------------------------------------------------
    IEnumerator Pictures(RockPickHammer[] hammers)
    {
        if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) yield break;
        var cam = new GameObject("Hammer test camera").AddComponent<Camera>();
        cam.nearClipPlane = 0.01f; cam.farClipPlane = 300;
        var main = Camera.main;
        if (main != null) { cam.clearFlags = main.clearFlags; cam.backgroundColor = main.backgroundColor; }
        var rt = new RenderTexture(1600, 900, 24) { antiAliasing = 4 };
        var tex = new Texture2D(1600, 900, TextureFormat.RGB24, false);
        IEnumerator Shot(string name, Vector3 from, Vector3 at, float fov)
        {
            yield return new WaitForEndOfFrame();
            cam.fieldOfView = fov;
            cam.transform.position = from; cam.transform.LookAt(at);
            cam.targetTexture = rt; cam.Render();
            RenderTexture.active = rt; tex.ReadPixels(new Rect(0, 0, 1600, 900), 0, 0); tex.Apply(); RenderTexture.active = null;
            File.WriteAllBytes(Path.Combine(dir, $"{name}.jpg"), tex.EncodeToJPG(90));
        }
        for (int i = 0; i < hammers.Length; i++)
        {
            var hm = hammers[i];
            Vector3 c = hm.Body.worldCenterOfMass, head = hm.transform.TransformPoint(0, 0.286f, 0), pick = hm.transform.TransformPoint(0.09f, 0.282f, 0);
            Vector3 face = hm.transform.TransformPoint(-0.055f, 0.286f, 0), mid = hm.transform.TransformPoint(0, 0.15f, 0);
            Vector3 side = -hm.transform.forward;   // the upper side when lying
            if (Vector3.Dot(side, Vector3.up) < 0) side = -side;
            yield return Shot($"{i}_top", mid + side * 0.42f + hm.transform.right * 0.02f, mid, 50);
            yield return Shot($"{i}_three_quarter", mid + side * 0.25f - hm.transform.right * 0.25f + hm.transform.up * 0.12f, mid + hm.transform.up * 0.05f, 50);
            yield return Shot($"{i}_head", head + side * 0.14f + hm.transform.up * 0.1f - hm.transform.right * 0.06f, head, 50);
            yield return Shot($"{i}_pick", pick + side * 0.05f + hm.transform.right * 0.08f + hm.transform.up * 0.03f, pick, 45);
            yield return Shot($"{i}_face", face + side * 0.05f - hm.transform.right * 0.09f, face, 45);
            yield return Shot($"{i}_rover_eye", c + Vector3.up * 0.9f - Vector3.ProjectOnPlane(hm.transform.position - (main != null ? main.transform.position : c - Vector3.forward), Vector3.up).normalized * 1.5f, c, 45);
        }
        if (main != null) yield return Shot("scene", main.transform.position, main.transform.position + main.transform.forward, main.fieldOfView);
        cam.targetTexture = null;
        Destroy(cam.gameObject); rt.Release();
    }
}
