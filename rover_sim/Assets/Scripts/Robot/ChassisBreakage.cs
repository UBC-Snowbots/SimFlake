using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// Breakable rover chassis: each wheel (on its motor shaft), bogie pivot, rocker pivot and the camera mast has a strength.
/// When the load through it exceeds that, the part and everything on it come off as loose debris (it falls and tumbles,
/// its motors and sensors are cut off). <see cref="Repair"/> puts everything back.
///
/// Load = the same Newton-Euler sum as <see cref="ArmBreakage"/>: everything beyond the joint, m (a - g) and I alpha + w x I w
/// from position differences, minus the outside forces on it: PhysX contacts (collision impulses, <see cref="ArmLinkContacts"/>)
/// and the tyre model's forces (soil and rays, <see cref="DriveWheel.Soil"/>); PhysX reports no friction impulse, so on PhysX
/// ground the tyre's friction is estimated (<see cref="DriveWheel.PhysxFrictionEstimate"/>). The load vectors are low-pass
/// filtered over <see cref="FilterTime"/> in the part's frame before their sizes are taken: rigid PhysX contacts give one-step
/// spikes and the soil model buzzes at ~100 Hz, neither of which a real tyre and structure pass on.
///   Wheel: the hub slides off the shaft (force along the axle) or is levered off it (bending moment). Radial load goes
///          through the shaft into the motor's bearings and doesn't count; the axle's own torque is the motor's.
///   Bogie / rocker pivot: force through the pivot and bending (not the pivot's free rotation).
///   Mast (chassis_2026's PTZ pole, a fixed joint): force and moment at its foot on the frame.
///
/// Strengths are in multiples of the rover's own weight (W, N) and W x wheel radius (N·m), so the mini rover's parts are
/// as strong for its size as the big rovers'. They are estimates, set from the peak loads of regular driving (drive bench,
/// URC site, ChassisPlayground drops: see <see cref="Strengths"/>): wheels weakest, then the mast, bogies, rockers.
/// Only the wheels have a dial (<see cref="WheelStrength"/>, Esc > ADVANCED > ROVER BODY, <c>--wheel-strength 0.5</c>): the
/// team's wheels have come off in testing. Shots (the astronaut's shotgun, <see cref="RobotDamage"/>) weaken a part
/// (<see cref="Joint.integrity"/>) and take it off at zero health.
///
/// Added to every rover at runtime by <see cref="MotorController"/>. Player flags: <c>--no-chassis-breakage</c> (loads still
/// measured), <c>--chassis-peaks</c> (log every part's peak load when the rover goes away: bench runs).
/// </summary>
[DefaultExecutionOrder(60)]   // after DriveWheel (0): the tyre model's forces of this step are known
public class ChassisBreakage : MonoBehaviour
{
    public enum Part { Wheel, Bogie, Rocker, Mast }

    public class Joint
    {
        public string name, label;
        public Part part;
        public ArticulationBody body, parentBody;
        public ArticulationBody[] subtree;
        public Vector3 pivotLocal;                 // in the body's space
        public float maxForce, maxMoment;          // N, N·m before WheelStrength and integrity
        public bool broken;                        // came off (itself)
        public bool carried;                       // on a part that came off: no load checks any more, but it can still be shot off the debris
        public string brokeBecause;
        /// <summary>Filtered force (N) and moment (N·m) now, load = largest fraction of the limits, peak = highest so far.</summary>
        public float force, moment, load, peak, peakForce, peakMoment;
        internal Vector3 fLocal, mLocal;           // filtered load vectors in the body's frame
        /// <summary>1 = sound, less after being shot: the strengths are multiplied by it.</summary>
        public float integrity = 1f;
        public float Scale => Mathf.Max((part == Part.Wheel ? WheelStrength : 1f) * integrity, 1e-3f);
        public float ForceLimit => maxForce * Scale;
        public float MomentLimit => maxMoment * Scale;
        // to put it back
        internal Transform homeParent;
        internal Vector3 homePos;
        internal Quaternion homeRot;
        // the joint's anchors: a body that becomes its own root gets its parent anchor recomputed (matchAnchors)
        internal Vector3 parentAnchorPos, anchorPos;
        internal Quaternion parentAnchorRot, anchorRot;
        internal int order;
        internal readonly List<Carried> sensors = new List<Carried>();
    }

    internal class Carried
    {
        public Transform t, homeParent;
        public Vector3 homePos;
        public Quaternion homeRot;
        public Behaviour[] scripts;
        public List<Behaviour> turnedOff = new List<Behaviour>();   // the ones that were on when it came off
    }

    // ---------------------------------------------------------------- settings

    /// <summary>The one dial: wheel strength, x the hardcoded value (both force and moment). 0.5 = wheels come off twice as easily.</summary>
    public static float WheelStrength = ArgFloat("--wheel-strength", 1f);
    public static bool Breakable = !HasArg("--no-chassis-breakage");
    public static bool LogPeaks = HasArg("--chassis-peaks");
    const float FilterTime = 0.1f;
    const float SpikeCap = 3f;
    const float ArmingDelay = 1.5f;   // the drop at spawn and the start-up coast (DriveWheel.startupCoast)

    /// <summary>Hardcoded strengths: force in rover weights, moment in rover weight x wheel radius; then shot health (pellet = 25).
    /// Peaks measured in regular driving with the 0.1 s filter (bench + URC site + drops; see the comment in the code).</summary>
    public static (float force, float moment, float health) Strengths(Part p)
    {
        switch (p)
        {
            case Part.Wheel: return (WheelForceW, WheelMomentWR, 75f);
            case Part.Mast: return (MastForceW, MastMomentWR, 120f);
            case Part.Bogie: return (BogieForceW, BogieMomentWR, 300f);
            default: return (RockerForceW, RockerMomentWR, 500f);
        }
    }
    // Peaks with the 0.1 s vector filter (W = rover weight, WR = W x wheel radius; all three rovers, breakage off):
    //   regular driving (keyboard Shift arcs and point turns at 1.6 rad/s, 2 m/s + full stop, reverse; drive bench;
    //   URC site flats and T1 ridge at 1.5 m/s; 0.3 m drop at 1 m/s): wheel 0.19 W along the axle / 0.28 WR bending,
    //   mast 0.09 W / 0.67 WR, bogie 0.59 W / 1.13 WR, rocker 0.51 W / 1.28 WR.
    //   0.6 / 1.0 m drops at 1 m/s: wheel 0.40 W / 0.73 WR, mast 0.12 W / 2.5 WR, bogie 1.35 W / 1.59 WR, rocker 1.55 W / 3.17 WR.
    // Strengths: regular driving stays under ~30 % everywhere; drops take wheels to 45-91 % (chassis_2024's front wheel off a 1 m
    // drop), the mast to ~50 %, bogies and rockers to ~40-50 %. WHEEL STRENGTH 0.5 = wheels come off on 0.6-1 m drops.
    const float WheelForceW = 0.8f, WheelMomentWR = 1.0f;
    const float MastForceW = 1.5f, MastMomentWR = 5f;
    const float BogieForceW = 3f, BogieMomentWR = 4f;
    const float RockerForceW = 5f, RockerMomentWR = 8f;

    /// <summary>A part came off: (rover, part).</summary>
    public static event Action<ChassisBreakage, Joint> Broke;

    public readonly List<Joint> joints = new List<Joint>();
    public bool AnyBroken => joints.Any(j => j.broken);
    public float Weight { get; private set; }
    public float WheelRadius { get; private set; }

    class Kin
    {
        public Vector3 com, vel, w;
        public int samples;
        public Vector3 force, moment;
        public ArmLinkContacts contacts;
        public DriveWheel wheel;
        public Vector3 soilForce, soilTorque, soilHub;   // applied in the step just simulated
        public Vector3 friction, frictionPoint;          // PhysX ground friction, estimated (contacts report the normal impulse only)
    }
    readonly Dictionary<ArticulationBody, Kin> kin = new Dictionary<ArticulationBody, Kin>();
    readonly List<GameObject> debris = new List<GameObject>();
    float startTime;
    int breaks;
    ArticulationBody root;

    static readonly Type[] SensorTypes =
        { typeof(RGBCameraCapture), typeof(CompressedCameraCapture), typeof(DepthCameraCapture), typeof(ImuSensor), typeof(HorizontalLidarScanner), typeof(LocationStuff) };

    // ---------------------------------------------------------------- set up

    void Start()
    {
        startTime = Time.time;
        var bodies = GetComponentsInChildren<ArticulationBody>().Where(b => b.GetComponentInParent<ArmBreakage>() == null).ToArray();
        root = bodies.FirstOrDefault(b => b.isRoot);
        if (root == null) { enabled = false; return; }

        foreach (var b in bodies)
        {
            if (b == root) continue;
            Part part;
            string n = b.name.ToLowerInvariant();
            if (b.GetComponent<DriveWheel>() != null) part = Part.Wheel;
            else if (n.Contains("differential")) continue;   // the differential bar: a linkage, held by drives
            else if (n.Contains("rocker")) part = Part.Rocker;
            else if (n.Contains("bogie")) part = Part.Bogie;
            else if (b.jointType == ArticulationJointType.FixedJoint) part = Part.Mast;
            else continue;
            var j = new Joint
            {
                name = b.name, label = NiceName(b.name, part), part = part, body = b,
                parentBody = b.transform.parent.GetComponentInParent<ArticulationBody>(),
                homeParent = b.transform.parent, homePos = b.transform.localPosition, homeRot = b.transform.localRotation,
                parentAnchorPos = b.parentAnchorPosition, parentAnchorRot = b.parentAnchorRotation, anchorPos = b.anchorPosition, anchorRot = b.anchorRotation,
                pivotLocal = b.anchorPosition,
            };
            if (part == Part.Mast) SetUpMast(j);
            joints.Add(j);
        }
        // for standing it up again after a repair: the root's tilt in its rest pose, its height over the wheels' lowest point
        var rt = root.transform;
        restTilt = Quaternion.Inverse(Quaternion.Euler(0, Yaw(rt.forward), 0)) * rt.rotation;
        float low = float.PositiveInfinity;
        foreach (var w in GetComponentsInChildren<DriveWheel>()) foreach (var r in w.GetComponentsInChildren<Renderer>()) low = Mathf.Min(low, r.bounds.min.y);
        restHeight = float.IsInfinity(low) ? 0.3f : rt.position.y - low;
        foreach (var b in bodies)
        {
            if (!b.TryGetComponent(out ArmLinkContacts c)) c = b.gameObject.AddComponent<ArmLinkContacts>();
            kin[b] = new Kin { contacts = c, wheel = b.GetComponent<DriveWheel>() };
        }
        RefreshSubtrees();
    }

    // Strengths from the rover's weight and wheel radius. On the first physics step: DriveWheel measures its radius in its
    // own Start, which may run after this one (a rover swapped in at runtime).
    void Size()
    {
        sized = true;
        Weight = GetComponentsInChildren<ArticulationBody>().Where(b => b.GetComponentInParent<ArmBreakage>() == null).Sum(b => b.mass) * Physics.gravity.magnitude;
        var wheels = GetComponentsInChildren<DriveWheel>();
        WheelRadius = wheels.Length > 0 ? wheels.Max(w => w.Radius) : 0f;
        if (WheelRadius <= 0) WheelRadius = 0.1f;
        foreach (var j in joints)
        {
            var (f, m, _) = Strengths(j.part);
            j.maxForce = f * Weight; j.maxMoment = m * Weight * WheelRadius;
        }
    }
    bool sized;
    Quaternion restTilt = Quaternion.identity;
    float restHeight;
    static float Yaw(Vector3 f) => Mathf.Atan2(f.x, f.z) * Mathf.Rad2Deg;

    // The mast's foot (lowest point of its colliders, in the rover's up direction) is where it bends; sensors at its head
    // (chassis_2026's camera block sits under base_link/Sensors) go with it when it breaks.
    void SetUpMast(Joint j)
    {
        var rt = root.transform;
        var cols = j.body.GetComponentsInChildren<Collider>().Where(c => c.attachedArticulationBody == j.body).ToArray();
        if (cols.Length == 0) return;
        bool any = false; var lb = new Bounds();
        foreach (var c in cols)
        {
            var wb = c.bounds;
            for (int i = 0; i < 8; i++)
            {
                Vector3 p = rt.InverseTransformPoint(wb.center + Vector3.Scale(wb.extents, new Vector3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2f - 1)));
                if (!any) { lb = new Bounds(p, Vector3.zero); any = true; } else lb.Encapsulate(p);
            }
        }
        j.pivotLocal = j.body.transform.InverseTransformPoint(rt.TransformPoint(new Vector3(lb.center.x, lb.min.y, lb.center.z)));
        var near = lb; near.Expand(0.16f);
        var seen = new HashSet<GameObject>();
        foreach (var type in SensorTypes)
            foreach (Behaviour s in GetComponentsInChildren(type, true))
            {
                if (!seen.Add(s.gameObject) || s.GetComponentInParent<ArticulationBody>() != root) continue;
                if (s.GetComponentInParent<ArmBreakage>() != null) continue;
                Vector3 local = rt.InverseTransformPoint(s.transform.position);
                if (!near.Contains(local) || local.y < lb.center.y) continue;   // the upper half of the mast: the head
                j.sensors.Add(new Carried { t = s.transform, homeParent = s.transform.parent, homePos = s.transform.localPosition, homeRot = s.transform.localRotation,
                                            scripts = SensorTypes.SelectMany(t => s.GetComponents(t)).OfType<Behaviour>().ToArray() });
            }
    }

    static string NiceName(string n, Part p)
    {
        string s = n.Replace("_wheel_link", "").Replace("_link", "").Replace("_Link", "");
        // mini rover / chassis_2026: WFL = wheel front left
        if (p == Part.Wheel && s.Length == 3 && s[0] == 'W')
            s = (s[1] == 'F' ? "FRONT " : s[1] == 'M' ? "MIDDLE " : "BACK ") + (s[2] == 'L' ? "LEFT" : "RIGHT");
        if (s.StartsWith("Rocker") || s.StartsWith("Bogie")) s = (s.EndsWith("L") ? "LEFT " : "RIGHT ") + s.Substring(0, s.Length - 1);
        s = s.Replace('_', ' ').ToUpperInvariant();
        return p switch
        {
            Part.Wheel => s + " WHEEL",
            Part.Mast => "CAMERA MAST",
            _ => s.Contains("BOGIE") || s.Contains("ROCKER") ? s : s + " " + p.ToString().ToUpperInvariant(),
        };
    }

    void RefreshSubtrees()
    {
        foreach (var j in joints) j.subtree = j.body.GetComponentsInChildren<ArticulationBody>();
    }

    /// <summary>Is this part (a sensor, a wheel) still on the rover? False once it came off with a broken part.</summary>
    public static bool OnRover(Component c, Transform rover) => c != null && rover != null && c.transform.IsChildOf(rover);

    // ---------------------------------------------------------------- loads

    void FixedUpdate()
    {
        float dt = Time.fixedDeltaTime;
        if (dt <= 0 || root == null) return;
        if (!sized) Size();
        Vector3 g = Physics.gravity;

        foreach (var kv in kin)
        {
            var b = kv.Key; var k = kv.Value;
            if (b == null || !b.isActiveAndEnabled) continue;
            Vector3 com = b.worldCenterOfMass, w = b.angularVelocity;
            if (k.samples > 0 && (com - k.com).sqrMagnitude > 0.25f) k.samples = 0;   // teleported (bench respawn, rover swap)
            Vector3 vel = k.samples > 0 ? (com - k.com) / dt : Vector3.zero;
            if (k.samples >= 2)
            {
                Vector3 a = (vel - k.vel) / dt, alpha = (w - k.w) / dt;
                k.force = b.mass * (a - (b.useGravity ? g : Vector3.zero));
                Quaternion R = b.transform.rotation * b.inertiaTensorRotation;
                k.moment = R * Vector3.Scale(b.inertiaTensor, Quaternion.Inverse(R) * alpha)
                         + Vector3.Cross(w, R * Vector3.Scale(b.inertiaTensor, Quaternion.Inverse(R) * w));
            }
            k.com = com; k.vel = vel; k.w = w;
            k.samples = Math.Min(k.samples + 1, 3);
        }

        foreach (var k in kin.Values)
        {
            var w = k.wheel;
            if (w != null && w.isActiveAndEnabled && w.PhysxContact.grounded) { k.friction = w.PhysxFrictionEstimate(); k.frictionPoint = w.PhysxContact.point; }
            else k.friction = Vector3.zero;
        }

        float blend = Mathf.Clamp01(dt / FilterTime);
        bool armed = Time.time - startTime > ArmingDelay;
        Joint toBreak = null;
        foreach (var j in joints)
        {
            if (j.broken || j.carried || j.body == null || j.subtree == null) continue;
            var b = j.body;
            Vector3 p = b.transform.TransformPoint(j.pivotLocal);
            Vector3 F = Vector3.zero, M = Vector3.zero;
            bool valid = true;
            foreach (var s in j.subtree)
            {
                if (s == null || !kin.TryGetValue(s, out var k)) continue;
                if (k.samples < 3) { valid = false; break; }
                F += k.force;
                M += Vector3.Cross(k.com - p, k.force) + k.moment;
                var c = k.contacts;
                for (int i = 0; i < c.forces.Count; i++)
                {
                    F -= c.forces[i];
                    M -= Vector3.Cross(c.points[i] - p, c.forces[i]);
                }
                F -= k.soilForce + k.friction;
                M -= Vector3.Cross(k.soilHub - p, k.soilForce) + k.soilTorque + Vector3.Cross(k.frictionPoint - p, k.friction);
            }
            if (!valid) continue;
            // Filter the vectors (in the part's own frame), then take sizes: vibration (rigid contacts, the soil model's ~100 Hz
            // buzz) averages out instead of being rectified into a steady load.
            // A single step's input is capped at SpikeCap x the limit: one-step spikes of the tyre model against rock (12.8 kN on
            // one wheel at the URC site's talus toe) would otherwise still pass 1/20 of themselves through the filter. To break, a
            // load has to last (about 7 steps = 35 ms at 3x the limit, longer when smaller), as a real hub or pivot needs.
            var inv = Quaternion.Inverse(b.transform.rotation);
            F = Vector3.ClampMagnitude(F, SpikeCap * Mathf.Max(j.ForceLimit, 1e-3f));
            M = Vector3.ClampMagnitude(M, SpikeCap * Mathf.Max(j.MomentLimit, 1e-3f));
            j.fLocal += (inv * F - j.fLocal) * blend;
            j.mLocal += (inv * M - j.mLocal) * blend;
            Vector3 axis = (b.anchorRotation * Vector3.right).normalized, Fl = j.fLocal, Ml = j.mLocal;
            switch (j.part)
            {
                case Part.Wheel: j.force = Mathf.Abs(Vector3.Dot(Fl, axis)); j.moment = (Ml - Vector3.Dot(Ml, axis) * axis).magnitude; break;
                case Part.Mast: j.force = Fl.magnitude; j.moment = Ml.magnitude; break;
                default: j.force = Fl.magnitude; j.moment = (Ml - Vector3.Dot(Ml, axis) * axis).magnitude; break;
            }
            j.load = Mathf.Max(j.force / Mathf.Max(j.ForceLimit, 1e-3f), j.moment / Mathf.Max(j.MomentLimit, 1e-3f));
            if (armed)
            {
                j.peak = Mathf.Max(j.peak, j.load); j.peakForce = Mathf.Max(j.peakForce, j.force); j.peakMoment = Mathf.Max(j.peakMoment, j.moment);
            }
            if (armed && Breakable && j.load > 1f && (toBreak == null || j.load > toBreak.load)) toBreak = j;
        }

        // this step's outside forces, for the next step's sums
        foreach (var k in kin.Values)
        {
            k.contacts.Clear();
            var w = k.wheel;
            if (w != null && w.isActiveAndEnabled && w.Soil.grounded) { k.soilForce = w.Soil.force; k.soilTorque = w.Soil.torque; k.soilHub = w.HubWorld; }
            else k.soilForce = k.soilTorque = Vector3.zero;
        }
        if (toBreak != null) Break(toBreak, null);
    }

    // ---------------------------------------------------------------- breaking off

    /// <summary>Take this part off now. <paramref name="why"/> = the reason for the log (null: the load that did it). Also works on a
    /// part that already came off with another (a wheel on a rocker that was shot off): it comes off that debris.</summary>
    public void Break(Joint j, string why)
    {
        if (j == null || j.broken || j.body == null) return;
        j.brokeBecause = why ?? (j.force / j.ForceLimit >= j.moment / j.MomentLimit
            ? $"{j.force:0} N {(j.part == Part.Wheel ? "along the axle" : "")} > {j.ForceLimit:0} N"
            : $"{j.moment:0} N·m bending > {j.MomentLimit:0} N·m");
        j.broken = true;
        j.order = ++breaks;
        var b = j.body;
        var go = b.gameObject;
        Vector3 v = kin.TryGetValue(b, out var k) && k.samples > 0 ? k.vel : b.velocity, w = b.angularVelocity;

        // cables torn: sensors on it go offline and ride along
        foreach (var s in j.sensors)
        {
            if (s.t == null) continue;
            s.t.SetParent(b.transform, true);
            s.turnedOff.Clear();
            foreach (var sc in s.scripts) if (sc != null && sc.enabled) { s.turnedOff.Add(sc); sc.enabled = false; }
        }
        foreach (var jj in joints)
            if (jj != j && !jj.broken && jj.body != null && jj.body.transform.IsChildOf(b.transform)) jj.carried = true;
        var parentCols = j.parentBody != null ? j.parentBody.GetComponentsInChildren<Collider>().Where(c => c.attachedArticulationBody == j.parentBody).ToArray() : new Collider[0];
        foreach (var dw in go.GetComponentsInChildren<DriveWheel>()) dw.Detach();

        var was = ArticulationMemory.Of(b);
        go.SetActive(false);                      // leaves the rover's articulation
        go.transform.SetParent(null, true);
        if (gameObject.scene.IsValid() && go.scene != gameObject.scene) SceneManager.MoveGameObjectToScene(go, gameObject.scene);
        b.immovable = false;
        b.useGravity = true;
        go.SetActive(true);                       // its own articulation now, nothing drives it
        was.Restore();                            // both were made anew, with every joint at 0 (also a mounted arm's)
        b.velocity = v;
        b.angularVelocity = w;
        // it overlaps the part it was fixed to (convex hulls are fatter than the parts): no pop out of it
        var mine = go.GetComponentsInChildren<Collider>();
        foreach (var a in mine) foreach (var c in parentCols) if (a != null && c != null) Physics.IgnoreCollision(a, c, true);
        debris.Add(go);

        RefreshSubtrees();
        foreach (var kk in kin.Values) kk.samples = 0;   // the break itself is not an acceleration
        Debug.Log($"[ChassisBreakage] {name}: {j.label} ({j.name}) came off: {j.brokeBecause}");
        Broke?.Invoke(this, j);
        GetComponent<RobotDamage>()?.Apply();
    }

    /// <summary>Everything back on: broken parts in place again (rest pose), sensors reconnected, strengths and peaks reset.</summary>
    public void Repair()
    {
        var back = new List<GameObject>();
        var was = ArticulationMemory.Of(root);      // a mounted arm stays as it is (the rover's own joints: StandUp)
        foreach (var j in joints.Where(x => x.broken).OrderByDescending(x => x.order))
        {
            if (j.body == null) continue;
            var go = j.body.gameObject;
            go.SetActive(false);
            go.transform.SetParent(j.homeParent, false);
            go.transform.localPosition = j.homePos;
            go.transform.localRotation = j.homeRot;
            j.body.anchorPosition = j.anchorPos; j.body.anchorRotation = j.anchorRot;
            j.body.parentAnchorPosition = j.parentAnchorPos; j.body.parentAnchorRotation = j.parentAnchorRot;
            // what came off with it (a bogie on a rocker, wheels) back to its rest pose too: the debris swung about
            foreach (var c in joints)
                if (c != j && c.body != null && !c.broken && c.body.transform.IsChildOf(go.transform))
                {
                    c.body.transform.localPosition = c.homePos;
                    c.body.transform.localRotation = c.homeRot;
                }
            foreach (var s in j.sensors)
            {
                if (s.t == null) continue;
                s.t.SetParent(s.homeParent, false);
                s.t.localPosition = s.homePos; s.t.localRotation = s.homeRot;
            }
            go.SetActive(true);
            foreach (var dw in go.GetComponentsInChildren<DriveWheel>()) dw.Reattach();
            foreach (var s in j.sensors) { foreach (var sc in s.turnedOff) if (sc != null) sc.enabled = true; s.turnedOff.Clear(); }
            debris.Remove(go);
            back.Add(go);
            j.broken = false;
        }
        foreach (var j in joints)
        {
            j.carried = false; j.integrity = 1f; j.brokeBecause = null;
            j.force = j.moment = j.load = 0; j.fLocal = j.mLocal = Vector3.zero;
            if (j.body != null) foreach (var d in j.body.GetComponents<Damageable>()) if (d.kind == Damageable.Kind.Structure) d.Repair();
        }
        if (back.Count > 0)
        {
            // as RobotPhysicsSetup: the rover's own parts don't collide with each other
            var mine = back.SelectMany(g => g.GetComponentsInChildren<Collider>(true)).ToArray();
            var mineSet = new HashSet<Collider>(mine);
            var rest = GetComponentsInChildren<Collider>(true).Where(c => !mineSet.Contains(c)).ToArray();
            foreach (var a in mine) foreach (var c in rest) Physics.IgnoreCollision(a, c, true);
            foreach (var group in mine.GroupBy(c => c.attachedArticulationBody).ToArray())
                foreach (var a in group) foreach (var c in mine) if (c.attachedArticulationBody != group.Key) Physics.IgnoreCollision(a, c, true);
            Debug.Log($"[ChassisBreakage] {name}: repaired ({back.Count} parts put back)");
        }
        RefreshSubtrees();
        if (back.Count > 0) { was.Restore(); StandUp(); }
        ResetPeaks();
        foreach (var k in kin.Values) k.samples = 0;
        startTime = Time.time;
        GetComponent<RobotDamage>()?.Apply();
    }

    // After a repair the rover may lie on its belly (a rocker or bogie was off) and the parts put back would sit in the ground:
    // every joint back to its rest angle, nothing moving, upright with the same heading, 5 cm above the ground (as RoverSwap).
    void StandUp()
    {
        var rt = root.transform;
        Vector3 p = rt.position;
        float ground = float.NegativeInfinity;
        foreach (var h in Physics.RaycastAll(p + Vector3.up * 3f, Vector3.down, 20f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
            if (!h.transform.IsChildOf(transform) && !debris.Any(d => d != null && h.transform.IsChildOf(d.transform)) && h.collider.attachedArticulationBody == null && h.point.y > ground)
                ground = h.point.y;
        if (float.IsInfinity(ground)) ground = p.y - restHeight;
        foreach (var b in GetComponentsInChildren<ArticulationBody>())
        {
            if (b.isRoot || b.GetComponentInParent<ArmBreakage>() != null) continue;
            int n = b.dofCount;
            if (n == 0) continue;
            var zero = n == 1 ? new ArticulationReducedSpace(0f) : n == 2 ? new ArticulationReducedSpace(0f, 0f) : new ArticulationReducedSpace(0f, 0f, 0f);
            b.jointPosition = zero;
            b.jointVelocity = zero;
        }
        root.TeleportRoot(new Vector3(p.x, ground + restHeight + 0.05f, p.z), Quaternion.Euler(0, Yaw(rt.forward), 0) * restTilt);
        root.velocity = Vector3.zero;
        root.angularVelocity = Vector3.zero;
        foreach (var arm in GetComponentsInChildren<ArmBreakage>()) arm.Moved();
    }

    public void ResetPeaks() { foreach (var j in joints) j.peak = j.peakForce = j.peakMoment = 0; }

    /// <summary>One line per part: peak force / moment (absolute and in rover weights / weight x wheel radius) and peak load.</summary>
    public string PeakReport() => string.Join("; ", joints.Select(j =>
        $"{j.name} F {j.peakForce:0} N ({j.peakForce / Weight:0.00} W) M {j.peakMoment:0.0} N·m ({j.peakMoment / (Weight * WheelRadius):0.00} WR) {j.peak * 100:0}%"));

    void OnDestroy()
    {
        if (LogPeaks && joints.Count > 0) Debug.Log($"[ChassisBreakage] PEAKS {name} (W {Weight:0} N, r {WheelRadius:0.000} m): {PeakReport()}");
        foreach (var d in debris) if (d != null) Destroy(d);
        debris.Clear();
    }

    static bool HasArg(string n) => Array.IndexOf(Environment.GetCommandLineArgs(), n) >= 0;
    static float ArgFloat(string n, float def)
    {
        var a = Environment.GetCommandLineArgs();
        int i = Array.IndexOf(a, n);
        return i >= 0 && i + 1 < a.Length && float.TryParse(a[i + 1], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float v) ? v : def;
    }
}
