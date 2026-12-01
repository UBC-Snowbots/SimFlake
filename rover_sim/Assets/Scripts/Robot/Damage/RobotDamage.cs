using System.Collections.Generic;
using System.Linq;
using UnityEngine;

/// <summary>
/// Makes a robot shootable: puts a <see cref="Damageable"/> on each part that matters and ties it to what that part
/// does. Added at runtime (<see cref="EnsureAll"/>, called by the shotgun), so prefabs and scenes carry nothing.
///   Rover (on the <see cref="MotorController"/> object): electronics bay (the chassis body: destroyed = power lost,
///   every motor coasts, every sensor and the odometry go silent, the arm goes limp), each drive motor (in its wheel:
///   destroyed = the wheel coasts), each camera / IMU / GPS / lidar (destroyed = its scripts are disabled, so the topic
///   stops: "offline").
///   Structure (<see cref="ChassisBreakage"/>): each wheel's mount on its motor shaft, bogie, rocker and the camera mast.
///   Hits weaken it (its breakage strengths drop), at zero health it comes off. Wheels go first, rockers last.
///   Arm (on the <see cref="ArmBreakage"/> object): each link. Hits weaken the link (its breakage strengths drop, see
///   <c>ArmBreakage.Link.integrity</c>), below half health the stepper driving its joint dies (limp), at zero the link
///   comes off. The arm camera is a camera part.
/// <see cref="RepairAll"/> undoes all of it (the arm via <see cref="ArmBreakage.Repair"/>, a fresh copy).
/// </summary>
public class RobotDamage : MonoBehaviour
{
    // Health points. A pellet does up to ShotgunItem.pelletDamage (25) at close range; a 12-gauge 00 buck shell has 9.
    /// <summary>What a shot drive motor does (power loss leaves every motor <see cref="DriveWheel.Failure.Open"/>).</summary>
    public static DriveWheel.Failure ShotMotorFailure = DriveWheel.Failure.Seized;
    public static float CameraHealth = 40, ImuHealth = 40, GpsHealth = 50, LidarHealth = 70, MotorHealth = 110, ElectronicsHealth = 800;

    public readonly List<Damageable> parts = new List<Damageable>();
    public Damageable Electronics { get; private set; }
    public bool PowerLost => Electronics != null && Electronics.Destroyed || (parentRobot != null && parentRobot.PowerLost);
    public bool IsArm => arm != null;
    public string RobotName => IsArm ? "ARM" : name.ToUpperInvariant();

    class SensorEntry { public Damageable part; public Behaviour[] scripts; }
    class WheelEntry { public Damageable part; public DriveWheel wheel; }
    class LinkEntry { public Damageable part; public ArmBreakage.Link link; public int axis; }
    readonly List<SensorEntry> sensors = new List<SensorEntry>();
    readonly List<WheelEntry> wheels = new List<WheelEntry>();
    readonly List<LinkEntry> links = new List<LinkEntry>();
    MotorController motorController;
    ArmBreakage arm;
    ArmController armController;
    RobotDamage parentRobot;

    /// <summary>Set up every rover and arm in the loaded scenes that has no damage model yet (cheap when all have one).</summary>
    public static void EnsureAll()
    {
        foreach (var mc in FindObjectsOfType<MotorController>())
            if (!mc.TryGetComponent(out RobotDamage _))
            {
                var rd = mc.gameObject.AddComponent<RobotDamage>();
                rd.SetUpRover(mc);
                Debug.Log($"[Damage] {mc.name}: {rd.parts.Count} parts ({string.Join(", ", rd.parts.Select(p => p.label))})");
            }
        foreach (var ab in FindObjectsOfType<ArmBreakage>())
            if (!ab.TryGetComponent(out RobotDamage _))
            {
                var rd = ab.gameObject.AddComponent<RobotDamage>();
                rd.SetUpArm(ab);
                Debug.Log($"[Damage] arm {ab.name}{(rd.parentRobot != null ? " on " + rd.parentRobot.name : "")}: {rd.parts.Count} parts");
            }
    }

    static readonly System.Type[] SensorTypes =
        { typeof(RGBCameraCapture), typeof(CompressedCameraCapture), typeof(DepthCameraCapture), typeof(ImuSensor), typeof(HorizontalLidarScanner), typeof(LocationStuff) };

    void SetUpRover(MotorController mc)
    {
        motorController = mc;
        var root = GetComponentsInChildren<ArticulationBody>().FirstOrDefault(b => b.isRoot && b.GetComponentInParent<ArmBreakage>() == null);
        if (root != null)
        {
            Electronics = Add(root.gameObject, Damageable.Kind.Electronics, "ELECTRONICS", ElectronicsHealth, default);
            Electronics.onlyBody = root;
            Electronics.Broken = Electronics.Repaired = Apply;
        }
        foreach (var w in GetComponentsInChildren<DriveWheel>())
        {
            var p = Add(w.gameObject, Damageable.Kind.DriveMotor, "MOTOR " + Pretty(w.name), MotorHealth, default);
            p.Broken = p.Repaired = Apply;
            wheels.Add(new WheelEntry { wheel = w, part = p });
        }
        AddSensors(arms: false);
        var cb = GetComponent<ChassisBreakage>();
        if (cb != null)
            foreach (var j in cb.joints)
            {
                if (j.body == null) continue;
                var joint = j;
                var p = Add(j.body.gameObject, Damageable.Kind.Structure, j.label, ChassisBreakage.Strengths(j.part).health, default);
                p.onlyBody = j.body;
                p.Damaged = h => joint.integrity = Mathf.Lerp(0.25f, 1f, p.Fraction);
                p.Broken = () => { joint.integrity = 0; cb.Break(joint, Damageable.Cause); };
            }
        Apply();
    }

    void SetUpArm(ArmBreakage ab)
    {
        arm = ab;
        armController = GetComponent<ArmController>();
        parentRobot = transform.parent != null ? transform.parent.GetComponentInParent<RobotDamage>() : null;
        foreach (var l in ab.links)
        {
            if (l.body == null) continue;
            var link = l;
            var p = Add(l.body.gameObject, Damageable.Kind.ArmLink, "ARM " + ArmBreakage.NiceName(l.name).ToUpperInvariant(), 60 + l.maxMoment * 0.6f, default);
            p.onlyBody = l.body;
            var e = new LinkEntry { part = p, link = l, axis = armController != null ? armController.AxisOf(l.body) : -1 };
            p.Damaged = h => { link.integrity = Mathf.Lerp(0.25f, 1f, p.Fraction); Apply(); };
            p.Broken = () => { link.integrity = 0; if (!link.broken && !link.fixedToWorld) ab.Break(link); Apply(); };
            p.Repaired = Apply;
            links.Add(e);
        }
        AddSensors(arms: true);
        Apply();
    }

    void AddSensors(bool arms)
    {
        var seen = new HashSet<GameObject>();
        foreach (var type in SensorTypes)
            foreach (Behaviour b in GetComponentsInChildren(type, true))
            {
                if ((b.GetComponentInParent<ArmBreakage>() != null) != arms || !seen.Add(b.gameObject)) continue;
                var go = b.gameObject;
                var scripts = SensorTypes.SelectMany(t => go.GetComponents(t)).OfType<Behaviour>().Where(s => s.enabled).ToArray();
                Damageable.Kind kind; string label; float hp; Vector3 size;
                if (b is ImuSensor) { kind = Damageable.Kind.Imu; label = "IMU"; hp = ImuHealth; size = new Vector3(0.04f, 0.02f, 0.04f); }
                else if (b is LocationStuff) { kind = Damageable.Kind.Gps; label = "GPS"; hp = GpsHealth; size = new Vector3(0.07f, 0.03f, 0.07f); }
                else if (b is HorizontalLidarScanner) { kind = Damageable.Kind.Lidar; label = "LIDAR"; hp = LidarHealth; size = new Vector3(0.09f, 0.07f, 0.09f); }
                else { kind = Damageable.Kind.Camera; label = "CAMERA " + CameraName(go); hp = CameraHealth; size = new Vector3(0.08f, 0.05f, 0.06f); }
                // Own colliders (SensorBlocks, chassis_2024's camera) are hit directly; otherwise a box round its meshes, or
                // a box of the usual size. A sensor sharing an object with another part (the IMU on chassis_link) gets a child.
                var host = go.TryGetComponent(out Damageable _) ? new GameObject(go.name + " (damage)").transform : go.transform;
                if (host != go.transform) { host.SetParent(go.transform, false); }
                // A box of at least the usual size even round its own colliders: chassis_2024's camera collider is 3 x 3 x 4 cm.
                // (a shared object's meshes are the other part's: chassis_link's are the whole body)
                var part = Add(host.gameObject, kind, label, hp, host != go.transform ? new Bounds(Vector3.zero, size) : LocalBox(go.transform, host, size * 0.75f));
                sensors.Add(new SensorEntry { part = part, scripts = scripts });
                part.Broken = part.Repaired = Apply;
            }
    }

    static string CameraName(GameObject go)
    {
        var cap = go.GetComponent<RGBCameraCapture>();
        string t = cap != null ? cap.imageTopic : go.name;
        var bits = t.Trim('/').Split('/');
        return (bits.Length > 1 ? bits[bits.Length - 2] : bits[0]).ToUpperInvariant().Replace('_', ' ');
    }

    static string Pretty(string n) => n.Replace("_wheel_link", "").Replace("_Link", "").Replace("_link", "").Replace('_', ' ').ToUpperInvariant();

    // Box round the part's own meshes and colliders (in host space), at least 'fallback' big, ignoring anything big (a mesh
    // that is really the chassis).
    static Bounds LocalBox(Transform part, Transform host, Vector3 fallback)
    {
        bool any = false; var b = new Bounds();
        var worldBoxes = part.GetComponentsInChildren<Renderer>().Where(r => r is MeshRenderer && r.GetComponent<TMPro.TMP_Text>() == null).Select(r => r.bounds)   // not SensorBlock labels
            .Concat(part.GetComponents<Collider>().Select(c => c.bounds));
        foreach (var wb in worldBoxes)
        {
            if (wb.size.magnitude > 0.6f) continue;
            for (int i = 0; i < 8; i++)
            {
                Vector3 c = wb.center + Vector3.Scale(wb.extents, new Vector3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2f - 1));
                Vector3 l = host.InverseTransformPoint(c);
                if (!any) { b = new Bounds(l, Vector3.zero); any = true; } else b.Encapsulate(l);
            }
        }
        if (!any) return new Bounds(Vector3.zero, fallback);
        b.size = Vector3.Max(b.size, fallback);
        return b;
    }

    Damageable Add(GameObject go, Damageable.Kind kind, string label, float hp, Bounds box)
    {
        var d = go.AddComponent<Damageable>();
        d.kind = kind; d.label = label; d.maxHealth = d.health = hp; d.box = box; d.Owner = this;
        parts.Add(d);
        return d;
    }

    /// <summary>Make every script, motor and arm axis match the parts' state (power, destroyed or not).</summary>
    public void Apply()
    {
        bool power = !PowerLost;
        foreach (var s in sensors)
            foreach (var b in s.scripts) if (b != null) b.enabled = power && !s.part.Destroyed && ChassisBreakage.OnRover(b, transform);   // not on a part that came off
        foreach (var w in wheels)
        {
            if (w.wheel == null) continue;
            w.wheel.failed = !power || w.part.Destroyed;
            w.wheel.failure = w.part.Destroyed ? ShotMotorFailure : DriveWheel.Failure.Open;   // unpowered = open terminals
        }
        if (motorController != null) motorController.enabled = power;
        if (armController != null)
            for (int i = 0; i < ArmController.NUM_CMD; i++)
                armController.SetMotorDead(i, !power || links.Any(l => l.axis == i && l.part != null && (l.part.Destroyed || l.part.Fraction < 0.5f)));
        if (!IsArm)
            foreach (var child in GetComponentsInChildren<RobotDamage>()) if (child != this) child.Apply();
    }

    /// <summary>Everything back to working order. Returns the arm's new damage model when the arm had to be replaced.</summary>
    public void RepairAll()
    {
        GetComponent<ChassisBreakage>()?.Repair();   // broken-off wheels, bogies, rockers, mast back on first
        foreach (var p in parts) if (p != null) p.Repair();
        foreach (var l in links) l.link.integrity = 1f;
        foreach (var child in GetComponentsInChildren<RobotDamage>()) if (child != this) child.RepairAll();
        if (arm != null && arm.AnyBroken) { arm.Repair(); return; }   // a fresh arm (gets its own damage model on the next shot)
        Apply();
    }

    public int DestroyedCount => parts.Count(p => p != null && p.Destroyed);
    public IEnumerable<Damageable> DestroyedParts => parts.Where(p => p != null && p.Destroyed);
}
