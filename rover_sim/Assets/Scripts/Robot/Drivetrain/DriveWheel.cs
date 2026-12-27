using System;
using UnityEngine;

/// <summary>
/// One driven wheel: motor + gearhead + speed controller, plus what the wheel feels from the ground.
/// Sits on the wheel's ArticulationBody. <see cref="MotorController"/> sets <see cref="TargetSpeed"/>.
///
/// How the torque is applied: the joint keeps a PhysX velocity drive (implicit, so it is stable at any gain) but every
/// physics step its force limit is set to the torque the motor can actually deliver right now:
///   - voltage limit: DC motor curve, stall torque at 0 rpm falling to 0 at no-load speed (back-EMF). So the wheel
///     can't exceed the no-load speed, and it has less torque the faster it spins;
///   - current limit of the controller (derated when the winding gets hot);
///   - gearhead efficiency and torque rating.
/// The speed setpoint ramps at the controller's acceleration limit. The speed loop is P (optionally PI): the drive's
/// damping is the P gain; an integral term would shift the drive's target velocity (torque = Kp (target + I/Kp - speed)). The drive type must be Force: Unity's "Velocity"/"Target" drive types
/// compute their own (near-infinite) gains and ignore damping, which made the wheels bang between ±max torque.
///
/// Ground side, every step (from the wheel's collisions):
///   - normal load, contact point/normal, ground collider and its <see cref="GroundSpec"/>;
///   - longitudinal slip ratio and slip angle;
///   - rolling resistance: a torque against the wheel's rotation = coefficient x load x radius.
/// On colliders (rocks, ramps, plain terrains) friction is PhysX Coulomb friction from the PhysicMaterials.
///
/// On soil (a terrain with a <see cref="SoilTerrain"/>, in a scene with a <see cref="SoilWorld"/>) the wheel ignores
/// the terrain's collider and <see cref="WheelSoilModel"/> computes the contact instead: tyre squash, sinkage, traction
/// from the tread, ruts. Its result is in <see cref="Soil"/>; <see cref="Contact"/> is filled either way.
/// </summary>
[RequireComponent(typeof(ArticulationBody))]
public class DriveWheel : MonoBehaviour
{
    public DriveMotorSpec motor;
    public WheelSpec wheel;
    [Tooltip("°C")]
    public float ambientTemperature = 25f;
    public bool thermalModel = true;
    public bool rollingResistance = true;
    [Tooltip("Balance the wheel like a real one: centre of mass on the axle and the inertia's symmetry axis along the axle. " +
             "Imported URDF inertials can be off/tilted, which makes the wheel wobble: it shakes the rover and hops at speed.")]
    public bool balanceWheel = true;
    [Tooltip("At start the motors stay off (wheels roll freely) and, on soil, the tyres have almost no grip, until all the " +
             "rover's wheels carry load (at most this many seconds), so the suspension can settle. Otherwise a rover spawned " +
             "with wheels in the air (chassis_2024's prefab pose) stays like that on high-grip ground: the speed controller " +
             "and sideways friction lock a rocker-bogie solid. On a slope the rover slides a little during this time.")]
    public float startupCoast = 1.5f;
    [Header("Tyre position (baked from the mesh with the tread)")]
    [Tooltip("m along the axle from the joint to the middle of the tread")]
    public float tyreOffset;
    [Tooltip("This wheel's mesh is the mirror image of the one the tread was baked from")]
    public bool treadMirror;

    /// <summary>Speed target from the drive controller, rad/s in joint space.</summary>
    [NonSerialized] public float TargetSpeed;
    /// <summary>Motor or controller dead (shot, power lost: <see cref="Damageable"/>). What the wheel then does is
    /// <see cref="failure"/>: the motor is still geared to the wheel, so the wheel has to backdrive it.</summary>
    [NonSerialized] public bool failed;
    public enum Failure
    {
        /// <summary>Terminals open (controller unpowered): the wheel backdrives the gearhead and rotor against their
        /// friction only (no-load current x kt at the motor, through the gearhead backwards). Nearly free-rolling.</summary>
        Open,
        /// <summary>Windings / driver shorted (a pellet through them, MOSFETs failed short): the motor is a generator into
        /// its own resistance, a viscous brake n² kt² / R at the wheel (+ friction). At speed it is stronger than the grip.</summary>
        Shorted,
        /// <summary>Gearhead jammed (debris, bent shaft): the wheel is locked up to the gearhead's breaking torque.</summary>
        Seized,
    }
    [NonSerialized] public Failure failure = Failure.Seized;

    /// <summary>Backdrive friction at the wheel (N·m): the motor's no-load friction torque, through the gearhead the wrong
    /// way (efficiency divides instead of multiplies).</summary>
    public float BackdriveFrictionTorque => motor == null ? 0 : motor.torqueConstant * motor.noLoadCurrent * motor.gearRatio / Mathf.Max(motor.gearEfficiency, 0.1f);
    /// <summary>Shorted-winding brake at the wheel, N·m per rad/s: torque at the motor kt·I with I = kt·ω_m / R, ω_m = n ω.</summary>
    public float ShortCircuitDamping => motor == null ? 0 :
        motor.gearRatio * motor.gearRatio * motor.torqueConstant * motor.torqueConstant / Mathf.Max(motor.terminalResistance, 1e-3f) / Mathf.Max(motor.gearEfficiency, 0.1f);
    /// <summary>Torque at which a jammed / braking gearhead breaks (N·m): a few times its rated continuous torque.</summary>
    float GearheadBreakTorque => motor == null ? 50f : motor.gearheadMaxTorque * 3f;

    // ---- state (read-only, for the HUD / odometry / ROS) ----
    public float SetpointSpeed { get; private set; }     // rad/s, after the acceleration ramp
    public float Speed { get; private set; }             // rad/s, measured joint speed
    public float OutputTorque { get; private set; }      // N·m at the wheel (joint space sign), applied last step
    public float TorqueAvailable { get; private set; }   // N·m the motor could give this step
    public float MotorCurrent { get; private set; }      // A
    public float MotorVoltage { get; private set; }      // V
    public float WindingTemperature { get; private set; } = 25f;
    public float CurrentLimitNow { get; private set; }   // A, after thermal derating
    public bool Saturated { get; private set; }          // torque-limited this step
    public float Radius { get; private set; }            // m
    public float RollingResistanceTorque { get; private set; }
    public WheelContact Contact;
    /// <summary>Last result of the wheel-soil model (handled = false when this wheel is not on soil).</summary>
    public WheelSoilModel.Result Soil;
    public WheelSoilModel SoilModel => soilModel;

    /// <summary>After each physics-step update of a wheel (contact data is fresh). For ruts, logging, wheel-soil models.</summary>
    public static event Action<DriveWheel> Stepped;

    public ArticulationBody Body => body;
    public Vector3 AxisWorld => transform.rotation * axisLocal;
    public Vector3 HubWorld => transform.TransformPoint(body.anchorPosition);

    ArticulationBody body, parentBody;
    Transform robotRoot;
    Vector3 axisLocal, e1Local, e2Local;
    WheelSoilModel soilModel;
    SoilWorld soilWorld;
    int soilVersion = -1;
    Collider[] myColliders;
    float kinStamp = -1, soilStamp = -1, startTime = -1;
    bool settled;
    public static bool DebugSettle;
    DriveWheel[] siblings;

    bool AllGrounded()
    {
        if (siblings == null) siblings = transform.root.GetComponentsInChildren<DriveWheel>();
        foreach (var w in siblings) if (w != null && !(w.Contact.grounded && w.Contact.normalForce > 1f)) return false;
        return true;
    }
    bool soilBegun, connected;
    readonly Collider[] rockBuf = new Collider[16];
    WheelContact physxContact;
    readonly System.Collections.Generic.List<Collider> ignoredTerrains = new System.Collections.Generic.List<Collider>();
    float integral;   // N·m, PI integral term
    Vector3 lastHub; float lastHubTime = -1; Vector3 hubVelocity;
    float housingTemperature;
    bool warnedNoMotor;

    // contact accumulation (filled by the collision callbacks after each step)
    float contactStamp = -1;
    Vector3 cPointSum, cNormalSum;
    float cImpulse;
    int cCount;
    Collider cGround;
    Rigidbody cGroundRb;
    ArticulationBody cGroundAb;

    void Awake()
    {
        body = GetComponent<ArticulationBody>();
        parentBody = transform.parent != null ? transform.parent.GetComponentInParent<ArticulationBody>() : null;
        robotRoot = transform;
        for (var b = parentBody; b != null; b = b.transform.parent != null ? b.transform.parent.GetComponentInParent<ArticulationBody>() : null)
            robotRoot = b.transform;   // the articulation root (moving body): its forward is the rover's forward
        axisLocal = (body.anchorRotation * Vector3.right).normalized;
        WheelSoilModel.Frame(axisLocal, out e1Local, out e2Local);
        WindingTemperature = housingTemperature = ambientTemperature;
        // Own layer: stones stamped into the soil grid (StoneField, layer SoilStone) are felt through the soil model, so
        // the wheel's PhysX collider must not hit them a second time. A wheel has a few simple colliders: cheap to move.
        int wl = WheelLayer, sl = StoneLayer;
        if (wl >= 0 && sl >= 0 && !Physics.GetIgnoreLayerCollision(wl, sl)) Physics.IgnoreLayerCollision(wl, sl, true);
        if (wl >= 0) foreach (var c in GetComponentsInChildren<Collider>(true)) c.gameObject.layer = wl;
    }

    /// <summary>Layer of the wheels' colliders ("RoverWheel"), and of rocks the tyre model meets on soil ("SoilStone": stones stamped
    /// into the soil grid, and taller stones and boulders it meets by rays): they don't collide in PhysX.</summary>
    public static int WheelLayer => LayerMask.NameToLayer("RoverWheel");
    public static int StoneLayer => LayerMask.NameToLayer("SoilStone");

    void Start()
    {
        Radius = wheel != null && wheel.radius > 0 ? wheel.radius : MeasureRadius();
        body.jointFriction = 0;          // losses are modelled explicitly
        body.angularDamping = 0f;        // no made-up velocity damping (Unity's default 0.05 also damps the rover's yaw)
        body.linearDamping = 0f;
        if (balanceWheel) Balance();
        if (motor != null)
        {
            body.maxAngularVelocity = Mathf.Max(body.maxAngularVelocity, motor.NoLoadWheelSpeed * 2f + 10f);
            AddReflectedInertia(motor.ReflectedInertia);
        }
    }

    void Balance()
    {
        Vector3 com = body.centerOfMass, pivot = body.anchorPosition;
        Vector3 off = Vector3.ProjectOnPlane(com - pivot, axisLocal);
        if (off.magnitude > 1e-4f)
        {
            body.centerOfMass = com - off;
            if (off.magnitude > 0.002f)
                Debug.Log($"[DriveWheel] {name}: centre of mass was {off.magnitude * 1000:F0} mm off the axle; moved onto it");
        }
        // Principal axis closest to the axle = the wheel's spin axis. Rebuild the tensor symmetric about the axle.
        Vector3 t = body.inertiaTensor;
        Quaternion r = body.inertiaTensorRotation;
        int k = 0; float best = -1;
        for (int i = 0; i < 3; i++)
        {
            float d = Mathf.Abs(Vector3.Dot(r * (i == 0 ? Vector3.right : i == 1 ? Vector3.up : Vector3.forward), axisLocal));
            if (d > best) { best = d; k = i; }
        }
        float tilt = Mathf.Acos(Mathf.Clamp01(best)) * Mathf.Rad2Deg;
        float axial = t[k], radial = 0.5f * (t[(k + 1) % 3] + t[(k + 2) % 3]);
        if (tilt > 0.5f || Mathf.Abs(t[(k + 1) % 3] - t[(k + 2) % 3]) > 0.02f * radial)
            Debug.Log($"[DriveWheel] {name}: inertia axis was {tilt:F1} deg off the axle; aligned it");
        Vector3 perp = Vector3.Cross(axisLocal, Mathf.Abs(axisLocal.y) < 0.9f ? Vector3.up : Vector3.right).normalized;
        body.inertiaTensorRotation = Quaternion.LookRotation(axisLocal, perp);   // local z = axle
        body.inertiaTensor = new Vector3(radial, radial, axial);
    }

    float MeasureRadius()
    {
        Vector3 hub = HubWorld, axis = AxisWorld;
        float r = 0;
        foreach (var c in GetComponentsInChildren<Collider>())
        {
            if (c is MeshCollider mc && mc.sharedMesh != null)
            {
                foreach (var v in mc.sharedMesh.vertices)
                    r = Mathf.Max(r, Vector3.ProjectOnPlane(mc.transform.TransformPoint(v) - hub, axis).magnitude);
            }
            else if (c is SphereCollider sc) r = Mathf.Max(r, sc.radius * sc.transform.lossyScale.x);
        }
        if (r <= 0) foreach (var c in GetComponentsInChildren<Collider>()) r = Mathf.Max(r, c.bounds.extents.y);
        return r > 0 ? r : 0.1f;
    }

    // Motor rotor + gears spin N times faster than the wheel: they add J x N² to the wheel's inertia about its axle.
    void AddReflectedInertia(float j)
    {
        if (j <= 0) return;
        Vector3 t = body.inertiaTensor;
        Quaternion r = body.inertiaTensorRotation;
        for (int k = 0; k < 3; k++)
        {
            Vector3 e = r * (k == 0 ? Vector3.right : k == 1 ? Vector3.up : Vector3.forward);
            if (Mathf.Abs(Vector3.Dot(e, axisLocal)) > 0.98f)
            {
                t[k] += j;
                body.inertiaTensor = t;
                return;
            }
        }
        Debug.LogWarning($"[DriveWheel] {name}: no principal inertia axis along the axle; motor inertia not added");
    }

    void FixedUpdate()
    {
        if (body.jointVelocity.dofCount == 0) return;
        float dt = Time.fixedDeltaTime;
        Kinematics();
        UpdateContact(dt);
        // Soil: normally SoilWorld has already stepped all wheels together this step (in parallel); if not, do it here.
        if (soilStamp != Time.fixedTime)
        {
            if (SoilBegin()) SoilCompute(dt);
            SoilEnd();
        }
        physxContact = Contact;
        if (Soil.grounded)
        {
            if (Contact.grounded) Contact.normalForce += Soil.load;     // on PhysX ground and against a step or rock at once
            else
            {
                var k = new WheelContact { grounded = true, point = Soil.point, normal = Soil.normal, normalForce = Soil.load, groundSpec = Soil.ground };
                FillSlip(ref k, Vector3.zero);
                Contact = k;
            }
        }

        if (startTime < 0) startTime = Time.fixedTime;
        if (!settled && (Time.fixedTime - startTime >= startupCoast || (Time.fixedTime - startTime > 0.15f && AllGrounded())))
        {
            settled = true;
            if (DebugSettle) Debug.Log($"[DriveWheel] {name}: motors on after {Time.fixedTime - startTime:F2} s (coast {startupCoast}, siblings {siblings?.Length}, loads {(siblings != null ? string.Join(" ", System.Array.ConvertAll(siblings, w => w.Contact.normalForce.ToString("F0"))) : "-")})");
        }
        if (!settled)
        {
            SetpointSpeed = Speed; integral = 0; TorqueAvailable = 0; Saturated = false;
            SetDrive(0, 0, 0);
            ApplyGroundForces(dt);
            Stepped?.Invoke(this);
            return;
        }

        if (failed)
        {
            // The dead motor is still geared to the wheel: the joint drive (target speed 0) is the reaction of whatever is
            // left in it. Implicit in PhysX, so a stiff brake / lock stays stable.
            SetpointSpeed = Speed; integral = 0; TorqueAvailable = 0; Saturated = false;
            float fric = BackdriveFrictionTorque;
            switch (failure)
            {
                case Failure.Open:
                    // Coulomb friction: a stiff drive towards 0 that can give at most the friction torque
                    SetDrive(0, Mathf.Max(fric / 0.05f, 1f), fric);
                    MotorCurrent = 0;
                    break;
                case Failure.Shorted:
                    // viscous brake + friction (the friction as extra damping near standstill), capped at the gearhead's strength
                    SetDrive(0, ShortCircuitDamping + fric / Mathf.Max(Mathf.Abs(Speed), 0.5f), GearheadBreakTorque);
                    MotorCurrent = motor != null ? Mathf.Abs(motor.torqueConstant * Speed * motor.gearRatio / Mathf.Max(motor.terminalResistance, 1e-3f)) : 0;
                    break;
                default:
                    SetDrive(0, 1e4f, GearheadBreakTorque);
                    MotorCurrent = 0;
                    break;
            }
            ApplyGroundForces(dt);
            Stepped?.Invoke(this);
            return;
        }

        if (motor == null)
        {
            if (!warnedNoMotor) { warnedNoMotor = true; Debug.LogWarning($"[DriveWheel] {name}: no DriveMotorSpec, wheel is unpowered"); }
            SetDrive(0, 0, 0);
            return;
        }

        UpdateElectrical(dt);

        // The spec can change at runtime (SimMenu ADVANCED): keep PhysX's spin cap above the motor's no-load speed.
        float spinCap = motor.NoLoadWheelSpeed * 2f + 10f;
        if (body.maxAngularVelocity < spinCap) body.maxAngularVelocity = spinCap;

        // Controller: ramp the setpoint, never beyond what the motor can reach.
        float maxStep = motor.maxWheelAcceleration * dt;
        float target = Mathf.Clamp(TargetSpeed, -motor.NoLoadWheelSpeed, motor.NoLoadWheelSpeed);
        SetpointSpeed += Mathf.Clamp(target - SetpointSpeed, -maxStep, maxStep);

        // Torque the motor can deliver in the direction the controller needs.
        float err = SetpointSpeed - Speed;
        float dir = Mathf.Abs(err) > 1e-4f ? Mathf.Sign(err) : (SetpointSpeed != 0 ? Mathf.Sign(SetpointSpeed) : 1f);
        float n = motor.gearRatio;
        float wm = Speed * n;
        float voltLimited = motor.StallMotorTorque * (1f - dir * wm / motor.NoLoadMotorSpeedRad);
        float currentLimited = motor.torqueConstant * CurrentLimitNow;
        float tm = Mathf.Max(0, Mathf.Min(voltLimited, currentLimited));
        bool driving = dir * Speed >= 0;   // torque along the motion: the motor drives the gears; else the load does
        float tOut = driving ? tm * n * motor.gearEfficiency : tm * n / motor.gearEfficiency;
        tOut = Mathf.Min(tOut, motor.gearheadMaxTorque);
        TorqueAvailable = tOut;
        float kp = Mathf.Max(motor.speedLoopGain, 1e-3f);
        if (motor.speedLoopIntegralTime > 0)
        {
            integral += kp / motor.speedLoopIntegralTime * err * dt;
            integral = Mathf.Clamp(integral, -tOut, tOut);                       // anti-windup
        }
        else integral = 0;
        Saturated = Mathf.Abs(kp * err + integral) > tOut * 0.98f;

        SetDrive(SetpointSpeed + integral / kp, kp, tOut);
        ApplyGroundForces(dt);
        Stepped?.Invoke(this);
    }

    // Joint speed and hub velocity, once per physics step (whoever asks first).
    void Kinematics()
    {
        if (kinStamp == Time.fixedTime) return;
        kinStamp = Time.fixedTime;
        Speed = body.jointVelocity[0];
        if (body.driveForce.dofCount > 0) OutputTorque = body.driveForce[0];
        // Hub velocity from positions: ArticulationBody linear velocities read several % high with the TGS solver
        // (measured: 1.05 m/s reported at 0.99 m/s true). Angular velocities are fine.
        Vector3 hub = HubWorld;
        hubVelocity = lastHubTime >= 0 && Time.fixedTime > lastHubTime ? (hub - lastHub) / (Time.fixedTime - lastHubTime) : Vector3.zero;
        // a jump (teleport, respawn) is not a velocity
        if ((hub - lastHub).sqrMagnitude > 0.25f) { hubVelocity = Vector3.zero; soilModel?.Reset(); }
        lastHub = hub; lastHubTime = Time.fixedTime;
    }

    void SetDrive(float targetRad, float gainPerRad, float limit)
    {
        var d = body.xDrive;
        d.driveType = ArticulationDriveType.Force;
        d.stiffness = 0;
        d.damping = gainPerRad;                  // N·m per rad/s (measured: Unity passes damping to PhysX as is,
                                                 // only the target velocity is in deg/s)
        d.forceLimit = limit;
        d.targetVelocity = targetRad * Mathf.Rad2Deg;
        body.xDrive = d;
    }

    // Current, voltage and winding temperature from last step's torque.
    void UpdateElectrical(float dt)
    {
        float n = motor.gearRatio;
        bool driving = OutputTorque * Speed >= 0;
        float tMotor = Mathf.Abs(OutputTorque) / n * (driving ? 1f / motor.gearEfficiency : motor.gearEfficiency);
        MotorCurrent = tMotor / motor.torqueConstant + (Mathf.Abs(Speed) > 1e-3f ? motor.noLoadCurrent : 0);
        float backEmf = motor.torqueConstant * Speed * n;
        MotorVoltage = Mathf.Clamp(Mathf.Sign(OutputTorque) * MotorCurrent * motor.terminalResistance + backEmf, -motor.supplyVoltage, motor.supplyVoltage);

        CurrentLimitNow = motor.currentLimit;
        if (!thermalModel || motor.thermalResistanceWinding <= 0 || motor.windingTimeConstant <= 0) return;
        // Two-node model: winding -> housing -> ambient. Copper resistance rises ~0.39 %/K.
        float rw = motor.thermalResistanceWinding, rh = motor.thermalResistanceHousing;
        float cw = motor.windingTimeConstant / rw, ch = motor.motorTimeConstant / Mathf.Max(rh, 1e-3f);
        float loss = MotorCurrent * MotorCurrent * motor.terminalResistance * (1f + 0.0039f * (WindingTemperature - 25f));
        float qwh = (WindingTemperature - housingTemperature) / rw;
        float qha = (housingTemperature - ambientTemperature) / Mathf.Max(rh, 1e-3f);
        WindingTemperature += (loss - qwh) / cw * dt;
        housingTemperature += (qwh - qha) / ch * dt;
        // Controllers protect the motor: derate to the continuous current over the last 20 K.
        float hot = Mathf.InverseLerp(motor.maxWindingTemperature - 20f, motor.maxWindingTemperature, WindingTemperature);
        CurrentLimitNow = Mathf.Lerp(motor.currentLimit, Mathf.Min(motor.nominalCurrent, motor.currentLimit), hot);
    }

    /// <summary>The PhysX ground contact alone (without the tyre model's), from the last step's collisions.</summary>
    public WheelContact PhysxContact => physxContact;

    /// <summary>Friction force (N) the PhysX ground contact puts on the tyre, estimated by Coulomb's law from the contact's slip
    /// velocity and the two materials' dynamic friction (PhysX reports only the normal impulse of a contact).</summary>
    public Vector3 PhysxFrictionEstimate()
    {
        var k = physxContact;
        if (!k.grounded || k.normalForce <= 0) return Vector3.zero;
        Vector3 side = Vector3.Cross(k.normal, k.forward);
        Vector3 slip = k.forward * (k.longitudinalVelocity - k.surfaceSpeed) + side * k.lateralVelocity;
        if (myColliders == null) myColliders = GetComponentsInChildren<Collider>();
        PhysicMaterial mine = null;
        foreach (var c in myColliders) if (c != null && c.sharedMaterial != null) { mine = c.sharedMaterial; break; }
        float mu = CombinedFriction(mine, k.ground != null ? k.ground.sharedMaterial : null);
        return -mu * k.normalForce * slip / Mathf.Max(slip.magnitude, 0.03f);   // full sliding friction above 3 cm/s of slip
    }

    static float CombinedFriction(PhysicMaterial a, PhysicMaterial b)
    {
        float fa = a != null ? a.dynamicFriction : 0.6f, fb = b != null ? b.dynamicFriction : 0.6f;
        var ca = a != null ? a.frictionCombine : PhysicMaterialCombine.Average;
        var cb = b != null ? b.frictionCombine : PhysicMaterialCombine.Average;
        // PhysX: the higher mode wins, Maximum > Multiply > Minimum > Average (Unity's enum values are in another order)
        int Rank(PhysicMaterialCombine m) => m == PhysicMaterialCombine.Maximum ? 3 : m == PhysicMaterialCombine.Multiply ? 2 : m == PhysicMaterialCombine.Minimum ? 1 : 0;
        var mode = Rank(ca) >= Rank(cb) ? ca : cb;
        return mode switch
        {
            PhysicMaterialCombine.Maximum => Mathf.Max(fa, fb),
            PhysicMaterialCombine.Multiply => fa * fb,
            PhysicMaterialCombine.Minimum => Mathf.Min(fa, fb),
            _ => 0.5f * (fa + fb),
        };
    }

    // ---------------- coming off (ChassisBreakage) ----------------

    /// <summary>The wheel (or the bogie / rocker it is on) came off the rover (<see cref="ChassisBreakage"/>).</summary>
    public bool Detached { get; private set; }

    /// <summary>Came off: no motor drive, no tyre model, no sound; its colliders meet the ground, stones and props in PhysX
    /// like any loose object (the rover's wheels otherwise ignore soil terrains, stones and ray-met colliders).</summary>
    public void Detach()
    {
        if (Detached) return;
        Detached = true;
        if (myColliders == null) myColliders = GetComponentsInChildren<Collider>();
        foreach (var t in ignoredTerrains) if (t != null) foreach (var c in myColliders) if (c != null) Physics.IgnoreCollision(c, t, false);
        ignoredTerrains.Clear();
        foreach (var kv in rayKind) if (kv.Value && kv.Key != null) foreach (var c in myColliders) if (c != null) Physics.IgnoreCollision(c, kv.Key, false);
        rayKind.Clear();
        foreach (var c in myColliders) if (c != null) c.gameObject.layer = 0;
        var d = body.xDrive; d.stiffness = 0; d.damping = 0; d.forceLimit = 0; d.targetVelocity = 0; body.xDrive = d;
        body.jointFriction = 0.05f;
        Soil = default; Contact = default; physxContact = default;
        connected = false;
        foreach (var s in GetComponentsInChildren<SoundEmitter>(true)) s.gameObject.SetActive(false);
        foreach (var s in GetComponentsInChildren<SoundSource>(true)) s.gameObject.SetActive(false);
        enabled = false;
    }

    /// <summary>Back on the rover (repair): own layer, tyre model and sound again.</summary>
    public void Reattach()
    {
        if (!Detached) return;
        Detached = false;
        int wl = WheelLayer;
        if (myColliders == null) myColliders = GetComponentsInChildren<Collider>();
        if (wl >= 0) foreach (var c in myColliders) if (c != null) c.gameObject.layer = wl;
        body.jointFriction = 0;
        rayKind.Clear();
        connected = false;           // reconnects to the soil (ignores its terrains again) on the next step
        foreach (var s in GetComponentsInChildren<SoundEmitter>(true)) s.gameObject.SetActive(true);
        foreach (var s in GetComponentsInChildren<SoundSource>(true)) s.gameObject.SetActive(true);
        enabled = true;
    }

    // ---------------- ground ----------------

    void OnCollisionEnter(Collision c) => Accumulate(c);
    void OnCollisionStay(Collision c) => Accumulate(c);

    void Accumulate(Collision c)
    {
        int n = c.contactCount;
        if (n == 0) return;
        if (contactStamp != Time.fixedTime)
        {
            contactStamp = Time.fixedTime;
            cPointSum = cNormalSum = Vector3.zero; cImpulse = 0; cCount = 0; cGround = null;
        }
        Vector3 hub = HubWorld;
        for (int i = 0; i < n; i++)
        {
            var p = c.GetContact(i);
            Vector3 nrm = p.normal;
            if (Vector3.Dot(nrm, hub - p.point) < 0) nrm = -nrm;   // from the ground towards the wheel
            cPointSum += p.point; cNormalSum += nrm; cCount++;
        }
        float imp = c.impulse.magnitude;
        if (cGround == null || imp > 0) { cGround = c.collider; cGroundRb = c.rigidbody; cGroundAb = c.articulationBody; }
        cImpulse += imp;
    }

    void UpdateContact(float dt)
    {
        var k = new WheelContact();
        if (cCount > 0 && Time.fixedTime - contactStamp <= dt * 1.5f)
        {
            k.grounded = true;
            k.point = cPointSum / cCount;
            k.normal = cNormalSum.normalized;
            k.normalForce = cImpulse / dt;
            k.ground = cGround;
            k.groundSpec = cGround != null ? GroundSpecTable.Lookup(cGround.sharedMaterial) : null;
            Vector3 groundVel = cGroundRb != null ? cGroundRb.GetPointVelocity(k.point)
                              : cGroundAb != null ? cGroundAb.GetPointVelocity(k.point) : Vector3.zero;
            FillSlip(ref k, groundVel);
        }
        Contact = k;
        cCount = 0;
    }

    void FillSlip(ref WheelContact k, Vector3 groundVel)
    {
        Vector3 axis = AxisWorld, hub = HubWorld;
        Vector3 hubVel = hubVelocity - groundVel;
        Vector3 omegaRel = body.angularVelocity - (parentBody != null ? parentBody.angularVelocity : Vector3.zero);
        Vector3 fwd = Vector3.Cross(axis, k.normal).normalized;
        if (Vector3.Dot(fwd, robotRoot.forward) < 0) fwd = -fwd;
        Vector3 side = Vector3.Cross(k.normal, fwd);
        k.forward = fwd;
        k.longitudinalVelocity = Vector3.Dot(hubVel, fwd);
        k.lateralVelocity = Vector3.Dot(hubVel, side);
        // Tread speed relative to the hub (ω x r points backwards at the contact when rolling forwards).
        k.surfaceSpeed = -Vector3.Dot(Vector3.Cross(omegaRel, k.point - hub), fwd);
        float denom = Mathf.Max(Mathf.Max(Mathf.Abs(k.surfaceSpeed), Mathf.Abs(k.longitudinalVelocity)), 0.05f);
        k.slipRatio = (k.surfaceSpeed - k.longitudinalVelocity) / denom;   // + = spinning (traction), - = skidding (braking)
        k.slipAngle = Mathf.Atan2(k.lateralVelocity, Mathf.Max(Mathf.Abs(k.longitudinalVelocity), 0.05f)) * Mathf.Rad2Deg;
    }

    // ---------------- soil ----------------

    /// <summary>Rebuild the tyre model on the next step (after tyre or soil settings changed at runtime, Esc menu).</summary>
    public void ReconfigureSoil() => soilVersion = -2;

    /// <summary>(Re)connect to the scene's SoilWorld: build the tyre model for its quality preset and stop colliding with soil terrains.</summary>
    void ConnectSoil()
    {
        soilWorld = SoilWorld.Instance;
        soilVersion = soilWorld != null ? soilWorld.Version : -1;
        if (myColliders == null) myColliders = GetComponentsInChildren<Collider>();
        foreach (var t in ignoredTerrains) if (t != null) foreach (var c in myColliders) if (c != null) Physics.IgnoreCollision(c, t, false);
        ignoredTerrains.Clear();
        Soil = default;
        connected = true;
        bool onSoil = soilWorld != null && soilWorld.Active;
        // Without soil the tyre model still meets rocks, steps and other colliders by rays (TyreRays): same tyre, High preset.
        if (!onSoil && !TyreRays) { soilModel = null; return; }
        if (soilModel == null) soilModel = new WheelSoilModel();
        soilModel.axialCentre = tyreOffset; soilModel.mirror = treadMirror;
        var p = SoilWorld.Get(SoilQuality.High);
        var settings = onSoil ? soilWorld.WheelSettings : new WheelSoilModel.Settings { nTheta = p.nTheta, nY = p.nY, stabilityFactor = 1f };
        soilModel.Configure(wheel, Radius, wheel != null && wheel.width > 0 ? wheel.width : Radius * 0.7f, settings);
        if (!onSoil) return;
        foreach (var b in soilWorld.Bases)
            if (b is SoilTerrain st && st.Collider != null)
            {
                foreach (var c in myColliders) if (c != null) Physics.IgnoreCollision(c, st.Collider, true);
                ignoredTerrains.Add(st.Collider);
            }
        soilWorld.Register(this);
    }

    /// <summary>Soil step, phase 1 (main thread): pose + copy of the ground under the wheel. False = nothing to compute.</summary>
    public bool SoilBegin()
    {
        soilBegun = false;
        if (!isActiveAndEnabled || body == null || body.jointVelocity.dofCount == 0) return false;
        var w = SoilWorld.Instance;
        if (!connected || w != soilWorld || (w != null && (w.Version != soilVersion || (w.Active && ignoredTerrains.Count != w.TerrainCount)))) ConnectSoil();
        if (soilModel == null) return false;
        Kinematics();
        Vector3 hub = HubWorld;
        bool onSoil = soilWorld != null && soilWorld.Active;
        var soil = onSoil ? soilWorld.FindBase(hub.x, hub.z) : null;
        if (soil == null && !TyreRays) return false;
        Quaternion r = transform.rotation;
        var pose = new WheelSoilModel.Pose
        {
            hub = hub, axis = r * axisLocal, e1 = r * e1Local, e2 = r * e2Local,
            hubVelocity = hubVelocity, angularVelocity = body.angularVelocity, spin = Speed, stabilityMass = body.mass,
        };
        soilBegun = true;
        soilModel.gripFactor = settled ? 1f : 0.05f;   // settling at start: let the wheels find their place
        soilModel.SetRayRocks(rockBuf, GatherRayColliders(hub + pose.axis * tyreOffset));
        return soilModel.Begin(onSoil ? soilWorld.Field : null, soil, pose);
    }

    /// <summary>The tyre model meets static colliders (steps, rocks, ramps, props) by rays instead of PhysX: rubber squash, tread,
    /// friction from the collider's material. Terrains are the soil model's or PhysX's; robots and moving bodies stay PhysX.
    /// Player flag --no-tyre-rays: PhysX for everything (as before).</summary>
    public static bool TyreRays = Array.IndexOf(Environment.GetCommandLineArgs(), "--no-tyre-rays") < 0;
    readonly System.Collections.Generic.Dictionary<Collider, bool> rayKind = new System.Collections.Generic.Dictionary<Collider, bool>();
    readonly Collider[] scanBuf = new Collider[32];

    // Colliders the tyre meets by rays this step: on layer SoilStone (stones, boulders) and loose stones the wheels ignore in
    // PhysX (StoneField), and with TyreRays every static or kinematic collider near the tyre, which the wheel's own colliders
    // then ignore (once per pair). A rock stamped into the soil grid is skipped by the model itself.
    int GatherRayColliders(Vector3 centre)
    {
        int wl = WheelLayer, nr = 0;
        int n = Physics.OverlapSphereNonAlloc(centre, soilModel.Radius + soilModel.Width * 0.5f + 0.02f, scanBuf,
            wl >= 0 ? ~(1 << wl) : ~0, QueryTriggerInteraction.Ignore);
        for (int i = 0; i < n && nr < rockBuf.Length; i++)
        {
            var c = scanBuf[i];
            if (!rayKind.TryGetValue(c, out bool ray))
            {
                int layer = c.gameObject.layer;
                bool layerIgnored = wl >= 0 && Physics.GetIgnoreLayerCollision(wl, layer);
                var rb = c.attachedRigidbody;
                ray = !(c is TerrainCollider) && !(c is CharacterController) && c.attachedArticulationBody == null
                      && !c.transform.IsChildOf(robotRoot.root)
                      && (layerIgnored ? layer == StoneLayer || layer == LooseLayerIndex
                                       : TyreRays && (rb == null || rb.isKinematic));
                if (ray && !layerIgnored) foreach (var mc in myColliders) if (mc != null) Physics.IgnoreCollision(mc, c, true);
                rayKind[c] = ray;
            }
            if (ray) rockBuf[nr++] = c;
        }
        return nr;
    }
    static int looseLayer = -2;
    static int LooseLayerIndex => looseLayer != -2 ? looseLayer : (looseLayer = LayerMask.NameToLayer("LooseStone"));

    /// <summary>Phase 2 (any thread): the contact itself. Only after SoilBegin returned true.</summary>
    public void SoilCompute(float dt) => soilModel.Compute(dt);

    /// <summary>Phase 3 (main thread): write ruts back, apply the forces to the wheel.</summary>
    public void SoilEnd()
    {
        soilStamp = Time.fixedTime;
        if (!soilBegun || soilModel == null) { Soil = default; return; }
        soilBegun = false;
        Soil = soilModel.End();
        if (!Soil.grounded) return;
        Vector3 com = body.worldCenterOfMass;
        body.AddForce(Soil.force);
        body.AddTorque(Soil.torque + Vector3.Cross(HubWorld - com, Soil.force));
    }

    void ApplyGroundForces(float dt)
    {
        RollingResistanceTorque = 0;
        // the tyre model's contacts (soil, rays) have their own rolling resistance: only the PhysX contact's part here
        var Contact = physxContact;
        if (!rollingResistance || !Contact.grounded || Contact.groundSpec == null) return;
        // Rolling resistance acts against the wheel's rotation relative to its carrier; fades in over ~5 cm/s so a
        // parked wheel doesn't jitter.
        Vector3 axis = AxisWorld;
        Vector3 rel = body.angularVelocity - (parentBody != null ? parentBody.angularVelocity : Vector3.zero);
        float spin = Vector3.Dot(rel, axis);
        float scale = wheel != null ? wheel.rollingResistanceScale : 1f;
        float tau = Contact.groundSpec.rollingResistance * scale * Contact.normalForce * Radius
                    * Mathf.Clamp01(Mathf.Abs(spin) * Radius / 0.05f);
        RollingResistanceTorque = tau;
        if (tau > 0) body.AddTorque(-Mathf.Sign(spin) * tau * axis);
    }
}

[Serializable]
public struct WheelContact
{
    public bool grounded;
    public Vector3 point, normal, forward;
    public float normalForce;          // N
    public Collider ground;
    public GroundSpec groundSpec;
    public float longitudinalVelocity; // m/s of the hub along the ground, wheel-forward
    public float lateralVelocity;      // m/s sideways (scrub during skid turns)
    public float surfaceSpeed;         // m/s of the tread relative to the hub (ω r)
    public float slipRatio;            // (ωr - v) / max(|ωr|, |v|)
    public float slipAngle;            // deg
}
