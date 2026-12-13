using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// Sets up the arm: stepper motor specs (Assets/Robots/Arm/Motors), the gripper pad material, the Arm prefab
    /// (gravity on, sane masses for the URDF's placeholder links, motors, breakage), and the arm mount + payload on
    /// chassis_2024. Existing spec assets are kept (tune them in the inspector; delete one to get these values back).
    /// Menu: SimFlake > Arm > Set Up Arm, or -executeMethod SimFlake.EditorTools.ArmSetup.SetUpFromCommandLine.
    /// </summary>
    public static class ArmSetup
    {
        const string Root = "Assets/Robots/Arm";
        const string ArmPrefab = Root + "/Arm.prefab";
        const string ChassisPrefab = "Assets/Robots/Chassis/chassis_2024.prefab";
        /// <summary>Arm base (link_0) on chassis_link, found from the meshes: the arm's base plate (underside at link_0 y = 10.0 cm,
        /// motor hole at (0, 0), wire hole at z = -13.25 cm) flat on the chassis mounting plate (top at y = 1.1 cm, holes at
        /// x = 0.25 cm, z = 20.25 and 7.0 cm), motor down through the front hole.</summary>
        public static readonly Vector3 MountPosition = new Vector3(0.0025f, -0.089f, 0.2025f);
        static readonly Vector3 OldMountPosition = new Vector3(0f, 0.01f, 0.10f);
        const string ArmScene = "Assets/Scenes/ArmScene.unity";

        [MenuItem("SimFlake/Arm/Set Up Arm (motors, gripper, breakage, chassis_2024 mount)", priority = 260)]
        public static void SetUpMenu() { if (SetUp()) Debug.Log("[ArmSetup] done"); }

        public static void SetUpFromCommandLine()
        {
            bool ok = false;
            try { ok = SetUp(); }
            catch (Exception e) { Debug.LogException(e); }
            EditorApplication.Exit(ok ? 0 : 1);
        }

        struct Motor
        {
            public string file, notes;
            public float torque, corner, max, atMax, ratio, eff, stiff, detent, play;
        }

        // Estimates: the old arm's steppers and gearboxes are not documented here. Sized so the output torques match
        // typical NEMA 17 / 23 + planetary builds and carry the URDF masses with margin. Edit to match the real arm.
        // play = backlash at the output (deg): catalogue values of such planetary gearboxes are 15-50 arcmin (claude/arm.md).
        static readonly Motor[] Motors =
        {
            new Motor { file = "Stepper_Base_NEMA23_50to1", torque = 1.26f, corner = 300, max = 375, atMax = 0.6f, ratio = 50, eff = 0.8f, stiff = 60, detent = 0.04f, play = 0.4f,
                        notes = "Axis 1 (base yaw). Estimate: NEMA 23 (1.26 N·m) + 50:1 planetary -> ~50 N·m, 45 deg/s." },
            new Motor { file = "Stepper_Shoulder_NEMA23_100to1", torque = 1.9f, corner = 300, max = 750, atMax = 0.4f, ratio = 100, eff = 0.8f, stiff = 100, detent = 0.06f, play = 0.3f,
                        notes = "Axis 2 (shoulder). Estimate: NEMA 23 (1.9 N·m) + 100:1 -> ~150 N·m (arm alone needs ~20 N·m held straight out), 45 deg/s." },
            new Motor { file = "Stepper_Elbow_NEMA23_50to1", torque = 1.26f, corner = 300, max = 375, atMax = 0.6f, ratio = 50, eff = 0.8f, stiff = 50, detent = 0.04f, play = 0.4f,
                        notes = "Axis 3 (elbow). Estimate: NEMA 23 (1.26 N·m) + 50:1 -> ~50 N·m (forearm needs ~7 N·m), 45 deg/s." },
            new Motor { file = "Stepper_ForearmRoll_NEMA17_27to1", torque = 0.45f, corner = 300, max = 202, atMax = 0.6f, ratio = 26.85f, eff = 0.8f, stiff = 15, detent = 0.015f, play = 0.6f,
                        notes = "Axis 4 (forearm roll). Estimate: NEMA 17 (0.45 N·m) + 26.85:1 planetary -> ~10 N·m, 45 deg/s." },
            new Motor { file = "Stepper_Wrist_NEMA17_50to1", torque = 0.45f, corner = 300, max = 375, atMax = 0.5f, ratio = 50, eff = 0.8f, stiff = 15, detent = 0.015f, play = 0.6f,
                        notes = "Axis 5 (wrist pitch). Estimate: NEMA 17 (0.45 N·m) + 50:1 -> ~18 N·m, 45 deg/s." },
            new Motor { file = "Stepper_WristRoll_NEMA17_14to1", torque = 0.45f, corner = 300, max = 105, atMax = 0.8f, ratio = 13.73f, eff = 0.85f, stiff = 8, detent = 0.015f, play = 0.8f,
                        notes = "Axis 6 (wrist roll). Estimate: NEMA 17 (0.45 N·m) + 13.73:1 -> ~5 N·m, 45 deg/s." },
            new Motor { file = "Stepper_Gripper_NEMA17_10to1", torque = 0.45f, corner = 300, max = 360, atMax = 0.5f, ratio = 10, eff = 0.5f, stiff = 15, detent = 0.015f, play = 0f,
                        notes = "End effector. Estimate: NEMA 17 (0.45 N·m) + 10:1 into the finger drive (0.5 mm of finger travel per output degree, " +
                                "efficiency 0.5 for the screw/rack) -> ~40 N squeeze per finger at stall, full stroke in ~1 s. " +
                                "Output stiffness is not used here: the finger flex is ArmController.fingerStiffness." },
        };

        public static bool SetUp()
        {
            var specs = EnsureMotors();
            var pad = EnsurePadMaterial();
            bool ok = SetUpArmPrefab(specs, pad);
            ok &= SetUpChassisMount();
            ok &= SetUpArmScene();
            AssetDatabase.SaveAssets();
            return ok;
        }

        static StepperMotorSpec[] EnsureMotors()
        {
            string dir = Root + "/Motors";
            if (!AssetDatabase.IsValidFolder(dir)) AssetDatabase.CreateFolder(Root, "Motors");
            var specs = new StepperMotorSpec[Motors.Length];
            for (int i = 0; i < Motors.Length; i++)
            {
                var m = Motors[i];
                string path = $"{dir}/{m.file}.asset";
                var s = AssetDatabase.LoadAssetAtPath<StepperMotorSpec>(path);
                if (s == null)
                {
                    s = ScriptableObject.CreateInstance<StepperMotorSpec>();
                    s.holdingTorque = m.torque; s.cornerSpeedRpm = m.corner; s.maxSpeedRpm = m.max; s.torqueAtMaxSpeed = m.atMax;
                    s.gearRatio = m.ratio; s.gearEfficiency = m.eff; s.outputStiffness = m.stiff; s.detentTorque = m.detent; s.backlash = m.play;
                    s.notes = m.notes;
                    AssetDatabase.CreateAsset(s, path);
                    Debug.Log($"[ArmSetup] created {path}: {s.OutputHoldingTorque:0.0} N·m, {s.MaxOutputDegPerSec:0} deg/s at the output");
                }
                specs[i] = s;
            }
            return specs;
        }

        static PhysicMaterial EnsurePadMaterial()
        {
            string path = Root + "/GripperPad.physicMaterial";
            var pad = AssetDatabase.LoadAssetAtPath<PhysicMaterial>(path);
            if (pad == null) { pad = new PhysicMaterial("GripperPad"); AssetDatabase.CreateAsset(pad, path); }
            // Rubber-faced printed fingers. Maximum combine: the pad's grip counts whatever the object is made of.
            // Twice the real coefficient: a grip on something light delivers half of what is set here (TGS solver with improved patch
            // friction, rigid-body pads just the same). Set to 1.0 the arm held 40 N on 2 x 37 N of squeeze. arm_test "slip" measures it.
            pad.staticFriction = 2f * ArmController.PadFriction; pad.dynamicFriction = 1.8f * ArmController.PadFriction; pad.bounciness = 0f;
            pad.frictionCombine = PhysicMaterialCombine.Maximum; pad.bounceCombine = PhysicMaterialCombine.Minimum;
            EditorUtility.SetDirty(pad);
            return pad;
        }

        static void SetInertia(ArticulationBody b, float mass, Vector3 inertia)
        {
            b.mass = mass;
            b.automaticCenterOfMass = false;
            b.centerOfMass = Vector3.zero;
            var auto = typeof(ArticulationBody).GetProperty("automaticInertiaTensor");
            if (auto != null && auto.CanWrite) auto.SetValue(b, false);
            b.inertiaTensor = inertia;
            b.inertiaTensorRotation = Quaternion.identity;
        }

        static bool SetUpArmPrefab(StepperMotorSpec[] specs, PhysicMaterial pad)
        {
            var root = PrefabUtility.LoadPrefabContents(ArmPrefab);
            try
            {
                var ac = root.GetComponent<ArmController>();
                if (ac == null) { Debug.LogError("[ArmSetup] Arm.prefab has no ArmController"); return false; }
                ac.motors = specs;
                foreach (var b in root.GetComponentsInChildren<ArticulationBody>(true))
                {
                    b.useGravity = true;
                    b.angularDamping = 0.05f;
                    b.linearDamping = 0.05f;
                    b.jointFriction = 0.05f;
                    var d = b.xDrive;
                    if (b.jointType == ArticulationJointType.RevoluteJoint || b.jointType == ArticulationJointType.PrismaticJoint)
                    {
                        d.driveType = ArticulationDriveType.Force; d.stiffness = 0; d.damping = 0; d.targetVelocity = 0;
                        b.xDrive = d;
                    }
                    // The URDF has no inertial for these two fixed frames: Unity gave them 1 kg and 1 kg·m², which made
                    // the wrist ~5000x harder to turn than its own parts.
                    if (b.name == "ee_base_link") SetInertia(b, 0.05f, new Vector3(2e-5f, 2e-5f, 2e-5f));
                    if (b.name == "link_tt") SetInertia(b, 0.005f, new Vector3(1e-6f, 1e-6f, 1e-6f));
                }
                AddFlex(root);
                CapHulls(root);
                foreach (var f in new[] { "finger_left", "finger_right" })
                {
                    var t = Find(root.transform, f);
                    if (t == null) { Debug.LogError($"[ArmSetup] {f} not found"); return false; }
                    FingerHulls(t, Find(root.transform, "link_6").up, pad);
                }
                EnsureArmCamera(root);
                var brk = root.GetComponent<ArmBreakage>();
                if (brk == null) brk = root.AddComponent<ArmBreakage>();
                // Strengths live in ArmBreakage.DefaultLinks (measured, see there); tune live in Esc > ADVANCED > ARM.
                brk.links = ArmBreakage.DefaultLinks();
                brk.filterTime = 0.1f;
                int layer = ArmController.ArmLayer;
                foreach (var t in root.GetComponentsInChildren<Transform>(true)) t.gameObject.layer = layer;
                Physics.IgnoreLayerCollision(layer, layer, true);
                PrefabUtility.SaveAsPrefabAsset(root, ArmPrefab);
                Debug.Log("[ArmSetup] Arm.prefab: stepper motors, gravity on, gripper pads, breakage");
                return true;
            }
            finally { PrefabUtility.UnloadPrefabContents(root); }
        }

        // ---- structural flex -------------------------------------------------------------------------------------------------
        // The motors' springs give about their own axis only. What else bends is lumped into short hinged bodies on stiff springs
        // (a beam bending under an end load = a hinge in it: exact for the end's turn).
        // Tubes: from their section in the URDF meshes, E of 6061 aluminium (the material on the team's tube drawing).
        //   upper arm 0.36 m: two webs, I >= 9e-7 m4 -> EI 62 kN m2 -> 3000 N m/deg
        //   forearm 0.466 m: 63.3 x 1.6 mm tube, I = 1.48e-7 m4 -> EI 10.2 kN m2 -> 382 N m/deg (50 N at its end: 0.17 mm)
        // Brackets and bearings (printed and plate parts, deep-groove bearings a few cm apart): ESTIMATES, and they dominate.
        // Each spring is tube and bracket in series, put where their compliance is centred. Bending in the shoulder's and elbow's own
        // plane and twist about the forearm and the wrist are in series with those motors' springs already (StepperMotorSpec).
        // Hinges, not ball joints: PhysX 4's spherical articulation joint blows up when a link past it turns through 180 deg
        // (arm_test "roll").
        const float FlexInertia = 0.3f, FlexZeta = 0.1f;     // what swings on it (kg m2) and its damping, for the damper

        /// <summary>A body on a stiff spring hinge, put between a link and its child: same frame as the link, so nothing moves.</summary>
        static Transform Hinge(Transform on, Transform child, string name, Vector3 at, Vector3 axis, float nmPerDeg, float inertia, float mass, Vector3 com)
        {
            var t = Find(on, name);
            if (t == null) { t = new GameObject(name).transform; t.SetParent(on, false); }
            if (child != null && child.parent != t) child.SetParent(t, true);
            if (!t.TryGetComponent(out ArticulationBody b)) { b = t.gameObject.AddComponent<ArticulationBody>(); on.GetComponentInParent<ArticulationBody>(true).mass -= mass; }
            b.jointType = ArticulationJointType.RevoluteJoint; b.twistLock = ArticulationDofLock.LimitedMotion;
            b.matchAnchors = true; b.anchorPosition = at; b.anchorRotation = Quaternion.FromToRotation(Vector3.right, axis);
            float k = nmPerDeg * Mathf.Rad2Deg;
            b.xDrive = new ArticulationDrive { driveType = ArticulationDriveType.Force, stiffness = k, damping = 2 * FlexZeta * Mathf.Sqrt(k * inertia), forceLimit = float.MaxValue, lowerLimit = -5, upperLimit = 5 };
            SetInertia(b, mass, Vector3.one * (mass * 2e-3f)); b.centerOfMass = com;
            b.useGravity = true; b.linearDamping = b.angularDamping = b.jointFriction = 0.05f;
            return t;
        }

        static void AddFlex(GameObject root)
        {
            Transform T(string n) => Find(root.transform, n);
            void Tube(string link, string child, float length, float tube, float bracket, Vector3 axis1, Vector3 axis2)
            {
                float k = 1 / (1 / tube + 1 / bracket), at = length / 2 / tube * k;
                var p = new Vector3(-at, 0, 0); var mid = new Vector3(-length / 2, 0, 0);       // these links run along their -x
                var a = Hinge(T(link), null, link + "_flex1", p, axis1, k, FlexInertia, 0.05f, mid);
                Hinge(a, T(child), link + "_flex2", p, axis2, k, FlexInertia, 0.05f, mid);
                Debug.Log($"[ArmSetup] {link}: flex {k:0} N·m/deg, {at * 1000:0} mm along");
            }
            Tube("link_2", "link_3", 0.36f, 3000, 150, Vector3.up, Vector3.right);          // sideways, twist
            Tube("link_4", "link_5", 0.466f, 382, 100, Vector3.up, Vector3.forward);        // both ways
            // the gripper's plate on the wrist's output: 40 N m/deg, estimate
            var ee = T("ee_base_link"); Vector3 c = T("link_6").InverseTransformPoint(ee.position);
            var e = Hinge(T("link_6"), null, "link_6_flex1", c, Vector3.right, 40, 0.005f, 0.02f, c);
            Hinge(e, ee, "link_6_flex2", c, Vector3.forward, 40, 0.005f, 0.02f, c);
        }

        /// <summary>The URDF import's VHACD gave the arm 720 convex hulls (link_6 alone 466). Mounted, they all join the rover's
        /// articulation: PhysX took ~1.7 ms per 5 ms step with the arm vs ~0.7 without (URC site, 2026-12-03), enough to tip the
        /// sim into catch-up spirals. Links above this many hulls are re-decomposed from their visual mesh (as chassis_2026).</summary>
        const int MaxHullsPerLink = 32;
        const string HullDir = Root + "/Hulls";

        static void CapHulls(GameObject root)
        {
            // Unlike the rover builders this never deletes the folder: the prefab isn't re-imported, so links capped on an
            // earlier run keep using their hull assets (and are skipped, already under the cap).
            if (!AssetDatabase.IsValidFolder(HullDir)) AssetDatabase.CreateFolder(Root, "Hulls");
            int before = 0, after = 0;
            foreach (var body in root.GetComponentsInChildren<ArticulationBody>(true))
            {
                // the wrist camera box has its own BoxCollider: not part of link_6's shape
                var (b, a) = MiniRoverBuilder.CapBodyHulls("[ArmSetup]", body, MaxHullsPerLink, HullDir,
                                                           f => f.GetComponentInParent<RGBCameraCapture>() == null);
                before += b; after += a;
            }
            Debug.Log($"[ArmSetup] collision hulls {before} -> {after}");
        }

        /// <summary>A finger's collision shape as four exact hulls: the gripping strip at its tip (15 mm long, 55 wide, 1 mm proud of the
        /// rest, tapering to 8 mm thick, rounded corners), the flat pad behind it, the plate it is bolted to, and the rack. The import's hulls (one for a whole finger) rounded the strip's step off into a slope,
        /// so things were held at a point and spun in the grip, and they filled the corner between finger and rack, where a real
        /// one reaches over a lever or a box's rim. Split by the mesh itself: the pad block is everything further out than the
        /// rack and thicker than the plate.</summary>
        static void FingerHulls(Transform finger, Vector3 approach, PhysicMaterial pad)
        {
            var body = finger.GetComponent<ArticulationBody>();
            Vector3 Local(Vector3 v) => finger.InverseTransformPoint(v);
            var verts = new System.Collections.Generic.List<Vector3>();
            foreach (var f in finger.GetComponentsInChildren<MeshFilter>(true))
                if (f.sharedMesh != null && f.GetComponentInParent<ArticulationBody>(true) == body)
                    foreach (var v in f.sharedMesh.vertices) verts.Add(Local(f.transform.TransformPoint(v)));
            Vector3 u = (body.anchorRotation * Vector3.right).normalized, a = Vector3.ProjectOnPlane(finger.InverseTransformDirection(approach), u).normalized;
            float U(Vector3 v) => Vector3.Dot(v, u); float A(Vector3 v) => Vector3.Dot(v, a);
            float tip = verts.Max(A), root = verts.Min(A);
            var rack = verts.Where(v => A(v) < root + 0.0066f).ToArray();
            var outer = verts.Where(v => A(v) > tip - 0.065f).ToArray();
            // the rack reaches past the pad toward the other finger
            if (rack.Max(U) - outer.Max(U) < outer.Min(U) - rack.Min(U)) u = -u;
            float face = outer.Max(U);
            var strip = verts.Where(v => A(v) > tip - 0.0152f && U(v) > face - 0.0170f).ToArray();
            var block = verts.Where(v => A(v) > tip - 0.0705f && A(v) < tip - 0.0148f && U(v) > face - 0.0170f && U(v) < face - 0.0008f).ToArray();
            var plate = verts.Where(v => U(v) < face - 0.0145f).ToArray();
            foreach (var c in finger.GetComponentsInChildren<Collider>(true))
                if (c.GetComponentInParent<ArticulationBody>(true) == body) UnityEngine.Object.DestroyImmediate(c);
            var old = finger.Find("Hulls"); if (old != null) UnityEngine.Object.DestroyImmediate(old.gameObject);
            var host = new GameObject("Hulls").transform; host.SetParent(finger, false);
            // The pad gives a little and lies flat on what it holds: rubber ~3 mm thick (E ~5 MPa) under the 55 x 15 mm strip gives
            // 6 N m/deg about the finger's length, the printed plate behind it ~2; in series 1.5. ESTIMATE (is it rubber?). Rigid, a
            // strip a hundredth of a mm out of line bears on one end only and a 5 kg cache twists out.
            Vector3 w0 = Vector3.Cross(a, u), centre = u * face + a * (tip - 0.0075f) + w0 * ((strip.Max(v => Vector3.Dot(v, w0)) + strip.Min(v => Vector3.Dot(v, w0))) / 2);
            var soft = Hinge(finger, null, finger.name + "_pad", centre, a, 1.5f, 1e-4f, 0.04f, centre - a * 0.028f - u * 0.007f);
            foreach (var c in soft.GetComponents<Collider>()) UnityEngine.Object.DestroyImmediate(c);
            int k = 0;
            foreach (var (name, pts) in new[] { ("grip strip", strip), ("pad", block), ("plate", plate), ("rack", rack) })
            {
                // the corners only: what sticks out furthest in any of 600 directions and the part's own six (convex cooking takes 255)
                var far = new System.Collections.Generic.HashSet<Vector3>(); var w = Vector3.Cross(a, u);
                for (int i = 0; i < 606; i++)
                {
                    float z = 1 - (2 * i + 1) / 600f, t = i * 2.39996f, rr = Mathf.Sqrt(Mathf.Max(0, 1 - z * z));
                    Vector3 d = i < 600 ? a * (rr * Mathf.Cos(t)) + w * (rr * Mathf.Sin(t)) + u * z : (i % 2 == 0 ? 1 : -1) * (i < 602 ? a : i < 604 ? u : w);
                    float most = pts.Max(v => Vector3.Dot(v, d));
                    far.Add(pts.First(v => Vector3.Dot(v, d) > most - 1e-6f));
                }
                var keep = far.ToList();
                var m = new Mesh { name = $"{finger.name} {name}", vertices = keep.ToArray() };
                var tris = new int[keep.Count / 3 * 3]; for (int i = 0; i < tris.Length; i++) tris[i] = i;
                m.triangles = tris; m.RecalculateBounds();
                string path = $"{HullDir}/{finger.name}_{k++}.asset";
                AssetDatabase.DeleteAsset(path); AssetDatabase.CreateAsset(m, path);
                bool soft_ = name == "grip strip" || name == "pad";
                var mc = (soft_ ? soft : host).gameObject.AddComponent<MeshCollider>();
                mc.convex = true; mc.sharedMesh = m; if (soft_) mc.sharedMaterial = pad;
                float lo = pts.Min(A), hi = pts.Max(A);
                Debug.Log($"[ArmSetup] {finger.name} {name}: {keep.Count} points, {(hi - lo) * 1000:0.0} mm along the finger, {(pts.Max(U) - pts.Min(U)) * 1000:0.0} mm along the slide");
            }
        }

        static bool SetUpChassisMount()
        {
            var arm = AssetDatabase.LoadAssetAtPath<GameObject>(ArmPrefab);
            var root = PrefabUtility.LoadPrefabContents(ChassisPrefab);
            try
            {
                var chassis = Find(root.transform, "chassis_link");
                if (chassis == null) { Debug.LogError("[ArmSetup] chassis_link not found in chassis_2024"); return false; }
                var mount = chassis.Find("ArmMount");
                if (mount == null)
                {
                    mount = new GameObject("ArmMount").transform;
                    mount.SetParent(chassis, false);
                    mount.localPosition = MountPosition;
                    mount.localRotation = Quaternion.identity;
                }
                else if (Vector3.Distance(mount.localPosition, OldMountPosition) < 1e-4f) mount.localPosition = MountPosition; // first guess, before the plates were matched
                var p = root.GetComponent<RoverPayload>();
                if (p == null) p = root.AddComponent<RoverPayload>();
                p.armMount = mount;
                p.armPrefab = arm;
                PrefabUtility.SaveAsPrefabAsset(root, ChassisPrefab);
                Debug.Log($"[ArmSetup] chassis_2024: ArmMount at {mount.localPosition} on chassis_link, payload = {p.configuration}");
                return true;
            }
            finally { PrefabUtility.UnloadPrefabContents(root); }
        }

        /// <summary>Wrist camera on link_6 (turns with the gripper), like the rover's "Movable Camera": a small box + a child
        /// Camera. Created only if missing, so a position set in the editor is kept.</summary>
        static void EnsureArmCamera(GameObject root)
        {
            var link6 = Find(root.transform, "link_6");
            if (link6 == null || Find(root.transform, "Arm Camera") != null) return;
            var body = GameObject.CreatePrimitive(PrimitiveType.Cube);
            body.name = "Arm Camera";
            body.transform.SetParent(link6, false);
            body.transform.localPosition = new Vector3(0.06f, 0.08f, 0f);
            body.transform.localRotation = Quaternion.LookRotation(Vector3.up, Vector3.right);   // looks along the gripper (+y of link_6)
            body.transform.localScale = new Vector3(0.04f, 0.03f, 0.03f);
            var r = body.GetComponent<MeshRenderer>();
            r.sharedMaterial = AssetDatabase.GetBuiltinExtraResource<Material>("Default-Material.mat");
            var lens = new GameObject("arm_cam");
            lens.transform.SetParent(body.transform, false);
            lens.transform.localPosition = new Vector3(0, 0, 0.6f);   // front face of the box
            lens.transform.localScale = new Vector3(1 / 0.04f, 1 / 0.03f, 1 / 0.03f);
            var cam = lens.AddComponent<Camera>();
            cam.nearClipPlane = 0.02f;
            cam.fieldOfView = 60f;
            var cap = body.AddComponent<RGBCameraCapture>();
            cap.rgbCamera = cam;
            cap.width = 640; cap.height = 480; cap.fps = 15;
            cap.frameid = "arm_camera_link";
            cap.imageTopic = "/arm/camera/image_raw";
            cap.cameraInfoTopic = "/arm/camera/camera_info";
            Debug.Log("[ArmSetup] added Arm Camera on link_6 (/arm/camera/image_raw)");
        }

        /// <summary>ArmScene had no camera and no runtime lighting: add a MainCamera with the free-fly controls (V = follow
        /// the arm) and a SkyEnvironment (midday). Without the latter a player has no ambient light or reflections in this
        /// scene (the editor shows them anyway), and the arm's 75 % metallic URDF materials render nearly black.</summary>
        static bool SetUpArmScene()
        {
            var scene = UnityEditor.SceneManagement.EditorSceneManager.OpenScene(ArmScene);
            bool hasCam = false;
            foreach (var c in UnityEngine.Object.FindObjectsOfType<Camera>())
                if (c.CompareTag("MainCamera")) hasCam = true;
            if (!hasCam)
            {
                var arm = UnityEngine.Object.FindObjectOfType<ArmController>();
                Vector3 look = arm != null ? arm.transform.position + new Vector3(0, 0.15f, 0.45f) : Vector3.up;
                var go = new GameObject("Main Camera");
                go.tag = "MainCamera";
                go.AddComponent<Camera>().nearClipPlane = 0.05f;
                go.AddComponent<AudioListener>();
                go.AddComponent<FreeFlyCamera>();
                go.transform.position = look + new Vector3(1.3f, 0.6f, -1.1f);
                go.transform.LookAt(look);
                Debug.Log("[ArmSetup] ArmScene: added Main Camera (free fly, V = follow)");
            }
            if (UnityEngine.Object.FindObjectOfType<SkyEnvironment>() == null)
            {
                var env = SkyBuilder.Apply(SkyBuilder.Mountains);
                env.Set(SkyEnvironment.TimeOfDay.Midday, SkyEnvironment.Weather.Clear);
                EditorUtility.SetDirty(env);
                Debug.Log("[ArmSetup] ArmScene: added Sky Environment (midday)");
            }
            UnityEditor.SceneManagement.EditorSceneManager.MarkSceneDirty(scene);
            return UnityEditor.SceneManagement.EditorSceneManager.SaveScene(scene);
        }

        static Transform Find(Transform root, string name)
        {
            foreach (var t in root.GetComponentsInChildren<Transform>(true)) if (t.name == name) return t;
            return null;
        }
    }
}
