# Arm (steppers, gripper, breakage, mounting)

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

Code: `Scripts/Robot/ArmController.cs` (topics, commands), `Robot/Arm/` (`StepperMotorSpec`, `StepperDrive`, `ArmBreakage`,
`ArmLinkContacts`), `Robot/RoverPayload.cs` (mounting), setup `Editor/ArmSetup.cs` (menu `SimFlake > Arm > Set Up Arm`, or
`-executeMethod SimFlake.EditorTools.ArmSetup.SetUpFromCommandLine`: creates missing specs, keeps existing ones, rewrites Arm.prefab's
physics + breakage strengths and the chassis_2024 mount). Tests: `tools/arm_test.sh [--no-build] [-- --arm-test-only hold,move,limit,geom,grip,drop,push,rover,swapdrive]`
(builds ArmScene, runs `Tools/ArmTestRunner.cs` headless in its own test area, ~4 min, PASS/FAIL list; `--arm-test-nobreak` +
`PEAKS` lines = peak loads per joint, `--arm-test-trace`, `--arm-break-filter`, `--arm-test-ramps`).
- **Steppers** (one `StepperDrive` per axis, gripper = one motor driving both fingers). Spec per axis in `Robots/Arm/Motors/`
  (`StepperMotorSpec`: holding torque, step angle, pull-out curve, run/hold current, gear ratio/efficiency, output stiffness of
  gearbox + link, damping). **All values are estimates** (NEMA 17/23 + planetary sized to carry the URDF masses: base 50, shoulder
  150, elbow 50, forearm roll 10, wrist 18, wrist roll 5 N·m, gripper ~40 N squeeze per finger, ~45 deg/s): put in the real arm's.
  Model: torque = `T sin(Nr (field - rotor))` with a massless overdamped rotor in series with the flex spring; past half an electrical
  period the rotor drops a pole (lost steps, counted), so overload = stall + buzz at the limit, not more force. The PhysX drive gets
  the flex force with target = predicted position + force / stiffness (implicit stiffness only resists change within a step, the
  same trick as the soil model: stable for any gearbox stiffness at 5 ms). Velocity commands are open loop (lost steps stay lost);
  'P' moves close the loop on the joint position like before. Feedback topics publish the true joint angles.
- **Gripper**: closing on something builds force through the finger flex (`ArmController.fingerStiffness`, N/mm) until the motor
  stalls; when the command stops the field stays put, so it keeps squeezing (test: 37-38 N held 2 s with no command, a 1 kg box
  holds). Finger pads `GripperPad` (1.0/0.9, Maximum combine). This URDF's fingers close from 183 mm to ~57 mm at EE +122 deg (the
  joint named finger_left_joint moves finger_right). A cube pinched on two faces can pivot about the pinch line.
- **Fixed in the prefab** (ArmSetup): the import had gravity off on every link and `Velocity` drives (ignore damping);
  `ee_base_link` / `link_tt` had no inertial (Unity gave 1 kg, 1 kg·m²: the wrist was ~5000x too heavy to turn). Now gravity on,
  Force drives, 0.05 / 0.005 kg.
- **Collision hulls** (2026-12-03): the import's VHACD gave 720 hulls (link_6 466, link_0 134); mounted they made PhysX ~1.7 ms per
  step vs ~0.7 without the arm. ArmSetup re-decomposes links above 32 hulls from their visual mesh (`MiniRoverBuilder.CapBodyHulls`,
  saved in `Robots/Arm/Hulls/`): link_0 -> 5, link_6 -> 7, 132 in all. A cap of 16 also coarsened link_2 / link_4 and the arm then
  broke over 4 cm bumps on the rover (475 % of a limit), so those keep their import hulls. With 32 every `arm_test.sh` test passes
  (the three rover tests failed before, bumps peaked at 105 % on the mount); the 40 kg drop now breaks more parts (coarser link_6).
- **Collisions**: every arm object is on layer 8 `RoverArm`, which doesn't collide with itself (layer matrix in
  DynamicsManager). Don't go back to `Physics.IgnoreCollision` pairs: link_6 has 466 VHACD hulls and each call re-filters the whole
  body (~10 s for the arm). Changing a collider's layer at runtime costs the same, so the layer is set in the prefab. The arm does
  collide with the rover (link_0 not with chassis_link: parent/child in one articulation) and the world.
- **Breakage** (`ArmBreakage` on the arm root): load through each joint by Newton-Euler over everything beyond it (sum of
  m (a - g) from position differences, I alpha + w x I w, minus contact forces from collision impulses; PhysX 4 has no joint reaction
  forces). Checked: static loads = carried weight to 0.1 N, a box resting on the forearm adds its weight. Revolute joints count
  bending only (their own axis stalls instead), fingers the side force; fingers take moments about their COM (their URDF frames are
  far from the parts). Low-pass `filterTime` 0.1 s, nothing breaks in the first second. A broken link + everything beyond it is
  reparented to the scene root (own articulation, unpowered, drives = detent brake); axes beyond it report no power.
  `Repair()` swaps in a spare copy taken in Awake (home pose), carries over the menu settings, destroys debris.
  Strengths (`ArmBreakage.DefaultLinks`, estimates, set from measured peaks): mount 300, base 250, shoulder 180, elbow 90, forearm 100,
  wrist 30, wrist roll 25, gripper mount 25, fingers 6 N·m. Measured (0.1 s filter): sharp 4 cm steps at 1 m/s peak at 200 / 75 / 122
  / 53 / 63 N·m (rigid wheel contacts give single-step 200-450 m/s² jolts, see URC limits); the shoulder pushing the gripper into the
  ground at stall breaks the forearm (120); a 40 kg box dropped 1 m on the forearm breaks base + forearm; a 3 m/s wall hit usually
  breaks nothing (steppers skip and the arm folds back).
- **Mounting** (`RoverPayload` on chassis_2024's root, `ArmMount` child of chassis_link at (0.0025, -0.089, 0.2025)): the arm's base
  plate sits flat on the chassis mounting plate with the motor down through the front hole and the wire holes lined up (both 13.25 cm
  apart; found from the meshes, see `ArmSetup.MountPosition`). ArmSetup only moves an existing mount if it is still at the first guess,
  so a hand-tuned position survives. Configuration None / Arm / RoverLab (not modelled, refused). On mounting, rover colliders the
  arm already overlaps (the chassis hulls around the sunk motor; ChassisPlayground's camera override sits on the deck plate) are
  excluded from colliding with the arm, else the solver pushes them apart at full force and the arm breaks at once
  (`RoverPayload.IgnoreOverlaps`, logged; FIX ARM redoes it for the fresh copy via `RoverPayload.Mounted`). `tools/arm_test.sh` only uses the prefab; `--arm-test-only scene` in a player of a real
  scene attaches the arm to that scene's rover. Default None, so scenes and benches are unchanged. The arm
  joins the rover's articulation (fixed joint): adding/removing it rebuilds the articulation, tested while driving (no effect beyond
  one step). Rover + arm 39.9 kg (URDF arm ~5 kg; the team's ~15 kg arm is the bench's `chassis_2024_arm` payload). The mini rover has
  no RoverPayload. Players: `--rover-config arm`.
- **Arm camera**: `Arm Camera` on link_6 (turns with the wrist): `RGBCameraCapture` on `/arm/camera/image_raw` + `camera_info`,
  frame `arm_camera_link`, 640x480 at 15 Hz (two raw 30 Hz streams would be near rosbridge's limit). It is part of Arm.prefab, so a
  mounted arm, FIX ARM and ArmScene all have it where the prefab puts it: position it in ArmScene, then apply the overrides to the
  prefab. ArmSetup only creates it if missing.
- **ArmScene** has a Main Camera with `FreeFlyCamera` (it had no camera at all); V follows the arm (SimMenu's fallback when there
  is no rover: root articulation bodies). It also has a `SkyEnvironment` (midday): without one a player build has no ambient
  light or reflections there (the editor shows them anyway) and the arm's 75 % metallic URDF materials render almost black.
- **Menu**: ROVER AND WORLD > ROVER > CONFIGURATION, ROVER AND WORLD > ARM (state, FIX ARM, breakage on/off), ADVANCED > ARM (per-axis torque / lost
  steps / stall, squeeze, strengths with live and peak load, gripper, pads, motor specs). A toast says what broke.
- **Not done**: rover lab; rotor inertia and backlash; the wrist differential (motor-space commands are still treated as axis space);
  `/arm/moteus_feedback`; arm vs its own rover's body is not a break cause tested yet. `MotorController` finds wheels with a global
  `GameObject.Find` (two chassis_2024 in one frame pick up each other's wheels; RoverSwap deactivates the old one first).
