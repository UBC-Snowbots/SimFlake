# Arm (steppers, gripper, flex, backlash, breakage, mounting)

**There are two arms.** This is the old stepper arm (gen 1), the only one in the sim. The Maxon arm (gen 2, `arm_gen2.urdf`) isn't assembled yet:
**don't model it until the team says so.**

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

Code: `Scripts/Robot/ArmController.cs` (topics, commands), `Robot/Arm/` (`StepperMotorSpec`, `StepperDrive`, `ArmBreakage`,
`ArmLinkContacts`), `Robot/RoverPayload.cs` (mounting), setup `Editor/ArmSetup.cs` (menu `SimFlake > Arm > Set Up Arm`, or
`-executeMethod SimFlake.EditorTools.ArmSetup.SetUpFromCommandLine`: creates missing specs, keeps existing ones, rewrites Arm.prefab's
physics + breakage strengths and the chassis_2024 mount). Tests: `tools/arm_test.sh [--no-build] [-- --arm-test-only hold,move,limit,geom,grip,drop,push,bent,rover,swapdrive]`
(builds ArmScene, runs `Tools/ArmTestRunner.cs` headless in its own test area at (100, 0, 100), ~4 min, PASS/FAIL list; `--arm-test-nobreak` +
`PEAKS` lines = peak loads per joint, `--arm-test-trace`, `--arm-break-filter`, `--arm-test-ramps`; `hammer` = picking up the real rock pick
hammer, `--arm-hammer-case 0,1,..` / `--arm-hammer-trace`; `flex` = stiffness, play and standing still, `roll` = the wrist through +-400°, `slip` = real grip friction (`slipcontrol`: rigid-body pads); `gprobe` (only when named) = finger gap over the whole stroke, pad face maps,
which wrist pose points the pads down).
- **Test arms are staged inactive** (2026-12-06): an articulation is created where it is when it is enabled, and moving its transform
  afterwards doesn't move the bodies. Until then every "standalone" test arm stayed at the scene origin, inside ArmScene's own arm,
  next to its table and cubes (results before that date came from there). Place articulations before `SetActive(true)`.
- **Start pose on a rover** (user, 2026-12-21: "more compact, A2 leaning a bit back, A3 horizontal"): `ArmController.startPose` = 0, 75, -55, 0, 0, 0 deg (axis frame, as the readings),
  set at once in `Start` (joints, drive targets, steppers reset: no motion) when the arm is mounted on a rover; a free-standing arm (rig, ArmScene) starts at 0.
  Upper arm ~12 deg back of vertical, forearm level, gripper ahead at ~40 cm. Before, the zero pose hung the gripper at the ground in front of the left front wheel.
  `--arm-start-pose a,b,c,d,e,f` tries others. HoldPose 10/10 and these agree: the forearm is level when A2 + A3 = 20.
- **Steppers** (one `StepperDrive` per axis, gripper = one motor driving both fingers). Spec per axis in `Robots/Arm/Motors/`
  (`StepperMotorSpec`: holding torque, step angle, pull-out curve, run/hold current, gear ratio/efficiency, output stiffness of
  gearbox + link, damping). **All values are estimates** (NEMA 17/23 + planetary sized to carry the URDF masses: base 50, shoulder
  150, elbow 50, forearm roll 10, wrist 18, wrist roll 5 N·m, gripper ~40 N squeeze per finger, ~45 deg/s): put in the real arm's.
  Model: torque = `T sin(Nr (field - rotor))` with a massless overdamped rotor in series with the flex spring; past half an electrical
  period the rotor drops a pole (lost steps, counted), so overload = stall + buzz at the limit, not more force. The PhysX drive gets
  the flex force with target = position now + force / stiffness (implicit stiffness only resists change within a step, the
  same trick as the soil model: stable for any gearbox stiffness at 5 ms). It used to be the *predicted* position: that cancelled the
  implicit damping, and the arm shook light parts out of its grip (fixed 2026-12-12). Velocity commands are open loop (lost steps stay lost);
  'P' moves close the loop on the joint position like before. Feedback topics publish the true joint angles.
- **Backlash** (2026-12-12): a dead zone between rotor and joint (`StepperMotorSpec.backlash`, deg at the output; `StepperDrive.Dead`): base 0.4, shoulder 0.3,
  elbow 0.4, forearm roll 0.6, wrist 0.6, wrist roll 0.8, fingers 0.3 mm (`ArmController.fingerBacklash`). ESTIMATES from catalogue planetary
  gearheads (StepperOnline EG <= 15-20 arcmin, MG <= 30-50); ours may well have more. Gravity takes the play up on the pitch axes, so it shows
  sideways: 6.1 mm at the gripper, 0 down.
- **Flex** (2026-12-12, `ArmSetup.AddFlex`): two hinges in the upper arm (sideways + twist, 143 N m/deg each), two in the forearm (both ways, 79), two at the gripper mount
  (40), on top of the gearboxes' own springs. Sized from the tubes (forearm: 6061, 63.3 mm, ~1.6 mm wall, I = 1.48e-7 m^4, from the team's files) in series
  with estimated brackets and bearings. The tube itself gives 0.17 mm at 50 N: **gearboxes, brackets and play are what bends this arm.**
  Measured (`flex`): 2.8 N/mm sideways and 3.9 N/mm down at the gripper (the springs added up by hand: within 2 %).
- **Not checked against the real arm.** Quickest check: push the gripper sideways with a luggage scale, note mm at 10 and 20 N and how far
  it moves when you turn the push round. The sim says 3.6 mm per 10 N and 6 mm of play.
- **Gear ratios differ from the firmware's** (not changed): old firmware 50 / 160 / 92.3 / 43.9 / 57 / 5.18, a later Zephyr version has axis 4 at 345.1, axis 6 at 170 and the
  gripper at 100 with "double check with arm"; the sim uses 50 / 100 / 50 / 26.85 / 50 / 13.73. The firmware reads encoders on the motor side, so the real feedback wouldn't show play or flex; the sim
  publishes the joints' true angles.
- **In soft ground** (`Robot/Arm/ArmInSoil.cs`, `Soil/SoilTools.cs`, `SoilPush.cs`, 2026-12-14; how and why: `arm-soil-plan.md`): over soil the gripper (fingers, hand, wrist; the rest of the arm stands on the terrain)
  passes through the terrain's collider, moves the soil (prints, furrows, heaps, in the wheels' grid, so ruts and cameras show them) and the soil pushes back: 60 N push the closed fingertips 34 mm into wash sand, 21 into bentonite, 4 into
  hardpack, 7 into gravel; dragging them 5 cm deep through sand takes ~60 N. The motors feel it (pushed too hard they lose steps) and so does breakage. A hidden hard layer (physics layer 14 `ArmGround`, hits only the arm) is
  left for rock, and 0.30 m down as a safety net. `--no-soil-push` = the old way (no resistance, the hard layer as deep as 60 N would sink). Objects lie in the soil too (`Soil/SoilProp.cs`): the arm
  on chassis_2026 picks the hammer up off sand, bentonite, gravel and hardpack. On hard ground: touch it gently (25 N; leaning on it the motors lose steps), ease off, then close. Tests: `--arm-soil`, `--servicing-only soil,soildrag,soilgrip,soilrest,soilpick` (`testing.md`).
- **Gripper**: closing on something builds force through the finger flex (`ArmController.fingerStiffness`, N/mm) until the motor
  stalls; when the command stops the field stays put, so it keeps squeezing (test: 37-38 N held 2 s with no command, a 1 kg box
  holds). Finger pads: real friction 1.0 (`ArmController.PadFriction`, rubber, estimate), but `GripperPad` is set to
  **twice** that (2.0/1.8, Maximum combine): with Unity's improved patch friction a grip delivers about half of what is set. `slip` pulls a box, two rods and a ball out of the
  grip: 0.95 on average, 0.50 to 1.31 by shape and direction (solver, contact points: this spread stays). Before 2026-12-12 every grip was half as strong as intended.
  **Finger shape** (2026-12-12, `ArmSetup.FingerHulls`, 4 exact hulls each): a gripping strip 15 x 55 mm at the tip standing 1 mm proud, the pad and plate behind it, the rack sticking
  out ~90-110 mm to the side when closed. Each strip sits on its own small self-aligning hinge (`finger_*_pad`, 1.5 N m/deg). This URDF's fingers close **fully**: 183 mm open at EE -65°, 30 mm per
  60° (0.5 mm per degree a finger), 0 at the joint limits at EE +122° (`gprobe`, 2026-12-06; this note used to say "~57 mm at +122°",
  which is the gap at +60°, where the old geometry test stopped). The pads are flat and parallel within ~1°, ~50 mm wide and deeper
  than 50 mm, out to the fingertips (finger_left is 4 VHACD hulls, finger_right one hull of its 13953-vertex mesh). Pads point straight
  down at elbow 0°, wrist pitch -30° (wrist pitch stops at about -60° / +115°). The joint named finger_left_joint moves finger_right.
  Squeeze: the motor stalls at ~37-39 N a finger; released, only the finger flex keeps squeezing (37 N at 15 N/mm = ~2.5 mm a side),
  so anything that narrows the grasp by more than that falls out. A cube pinched on two faces can pivot about the pinch line.
- **Picking up the rock pick hammer** (`--arm-test-only hammer`, 2026-12-06: it lies on its side on a table, pads straddle it from
  above, close at 90°/s until it stalls, lift with the shoulder 30°, roll the forearm 60° + base 30°, open):
  - Shank 180 mm and 200 mm up the handle (17 mm across), button released or held: lifted ~41 cm, < 8 mm slip, turns < 8°.
    At 215 mm (checked until 2026-12-12, INFO now) the 55 mm strip reaches the neck's flare (from 235 mm), bears on its end alone and mostly squeezes the hammer out. Across the head's 170 mm length: held, swings ~60° round the pinch.
  - Rubber grip at 70 mm (160 mm from the centre of mass): marginal, logged as INFO, not checked. It swings round the pinch at once
    (1.4 N·m against ~0.9 N·m of torsional friction), slides 50-80 mm up the tapering grip while it spins, and then drops if the
    button was released (the taper takes more than the 2.5 mm of flex); held, it stayed in one run and slid off in the next.
    That's plausible for a real gripper too: **grasp the shank near the centre of mass.**
  - What was wrong before: the hammer's hulls had a vertex on each half-axis, so the pads pinched a knife-edge ridge, which rolls out
    (now flats, see `props.md`), and its OnGround/Lifted counted speculative contacts 2 cm away.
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
  ground at stall breaks the forearm (120); a 40 kg box dropped 1 m on the forearm broke base + forearm until the arm's springs were really damped (now 477 N peak, holds; the test uses 80 kg from 1.5 m); a 3 m/s wall hit usually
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
- **Not done**: rover lab; rotor inertia; the wrist differential (motor-space commands are still treated as axis space);
  `/arm/moteus_feedback`; arm vs its own rover's body is not a break cause tested yet. `MotorController` finds wheels with a global
  `GameObject.Find` (two chassis_2024 in one frame pick up each other's wheels; RoverSwap deactivates the old one first).
