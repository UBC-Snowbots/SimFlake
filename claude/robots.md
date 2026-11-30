# Rover prefabs: mini rover, chassis 2026, adding a robot

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

## Scenes and rover prefabs
`Assets/Scenes/TitleScreen` (first in builds: pick a world and a rover; see Title screen), `Assets/Scenes/SoilYard` (mini rover on lanes of Utah soils: ruts, sinkage, tyre tests; see Soil model),
`Assets/Scenes/ChassisPlayground` (chassis), `ArmScene` (arm on a table), `TaskWorlds/WaypointTask` (chassis + GPS +
lidar + cameras), `SampleScene` (older all-in-one playground). The moving body is `chassis_24/base_link/chassis_link`
(the root ArticulationBody). `base_link` itself does not move.

Robots are prefabs: `Assets/Robots/Chassis/chassis_2024.prefab` (rover with motor control, IMU, lidar, GPS, cameras) and
`Assets/Robots/Arm/Arm.prefab` (`dev_arm` + `ArmController`). Every rover scene uses an instance, so change the rover in
the prefab (or Open Prefab), not in a scene. Per-scene differences are overrides: ChassisPlayground's camera mount,
the GPS origin/debug text, CameraSwapper's cameras. Physics (masses, joint limits) is never overridden. To add the rover
to a new world, drag the prefab in. In SampleScene the old lidar/camera objects outside the rover are disabled
(the prefab's own sensors publish those topics). Rename or move prefabs inside Unity (F2) so the `.meta` follows;
scenes find them by GUID, and the scene instances keep their own name (`chassis_24`).

`Assets/Robots/Chassis/mini_rover.prefab` is the mini rover, generated from RoverFlake2's `rover_description/urdf/mini_rover.urdf`
(copy in `Robots/Descriptions/mini_rover/`, layout `<urdf dir>/rover_description/meshes/...` so `package://` paths resolve
headless) by `Editor/MiniRoverBuilder.cs` (menu `SimFlake > Build Mini Rover Prefab`, or `-executeMethod
SimFlake.EditorTools.MiniRoverBuilder.BuildFromCommandLine`). A rebuild overwrites the prefab, including sensor moves saved in it.
It uses chassis_2024's topics and frame ids, so don't put both rovers in one scene. Things the builder does on purpose:
- Sensors are `SensorBlock`s under `base_link/Sensors`: a coloured box with a collider (the lidar sees it) and a floating label
  (drawn on top, hidden from sensor cameras). The sensor script sits on the block's object, so dragging the block moves the sensor.
  LiDAR, IMU and GPS (the antenna, `GPS2_Link`; the receiver board is dropped) come from the URDF; the camera is added.
- The URDF zero pose is not a standing pose (front wheels ~15 cm above the bogie wheels). The builder rotates the rockers
  (~17 deg) and bogies until all six wheels are level; that becomes the joint zero.
- `RockerDifferential` couples the rockers (right = -left) with stiff drives; PhysX has no mimic joint.
- `RobotPhysicsSetup` raises the root articulation's solver iterations at runtime (not serializable; with the default 6/1
  the wheel drives stalled against ground friction) and ignores self-collisions.
- Wheels and motors come from the drivetrain model (see Drive physics): `MiniRoverWheel` spec (sphere tread colliders;
  VHACD hulls snagged) and the `ES_36PG_3429_100` motor. `MiniRoverWheel.physicMaterial`
  (0.35, Minimum combine) caps grip: the bogie pivot is higher (14 cm) than half the bogie wheel spacing (12.7 cm), so at
  friction ~0.5 skid turns flip the bogies onto their limits and roll the rover. `turnSlipFactor` 2.2 matches IMU yaw on CustomDirt.
  (That cap was found before improved patch friction was on; with it on, higher grip may now be fine. Untested.)

`Assets/Robots/Chassis/chassis_2026.prefab` is the 2026 big rover, built the same way from RoverFlake2's `rover_description/urdf/chassis.urdf`
(copy: `Robots/Descriptions/chassis_2026/chassis_2026.urdf` + only the meshes it uses) by the same builder: each rover is a
`MiniRoverBuilder.Def` (`MiniRover`, `Chassis2026`), menu `SimFlake > Build Chassis 2026 Prefab`, or `-executeMethod
SimFlake.EditorTools.MiniRoverBuilder.BuildChassis2026FromCommandLine` (~2 min). In the Esc menu's rover list as CHASSIS 2026 (the builder adds it to
`Resources/RoverCatalog.asset`). Same topics and frame ids as the other two: one of them per scene. Its URDF is hand-built and partly placeholder
(see RoverFlake2 `rover_description/CLAUDE.md`, "Big rover"); differences from the mini rover:
- base_link's origin is the front-bottom corner of the frame (not mid-body), so wheels are sorted front/mid/back per side by position.
  The zero pose already stands level (no rocker/bogie correction). `RockerDifferential` multiplier -0.3 (the URDF mimic).
- **Body pitch = `RockerDifferential.stiffness`** (N·m per *radian*, per rocker; sag = m g d / (2 k) for a centre of mass d behind the
  rocker pivot). At the default 50 chassis_2026 sagged 11.6 deg nose-up (centre of mass ~12 cm behind the pivot); the real differential
  is a rigid linkage, so it has 20000 (0.03 deg). The drive targets are predicted one step ahead so a stiff drive doesn't drag on the
  terrain-following motion. The mini rover keeps 50 (sags 1.6 deg). The bench logs `settled, body pitch` and `rest_pitch_deg`.
- **Looks (`Editor/Chassis2026Body.cs`, from photos of the real rover):** blue powder-coated frame, white panels on all six faces of
  the frame box (x -0.6..0, y +-0.305, z 0..0.21, 25.4 mm tube; panels 3 mm inside the tubes' outer faces so the blue frame shows around
  each), three 120 mm fans per side (procedural meshes in `Robots/Chassis/Parts`, 7 mm deep: the rockers run ~2 cm outside the panels;
  placed clear of the rocker pivot boss), e-stop at the back-left of the top, silver rockers/bogies/differential, carbon mast. Materials in
  `Robots/Chassis/Materials`, updated in place on a rebuild (edit the code, not the .mat). No internals: the shell is closed.
- **Arm:** `RoverPayload` + `ArmMount` like chassis_2024 (WORLD menu CONFIGURATION, `--rover-config arm`), on the front-left corner of
  the top panel as on the real rover: motor hole 10 cm behind the front, 17 cm left of centre (19 would put the base plate 1.7 cm into the
  left GPS antenna's block; the prefab was edited in place, a rebuild gives the same), base plate on the panel (link_0 10 cm
  below it), motor down into the box (overlaps the shell collider: excluded by `IgnoreOverlaps`). Tested: attaches quietly, FIX ARM,
  drives with it. The position is from a photo, not measured: `MiniRoverBuilder.Chassis2026.armMount`.
- Sensors: LiDAR = the same Scanse Sweep (scan plane 41.5 mm above `LiDAR_Link`), IMU and GPS on their 19 x 25 x 19 mm boxes (`/gps/fix`
  from the left antenna; the right one is not simulated). Camera on the front of the PTZ head at the top of the 1 m mast (`PTZ_Link` is kept
  as the mast's visual + collider), fixed forward: pan/tilt is not simulated. The LiDAR sees the mast behind it (nearest return ~0.67 m).
- Collision: the importer's VHACD made 527 hulls (PhysX at half chassis_2024's speed; `RobotPhysicsSetup`'s self-collision pairs grow with the
  square). base_link is one box over the closed shell; the builder re-decomposes every other link above `maxHullsPerLink` (16) from its
  visual mesh (`Descriptions/chassis_2026/Hulls/`, 85 hulls in all, PhysX ~15x real time like the mini) and deletes the importer's hull assets. It keeps the STL prefabs and `<stl>_0.asset` meshes: the next import needs them (deleting them
  made the importer crash with a NullReference in `VHACD.GenerateConvexMeshes`; the fix is to delete the STL prefabs so they are regenerated).
- **Estimates (no team numbers yet):** total 35 kg (like chassis_2024; the URDF masses add up to ~11 kg and are placeholders, scaled up
  keeping their proportions), the drive motors are chassis_2024's maxon (`Maxon_ECXFL42M_GPX42_26`), wheel = `Chassis2026Wheel` (the URDF's
  placeholder: mini rover tread scaled to r = 0.1 m, 69 mm wide, 0.9 kg). Constants in `DrivetrainSetup` (`Chassis2026MassKg`, `ApplyToChassis2026`).
- Bench (firm ground, 35 kg): top 3.13 m/s, odom < 1.2 %, `turnSlipFactor` 2.0 (point turn matches), climbs 20 deg everywhere and 30 deg on
  asphalt but not on CustomDirt (slides back at 73 % slip; chassis_2024 climbs it). On soil it climbs 20 deg on sand, hardpack and gravel, 10 on
  bentonite, 30 on slickrock. Soil costs ~1 ms per step (its baked tread has lugs; chassis_2024's tyre is smooth: 0.4).
- Size: the visual meshes are ~80 MB of text mesh assets (CAD detail: base_link alone is 212k triangles; vertex welding would save only 37 %).

Adding a robot (new chassis, arm revision...): import the URDF (see Importing URDFs), add the controller and sensors,
and save it as a new prefab next to the others (`Robots/Chassis/chassis_<year>.prefab`, `Robots/Arm/...`). Copy sensor
setups from the existing prefab (Lidar, GPS, Movable Camera children of `chassis_link`; `ImuSensor` on `chassis_link`).
Topics come from the components, so two robots in one scene need different topic names.
`Editor/RobotPrefabs.cs` was the one-off migration that turned the per-scene rover copies into the prefab. Don't run
it for new robots (it refuses if the scene rover is already a prefab). Its `ReplaceWithInstance` is the reusable part:
it swaps an unpacked copy in a scene for a prefab instance, keeps differing settings as overrides (except physics),
relinks scene references and disables duplicate sensors. Use it as a starting point if a robot ever gets copied into
scenes again.

## Importing URDFs
Package `com.unity.robotics.urdf-importer` v0.5.2 (git URL in `Packages/manifest.json`, downloads automatically).
Copy the ROS description package into `Assets/Robots/Descriptions/`, right-click the `.urdf` and choose **Import Robot from Selected URDF
file**. Use the VHACD collider option for exact meshes (chassis and arm). Then add `MotorController` / `ArmController`
and sensors, and save it as (or into) the prefab under `Assets/Robots/`.
