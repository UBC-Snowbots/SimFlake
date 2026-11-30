# SimFlake: notes for Claude (and humans)

Unity simulator for the UBC Snowbots rover. It talks to the ROS 2 **Jazzy** stack in
[RoverFlake2](https://github.com/UBC-Snowbots/RoverFlake2) on **Ubuntu 24.04**.
Claude Code reads this file automatically, so keep it current when the architecture or plan changes.

## Requirements

Hard requirements (don't break these):
- Runs on Ubuntu 24.04 with ROS 2 Jazzy and works with RoverFlake2 (same topics as the real rover where possible).
- Keeps every current feature: GNSS, RGB cameras, IMU, drive control (`/cmd_vel`), URDF prefabs of the arm and chassis,
  task worlds, ArUco markers, lidar, wheel/joint odometry.
- URDFs can still be imported as prefabs with as little work as possible (Unity URDF-Importer, see below).
- Unity assets (Asset Store etc.) can be added and reach everyone else through git. Commit them under `rover_sim/Assets/ThirdParty` (Unity imports packs at the `Assets/` root; move the folder in the editor).

Soft goals:
- Performance and ease of use. A new member should only need to: install Unity Hub, clone SimFlake, run `./setup.sh`,
  add `rover_sim` in Unity Hub and install the Unity version it asks for.
- As few dependencies as possible. Don't add packages or ROS nodes we don't need.

Roadmap (wanted, not started; don't do these unless asked; more in `claude/TODO.md`):
- RGBD camera that mimics the RealSense cameras (color + aligned depth + camera_info, RealSense topic names).
- Standalone executable members can open without Unity: started. A simple title screen exists (pick world + rover,
  see Title screen); still wanted: more settings there, a release/download of the player. `SimFlake > Build Linux Player`
  builds the title + all worlds (Build Settings), `--rosbridge-url`, rosbridge auto-launch works in a player build.
  **Windows and macOS players** build from Linux (see "Windows and macOS players" below); not tested on real hardware yet.

## How it fits together

```
 RoverFlake2 nodes  <-- DDS (any RMW / domain) -->  rosbridge_websocket  <-- WebSocket JSON :9090 -->  Unity (rover_sim)
```

- **ROS connection = rosbridge.** `ros-jazzy-rosbridge-suite` (apt) is the only ROS-side dependency, and nothing gets built.
  The Unity side is our own small client in `rover_sim/Assets/Scripts/Ros/` with no packages or native plugins.
  Unity starts rosbridge automatically when you press Play (if nothing is already on port 9090) and stops it afterwards.
  It also starts `rosbridge_streams` on 9091 for the cameras (else fast `/cmd_vel` starves): see `claude/rosbridge-camera-starvation.md`.
  If Unity was started from a terminal with ROS sourced, rosbridge gets that terminal's environment.
  Otherwise it goes through `bash -i`, i.e. `~/.bashrc`, so `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` match your terminals.
  Either way, if `rover_msgs` isn't on the path yet, the RoverFlake2 workspace's `install/setup.bash` is sourced too (path: Esc >
  ROS > ROVERFLAKE2 WORKSPACE, default `~/RoverFlake2` or `$ROVERFLAKE2_WS`). All of that is `Ros/RosProcess.cs`, shared by
  rosbridge and the nodes started from the menu (`Ros/RosNodeRunner.cs`, stopped when Play stops; players: `--ros-run "<cmd>"`).
- **Why not Ros2ForUnity / ROS-TCP-Connector?** Ros2ForUnity (used before) ships native binaries built per distro.
  It only supports Humble and refuses to run on Jazzy; that was the reason the sim broke. ROS-TCP-Endpoint isn't
  packaged for Jazzy and needs building. rosbridge is maintained, packaged for Jazzy, and doesn't care which RMW or
  domain you use.
- **Bandwidth limits of rosbridge** (measured on a dev laptop, raw `sensor_msgs/Image`): 640x480 @ 30 Hz fine,
  1280x720 about 15 Hz, 1920x1080 about 6 Hz. So raw cameras default to 640x480, and high-res feeds use
  `CompressedCameraCapture` (JPEG, encoded off the main thread). Each camera stream gets its own WebSocket so images
  never delay small messages. If we ever need much more bandwidth (e.g. several RGBD streams), that is when to look
  at a native transport again. Keep the `Ros.Advertise/Subscribe` API so scripts don't care.
- **Unity 2022.3.62f3 LTS**, built-in render pipeline (no URP/HDRP). Unity 6 would also work; we just haven't needed it.
  If you upgrade, change `ProjectSettings/ProjectVersion.txt` through the editor and re-run the checks below.

## Writing sim code

```csharp
using SimFlake.Ros;
var pub = Ros.Advertise<sensor_msgs.msg.Imu>("/imu/data");               // in Start()
pub.Publish(msg);                                                         // any thread; drops if not connected/behind
Ros.Subscribe<geometry_msgs.msg.Twist>("/cmd_vel", msg => { ... });       // callback runs on the main thread
```
- Messages live in `Scripts/Ros/RosMessages.cs` as `[Serializable]` classes whose **field names match the ROS .msg
  exactly** (`header.frame_id`, `linear.x`, ...). Add new types there. Fixed-size arrays must be created at the right
  length. Big `uint8[]` fields implement `IBinaryMessage` (see `Image`). Custom `rover_msgs/...` types work if
  RoverFlake2 is sourced for rosbridge.
- Timestamps: `RosTime.Now()` / `RosTime.Header(frame)` use wall-clock time (no `/clock`, no use_sim_time yet).
- Coordinates (`RosFrames`): Unity world x = east, y = up, z = north. ROS world = ENU. Robot body = FLU.
  Use `RosFrames.UnityToEnu`, `UnityToFlu`, `UnityRotationToEnu`. Unity angular velocities are left-handed: negate
  after converting (see `ImuSensor`).
- Unity rule: a MonoBehaviour's class name must equal its file name, or it can't be attached.
- Scenes reference scripts by the GUID in the `.meta` file. When rewriting a script, keep the file and its `.meta`
  (and serialized field names where possible) so scenes keep their component settings. Never delete `.meta` files.

## Topics (what RoverFlake2 sees)

| Topic | Type | Script |
|---|---|---|
| `/left_wheel_speeds`, `/right_wheel_speeds` (sub) | std_msgs/Float64MultiArray | `MotorController`, DRIVE INPUT = ROVERFLAKE2 (default): stands in for RoverFlake2's `motor_control_node`. data[0] = m/s at the wheel in motor direction (left motors mirrored: `wheel_speed_node` sends -linear + angular), < 0.05 = stop, clamp 3.5, ramp 50 rad/s². Keeps the last speed like the real node (no timeout). `/cmd_vel` then needs `wheel_speed_node` (Esc > ROS) |
| `/drive/feedback` | rover_msgs/DriveFeedback | `MotorController` (ROVERFLAKE2 mode), 1 Hz, motors 0-2 right, 3-5 left, motor direction, m/s and rad |
| `/cmd_vel` (sub) | geometry_msgs/Twist | `MotorController`, DRIVE INPUT = /CMD_VEL DIRECT (bypass, `--drive-input cmdvel`): skid-steer, real m/s and rad/s with `turnSlipFactor`. Wheels stop 0.5 s after the last command, so publish continuously. Arrow keys and benches call this path directly in either mode |
| `/odom` | nav_msgs/Odometry | `MotorController`: wheel odometry, `odom` -> `base_link` |
| `/wheel_joint_states` | sensor_msgs/JointState | `MotorController`: position, velocity, effort = wheel torque (N·m) |
| `/imu/data` | sensor_msgs/Imu | `ImuSensor` (on `chassis_link`) |
| `/gps/fix` | sensor_msgs/NavSatFix | `LocationStuff` (`GPS` child of `chassis_link`): origin 49, -123 (per-scene override); 1 Unity unit = 1 m; +z north |
| `/scan` | sensor_msgs/LaserScan | `HorizontalLidarScanner`: 10 Hz, CCW, +inf = no hit |
| `/camera/image_raw`, `/camera/camera_info` | Image, CameraInfo | `RGBCameraCapture` |
| `/camera/image/compressed` | CompressedImage | `CompressedCameraCapture` |
| `/arm/command` (sub) | rover_msgs/ArmCommand | `ArmController`: same topic/contract as the real arm driver (`arm_commands.h`): 'V' jog deg/s, 'P' position in output revs, 'S', 'Z', 'H', 'G'. NaN = leave that axis alone, index 6 = end effector. No sim_helper needed. Axes are steppers (see Arm) |
| `/arm/sim_command`, `/arm/ee_command/sim` (sub) | Float64MultiArray, Float64 | `ArmController`: legacy sim_helper topics, ignored while `/arm/command` is active |
| `/joint_states`, `/arm/sim_feedback` | JointState, Float64MultiArray | `ArmController` |
| `/astronaut/camera/image_raw`, `/astronaut/camera/camera_info` | Image, CameraInfo | `RGBCameraCapture` on the astronaut's suit camera (640x480 @ 15 Hz, frame `astronaut_camera_link`; a second astronaut gets `/astronaut2/...`) |
| `/chatter` / `/listener` | std_msgs/String | `testnode` (connection test, SampleScene) |

## Folder layout (`rover_sim/Assets`)
```
Robots/        Chassis/ (one prefab per chassis: chassis_2024.prefab, mini_rover.prefab, chassis_2026.prefab), Arm/ (Arm.prefab, Motors/ stepper specs,
               GripperPad material), Descriptions/ (URDF packages),
               Drivetrain/ (Motors/, Wheels/, Grounds/ spec assets, see Drive physics)
Actors/        Characters/ (washed-out pack materials, accessory materials, split space suit helmet: made by AstronautSetup), Items/ (item materials);
               prefab Resources/Actors/Astronaut.prefab, part library Resources/Actors/CharacterParts.asset
Prefabs/Props/ props we place in worlds (ArucoMarker_75cm)
Scenes/        scenes (TaskWorlds/ for competition-style worlds, Tests/DriveTest = drivetrain test bench, SoilYard = soil lanes)
Worlds/        per-world data: Badlands/, UrcSite/Generated/ and ChassisPlayground/Generated/ are builder output (wiped on
               rebuild), UrcSite/Source/ is the processed real-world data the URC site is built from (keep),
               <Scene>/Terrain.asset are hand-made terrains, Skies/ the sky materials
Scripts/       Actors/ (astronaut, hotbar items, footprints), Audio/ (sound model), Ros/ (bridge client), Robot/ (motor/arm control, ChassisBreakage; Arm/ = steppers, breakage; Damage/ = damage model, see `claude/cake/`), Soil/ (deformable ground + wheel-soil model), Sensors/,
               Environment/ (sky, ArUco), Tools/ (cameras, FPS, test node, bench), Editor/ (builders, SimFlakeTools)
Materials/, Shaders/, Resources/   ours
ThirdParty/    Asset Store / downloaded packs, unchanged (HQ Rocks, klen, TerrainSampleAssets, OpenGameArt, ...)
TextMesh Pro/  stays at the root (TMP expects it there)
```
Builders and `SimFlakeTools.PathLoadedAssets()` load some assets by path; grep for `"Assets/` before moving things.
Move assets with their `.meta` (in the editor, or `AssetDatabase.MoveAsset` headless), then run `CheckMissingRefs`.

## Scenes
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

ChassisPlayground's test features (sand rock pit, 0.3/0.6/1.0 m drops, 10/20/30 deg slopes, under `Generated Features`)
and its sunset sky are generated by `Editor/WorldBuilder.cs` + `Editor/SkyBuilder.cs` (menu `SimFlake > World Generation >
Build Playground Features`, or `-executeMethod SimFlake.EditorTools.WorldBuilder.BuildFromCommandLine [-screenshots <dir>]`). Edit the code
and re-run rather than hand-editing those objects; a re-run deletes and rebuilds them. The sky is a procedural shader
(`Shaders/MountainSkybox.shader`, material `Worlds/Skies/SunsetMountains.mat`), so it has no textures. The sun follows the directional light.
Time of day (Sunrise/Midday/Sunset/Night) and weather (Clear/Cloudy) are independent settings on the scene's
`Sky Environment` object (`Scripts/Environment/SkyEnvironment.cs`). Change them in the inspector (also during Play), from
`SimFlake > Environment`, or in a player with `--time-of-day night --weather cloudy`. It drives a runtime copy of the sky
material, the sun/moon light, ambient, fog and reflections. Scenes are saved with the plain material (`SkyBuilder` hooks
scene saving), so don't be surprised the `.mat` doesn't change. Per-time looks are the `Get(TimeOfDay)` table; per-scene
looks (mountain colours) live in the material. `SkyBuilder.SetUpScenesFromCommandLine [-screenshots <dir>]` adds it
to ChassisPlayground and BadlandsTraversal and renders every combination.
The `SimFlake` menu has submenus: `World Generation` (world/feature builders), `Environment` (sky, time of day, weather),
then build/test tools at the top level. Put new `[MenuItem]`s in the matching submenu (priorities 100s / 200s / 300s).
New files in `Assets/` only show up in an open editor after it refreshes (focus the window, or Ctrl+R).

`TaskWorlds/BadlandsTraversal` is a URC/CIRC-style traversal world with a mini_rover instance and a `FreeFlyCamera` for looking
around (right-drag + WASD/QE). The map is 3x3 terrain tiles of 500 m (1.5 km). Only the centre tile (-250..250) is
detailed; the outer tiles are coarse and rise into mountains at the edge. Contents: control station + rover start box at
(-20, -191); a 12 m escarpment with three ways up (west ramp ~15 deg, slot canyon ~4 m wide with rubble, the builder logs the narrowest gap, east talus ~22 deg + boulders);
a dry wash with 2 m banks and two fords; hoodoo field, boulder field, three buttes, a 3.5 m ledge band, a crater, dunes,
a dirt track (the long safe route) and ArUco posts. It's all generated by `Editor/BadlandsBuilder.cs` from one height
function and the layout constants at the top (menu `SimFlake > World Generation > Build Badlands Traversal World`, or
`-executeMethod SimFlake.EditorTools.BadlandsBuilder.BuildFromCommandLine [-screenshots <dir>]`, ~15 s, needs a GPU
for screenshots; it logs slope/height checks). Re-running rebuilds `Generated World` and `Assets/Worlds/Badlands` but
keeps anything else in the scene. Waypoint GNSS coordinates are written to `Worlds/Badlands/waypoints.csv`.
Tinted ground textures come from `tools/make_badlands_textures.py` (committed output in `Worlds/BadlandsTextures`).
Cliffs are terrain steps covered by generated strata wall meshes (the heightmap alone smears texture down a cliff).
Ramps (west ramp, east talus, the ledge band's ramp) are notches: sharp cut sides where they sink into the plateau, a wide
debris fan where they stand out below the cliff (`WithRamp`). Each cliff face is one mesh (`CliffPath`) that wraps into
every notch and the slot canyon and runs to the map edge; any terrain step without a face shows smeared texture.
Waypoint ArUco posts are linked instances of `Prefabs/Props/ArucoMarker_75cm.prefab` (`TripleAruco.id` set per
waypoint; marker textures only appear in Play mode). The builder places them by the bottom of the prefab's `Post` child.
Shrubs are terrain trees with capsule colliders (they block the rover and show on lidar); grass has no collision.
A rebuild rewrites ~40 MB of generated assets with new GUIDs, so commit rebuilds sparingly.
The centre terrain is soil (ruts, sinkage: see Soil model). A rebuild drops that: run `SimFlake > Soil > Add Soil To Badlands`
(`SoilYardBuilder.AddSoilToBadlands`) afterwards.

**URC rules** (where the PDF is, a summary of every mission, the astronaut tasks and command methods, what the sim models and
what it doesn't, notes for the playable astronaut): **`claude/urc-rules.md`**. Read it before building anything task-related.

`TaskWorlds/UrcAutonomySite` is the real place: the Utah state-owned square mile north of MDRS that the URC 2027 rules
(1.e.xiii) name for the Autonomy Mission's route-finding sub-mission (38.411N -110.786E to 38.425N -110.768E), built from
public data by `Editor/UrcSiteBuilder.cs` (menu `SimFlake > World Generation > Build URC Autonomy Site`, or `-executeMethod
SimFlake.EditorTools.UrcSiteBuilder.BuildFromCommandLine [-screenshots <dir>]`, ~6 s + import; it logs its checks).
- **Frame:** x = east, z = north, metres from the centre of the square mile (38.418, -110.777 = UTM 12N 519467 E 4252218 N;
  grid north, 0.14 deg off true north). y = elevation - 1375 m. `UrcSiteBuilder.LatLon(x, z)` gives the real coordinates.
- **Real:** ground shape = USGS 3DEP 1 m lidar, unchanged (2048 m square, 2 x 2 terrains of 1025 samples; checked against the
  file to 1.5 mm). Ground colour = NAIP aerial photo with sun shading, shadows and shrubs removed, drawn by
  `Shaders/SiteTerrain` (terrain layers are grey detail textures, `albedo = layers * 2 * ground colour`; in Play
  `SoilRenderer` passes the same map to the soil shaders). ~98,000 shrubs and ~5,000 boulders stand where the photo shows
  them (shrubs wider than ~1 m have colliders). Backdrop = 16 km of 16 m DEM + Sentinel-2 colour, no collider.
- **Our own assets (no ThirdParty packs in this world):** `python3 -s tools/urc_site/make_assets.py [shrubs]` draws the
  textures into `Source/Layers` and `Source/Props` (~1.5 min; `shrubs` alone 4 s): a seamless detail + normal texture per soil
  (crusted silt, rippled sand, popcorn bentonite, lag gravel, angular talus, bedded sandstone), the boulder rock texture and
  the shrub card atlas. `Environment/UrcSiteProps.cs` (runtime code: the title screen uses it too) makes the meshes at build time: seven shrub kinds (shadscale x 3, mat
  saltbush, Mormon tea, bunch grass, dead shrub; ~25 triangles of cut-out cards each, shader `SimFlake/DesertShrub`) and 14
  sandstone blocks (bedding-parallel slabs with fracture faces, convex colliders). Real in them: the colours of ground and
  rock (measured in the photo, `site.json` / `Props/palette.csv`; each boulder takes the measured colour nearest to the ground
  under it) and where each shrub and boulder stands. Not real: the close-up patterns (a 0.6 m photo can't show them; they are
  modelled on how these surfaces look) and which species a shrub is (chosen by soil and size: mat saltbush on clay, grass and
  small plants where the photo's blob is small). Pictures: `tools/urc_site/previews/assets_*.jpg`.
- **Interpreted, not measured:** the soil map (`Source/soil_classes.png`, one of six per 1 m cell; rules in
  `tools/urc_site/process_data.py`: sandstone = slope > 38 deg, talus = 24-38 deg or below a ledge, wash sand = drainage lines
  from flow accumulation, bentonite = shrub-free coloured or sloping ground, gravel = convex crests and gully beds, hardpack =
  the rest). Layer names pick the `GroundSpec` (`SoilSetup.ForLayer`). Picture: `tools/urc_site/previews/preview_soil.jpg`.
- **Ground under 1 m (judgment, the lidar can't show it):** table `UrcSiteBuilder.GroundTable`, one row per soil class.
  - *Relief:* the site has its own `GroundSpec`s (`Grounds/Mdrs_*.asset`, copies of the Utah ones; an existing asset is kept,
    so tune in the inspector or delete it to get the table's values back) with `roughnessCoarse` 40-160 mm peak = 1-4 cm RMS
    (the relief map's RMS is a quarter of its peak; the old 10-15 mm did nothing measurable). Anchor: profile roughness of
    desert surfaces (Greeley et al., Death Valley: 0.5-1.5 cm RMS at particle scale, 4-6 cm on bouldery fans).
  - *Stones:* `Scripts/Environment/StoneField.cs` (object `Stones` under `Generated World`). Stones exist only within 9 m
    (5-15 cm) / 25 m (bigger) of the rovers and the main camera, are worked out from position + seed (same every run, nothing
    in the scene file), and pushed loose stones stay where they ended up. Numbers and sizes follow the Mars rock
    size-frequency law (Golombek & Rapp 1997: area covered by rocks >= D is `k exp(-q D)`, `q = 1.79 + 0.152 / k`) with the
    rock abundance `k` and the largest stone per soil: hardpack 2 % / 12 cm (1.4 stones per m2), wash 3 % / 20 cm, clay 1 % /
    12 cm, lag gravel 10 % / 15 cm, talus 20 % / 50 cm (7 per m2 + 1.6 bigger), sandstone 8 % / 40 cm. 30-60 % lie loose
    (`LooseStone`: kinematic until touched, then a Rigidbody, 2300 kg/m3); the rest are embedded (fixed, 30-65 % buried).
    No stones in the start lane and at task points (`clearZones`). Player flags: `--no-stones`, `--stone-abundance 2`,
    `--stone-loose-scale 0` (no loose stones; 2 = twice the loose share), `--stones-physx` (all stones PhysX, as before any of
    the below), `--no-rock-rays` (taller stones and boulders PhysX), `--no-stone-sinking` (stones never pressed into the soil).
  - *Tyre model against stones* (on soil; `StoneField.stampInSoil`, `rockRays`): wheels meet every stone and boulder through the
    tyre model (rubber, tread, patch) instead of the rigid PhysX sphere. Such colliders go on layer `SoilStone`, which the wheels'
    layer `RoverWheel` ignores (layer matrix; `DriveWheel.Awake` puts its colliders there); chassis, lidar, cameras, the astronaut
    and loose stones still collide with them. Soil Off = every stone and boulder back on Default (PhysX). Two ways in:
    - *Stamped into the grid:* stones up to `stampMaxHeight` (5 cm out of the ground) and at least 3 soil cells across. The cells
      under it take the height of its own collider (one ray straight down per cell, `SoilField.StampRock`: wheels meet exactly the
      shape the lidar and cameras see), with yield pressure `SoilField.RockYield` (5 MPa: not pressed, dug, slumped or covered
      with spoil by the tyre) and a rock id (`Tile.rid`). Soil is banked round it over 2 cm (`RockRimWidth`, at least 2 cells). How
      it fits: `SoilField.IRockSource` (StoneField answers `Overlapping` when a tile is created) + `SoilField.AddRock` for tiles
      that already exist; `SoilWorld.Rocks` keeps the source across quality changes, `StoneField.Restamp` decides again when the
      grid is rebuilt. The renderer draws soil under a stamped stone at its own level, not raised (the collider is a convex hull
      and would poke through a concave mesh). Tile creation and `SoilBegin` run on the main thread (only `Compute` is parallel),
      so the raycasts are safe there. An element on a rock cell reads the rock's top as it is now (not its remembered soil level).
    - *Rays* (`WheelSoilModel.CastRays`): every static (or kinematic) collider near a tyre that is not a terrain, a robot or a
      moving body: taller stones, stones under 3 cells, boulders, steps, ramps, props, shrubs, in any scene, with or without
      soil (see Drive physics). `DriveWheel.GatherRayColliders` finds them (OverlapSphere each step, main thread) and has the
      wheel's colliders ignore each one once (`Physics.IgnoreCollision`; layer `SoilStone` and, on soil, `LooseStone` are
      ignored by the layer matrix). Per tread element one ray from the axle along its radius (only rows that can reach the
      collider: for convex ones a cone round its closest point, else its bounds), at any angle, so a face in front of the
      wheel pushes back too (the grid only feels steps up to ~0.8 x wheel radius); plus 2 x 8 rays along the axle for the
      tyre's flat sides (a spring with damping and rubber friction). An element takes whichever of soil and rock presses
      harder. Grip on a collider = its PhysicMaterial's static friction x the tyre's `gripScale` (no material: 0.8, rubber on dry
      sandstone; the wheel's own PhysicMaterial is a PhysX setting and not used, as on soil); shear give 2 mm (the rubber's).
      Stones in the grid grip 0.8 too. The URC stones and boulders use `Materials/Rock.physicMaterial` (0.8 / 0.7; they had
      CustomDirt) with GroundSpec `Rock`. Flags: `--no-tyre-rays` (PhysX for every collider, as before),
      `--tyre-collider-grip 1.3` (scale the grip on colliders, experiments).
    - *Pressed into the soil* (`SoilField.SettleRocks`, after all wheels each step): a stone the wheels push down sinks as a
      rigid footing by Bekker's law for its footprint (`p = (kc/b + kphi) z^n`, b = its width, p = push + weight over its
      footprint), once p passes what its soil has carried (crust, earlier pushes). The push eases off as the stone gives way
      (tyre + series spring stiffness), so it sinks to where the two balance, not to what the peak force would need (sinking to
      the full peak made the wheel hop). Stamped stones take their cells down and heap the displaced soil round them
      (1 - compaction); the stone object moves down (`IRockSource.Sunk`); StoneField remembers depth and carried pressure when the
      patch is dropped. Rig, 80 mm stone 35 mm out, chassis_2024 wheel at 57 N: wash sand 10-17 mm in (all presets), bentonite
      3-11, gravel lag 0.4-3, hardpack 0 (its 60 kPa crust carries it).
    - *Loose stones* at rest (kinematic) are in the tyre model too (stamped or rays) and get pressed in the same way. When a wheel
      pushes one sideways harder than it is held (friction tan phi x (push down + weight) + passive soil pressure on its buried
      depth), it comes free (`IRockSource.Freed`): taken out of the grid leaving its dent (`SoilField.Unstamp`: cells back to
      what they were, minus how far it was pressed in), a Rigidbody on `LooseStone`. On soil the wheels' colliders ignore loose
      stones too (`StoneField.WheelsMeetLooseStones` sets the layer matrix at runtime): the tread shoves it through the rays as
      a velocity change (`WheelSoilModel.ShoveLooseRocks`: at most the tread's closing speed + 0.1 m/s, never more than the
      force over the step: an explicit force from a contact tuned for a 0.9 kg wheel would fling a 0.1 kg stone). Once asleep
      and no wheel is next to it, it goes back into the soil (`StoneField.FixedUpdate`, "back at rest" in the log).
      Something else touching it (chassis, another stone) wakes it as before (`LooseStone`, it leaves the grid).
  - *Loose stones on the visible ground:* a free loose stone is a Rigidbody. The terrain collider is the plain terrain,
    up to ~10 cm off the relief you see, so a woken stone used to pop out of the ground right under the wheel (that, not the
    rigid hit itself, was most of the 30-90 m/s2 peaks) or sink into it. On soil, loose stones (layer `LooseStone`) now rest
    on a 10 x 10 m heightfield of the visible surface (terrain + relief, 4 cm samples, `StoneField.UpdateGround`). It is on layer
    `StoneGround`, which collides with loose stones only (layer matrix), is computed on a worker thread, and is moved when the
    rover is 2.5 m from its centre (applying it costs ~7 ms on the main thread). A woken stone inside it ignores the terrain
    colliders; outside it (kicked far, left behind) it goes back to them. Either way it is lifted onto the new ground if it
    would start under it, and one that falls > 1 m under the ground is put back (logs a warning). Ruts and stamped stones are
    not in that heightfield: a loose stone rests on the undisturbed relief (up to ~2 cm off a rut floor). Soil Off = the terrain
    collider as before. Kicked stones sit within 1 mm of the visible surface (`PlayShots` logs `stones: ... lowest point vs soil
    surface`, for stones not in the tyre model).
  - *Measured* (chassis_24, 1 m/s for 20 s, `PlayShots`, flats = default start `--play-shots-heading 135`, ridge =
    `--play-shots-at -301,258 --play-shots-heading 45`; vertical acceleration RMS / peak in m/s2, body rocking RMS in deg/s).
    Peaks scatter between runs (same build, same flags): compare several runs, not one. The ridge run ends heading either
    ~30 or ~52 deg (stalls on the talus toe; both happen in every configuration): compare like with like. `PlayShots` logs
    where the biggest jolt was and what each wheel touched (`biggest jolt at ...`), and the soil model's cost per step.
    | run | flats | ridge |
    |---|---|---|
    | smooth (`--no-stones --soil-relief 0`) | 0.73 / 4.5, 4.6, 0.97 m/s | 1.06 / 5.3, 3.6, 0.87 m/s |
    | relief, no stones (`--no-stones`) | 1.01 / 6.1, 10.7, 0.95 m/s | |
    | before (all stones PhysX, loose ones popping out of the collider; 3 runs) | 1.76-2.74 / 29-86, 12 | 2.07 / 24.7, 17.6, 0.78 m/s |
    | stamped + loose stones on the visible ground (3 runs) | 1.21-1.50 / 10.6-11.3, 12, 0.95 m/s | 1.69 / 7-8, 17.4, 0.84 m/s |
    | + rays, sinking, loose stones in the tyre model (rock grip = soil's) | 1.27 / 8.7, 12, 0.95 m/s | 1.58 / 8.9, 17.0, 0.82 m/s (52 deg); 2.55 / 28.8 (30 deg path: the jolt is on soil at the talus toe, no stone near) |
    | **now** (+ rock grip 0.8, every collider by rays) | 1.51 / 16.0 (`--tyre-collider-grip 0.65`: 1.26 / 14.0) | 1.64 / 7.4, 0.84 m/s |
    | stamped, loose stones still on the terrain collider (intermediate) | 1.56 / 28.6, 12.4 | 1.66 / 15.0, 17.1 |
    | no loose stones, stamped (`--stone-loose-scale 0`) | 1.23 / 6.8 | |
    Wash sand, 3x stones (`--play-shots-at -622,588 --play-shots-heading 180 --stone-abundance 3`, 2 runs each, peaks are one
    10 cm loose stone near the start): now 2.46-3.70 / 33 (one run stuck in a grass clump); `--no-stone-sinking` 3.05-3.17 / 32-34;
    `--no-rock-rays` 2.65-2.70 / 24-28. ~10-14 stones pressed in per run (10-13 mm each), 6-11 loose ones pushed out.
    Soil model cost 0.50 ms per physics step for 6 wheels at High (rays included; ~0.03 ms more than without the rock lookup).
    Earlier, 12 s drives: smooth -> PhysX stones = 0.7 -> 1.8 RMS, 4.5 -> 13 deg/s; straight at the T1 ridge from the
    south-west it stalls on the talus toe after ~19 m either way (0.48 -> 0.41 m/s, climbs 1.5 -> 0.7 m).
    Tried and dropped: capping the impulse of wheel-stone PhysX contacts at a tyre spring (k x depth, contact modification,
    `Physics.ContactModifyEvent`): no better over 3 runs (peaks 11-21 vs 11). Also tried: moving
    stone-terrain contacts onto the relief by contact modification (shifting the separation): PhysX makes no contacts within
    the contact offset against a heightfield and does not push a stone out of a shifted deep penetration, and where the relief
    is below the collider stones fell through. Hence the separate heightfield. Freed loose stones first kept the PhysX contact
    with the wheels (a 508 N single-step hit), then got a push of up to 1 m/s when freed (the wheel on it dropped: 15 m/s2):
    both gone.
  - *Wheel rig* (`WheelRig ... -stone 0.1 [-stone-height 0.04] [-stone-shape sphere|box] [-speeds 0.3,1] [-wheel-mass 0.9]
    [-stone-mode ray] [-stone-fixed] [-stone-trace x.csv]`, one stone 1 m ahead, stamped or met by rays, pressed into the soil
    unless `-stone-fixed`; the wheel is held at constant forward speed, free up and down; it logs how far the stone was pressed in).
    Fixed stone: at 0.3 m/s the hub rises the stone's height + the sinkage it had, no hop, peak force 2.5-3.5 x load; at 1 m/s
    it flies (sand: hub 106 mm up for a 35 mm stone, airborne 260 ms). That is the geometry: held at speed, a rigid wheel meeting
    a 4 cm step at 67 deg would leave at 2.4 m/s and fly ~28 cm. Pressed into sand: 34 mm, 75 ms, peak 4.5 x load instead of 6.3.
    Rays and stamping agree within ~10 % on the same stone; on a 90 mm stone (too tall to stamp) rays give 2.4 x load peak and
    5 ms airborne vs the grid's 4.2 x and 45 ms. Low, High and Ultra agree (10-17 mm pressed in, hub rise 28-41 mm).
    Use `-wheel-mass` = the real wheel (0.9 for chassis_2024): the rig's default 0.3 kg makes chassis_2024 bounce ~1 cm on flat sand.
  - *Limits:* stones are rigid footings: they sink straight down (no tilting, no rolling under the wheel while in the soil), a
    stone met by rays leaves no imprint round it, and a freed one leaves its dent but the soil it pushes along is not moved.
    Rills and vehicle ruts are not modelled as channels
    (they'd need a direction field in the relief shader): clay slopes only get high roughness. Shrubs and boulders stand on
    the plain terrain, so they can sit a few cm off the displaced surface. Shrubs (and grass clumps with colliders) are still PhysX.
- **Made up:** the task layout (URC publishes targets at the competition), following the rules (which rule each item is for:
  `claude/urc-rules.md`): C2 + start gate on the real URC staging area (vehicle tracks in the photo), mission start on flat
  ground, static astronaut figure, rock pick hammer (Rigidbody), drone pad, T1 on a clay ridge 420 m away (+16 m; 26-30 deg from most sides, 22 deg straight in from the
  south-west, 17 deg by the easiest winding route), T2 behind it without radio line of sight to the C2 mast. Also rocks
  under ~1 m (see above). Change the constants at the top of the builder and rebuild.
  Points are in `Worlds/UrcSite/waypoints.csv` (sim GNSS and true coordinates).
- **Rovers:** `chassis_24` (active) and a mini_rover (inactive: same topics) start behind the gate. Their `LocationStuff`
  origin is the real position of that spot, so `/gps/fix` reports real URC coordinates (flat-earth from the start: < 1.5 m off
  the true grid inside the task area). The rovers, camera and anything else outside `Generated World` survive a rebuild.
- **Data pipeline** (only to change the area or the rules; outputs are committed): `python3 -s tools/urc_site/fetch_data.py
  <raw dir>` downloads the DEM (USGS ImageServer) and imagery (Planetary Computer; the USGS NAIP server timed out), then
  `python3 -s tools/urc_site/process_data.py <raw dir>` (~30 s) writes `Worlds/UrcSite/Source`. `-s` because a pip numpy 2 in
  `~/.local` breaks the system OpenCV. Then rebuild the world.
- **Sizes:** generated assets 31 MB, scene 17 MB (5,000 boulder instances), source 24 MB. Splat maps are 2 m per texel because
  terrain assets are stored as text. A rebuild changes GUIDs: commit rebuilds sparingly.
- **Not done:** cliffs are as smooth as a 1 m DEM makes them (no overhangs); soil has not been checked against the ground.
  Rules-related gaps (astronaut doesn't move or take commands, no LED, other missions' scenes): `claude/urc-rules.md`.

## Title screen
`Scenes/TitleScreen` is build index 0 (Build Settings: the title, then UrcAutonomySite, ChassisPlayground, BadlandsTraversal,
WaypointTask, SoilYard, ArmScene, SampleScene; `TitleScreenBuilder.Worlds`). The rover waits in the bed of a pickup at a desert
staging area at sunset, tailgate down (waiting for task setup), with a pop-up canopy, table, laptop, cones, cooler.
- `Editor/TitleScreenBuilder.cs` (`SimFlake > World Generation > Build Title Screen`, or `-executeMethod
  SimFlake.EditorTools.TitleScreenBuilder.BuildFromCommandLine`, ~10 s): scene (ground with the URC hardpack texture, desert mesa
  sky via `SkyBuilder.Desert`, camera framing), materials as assets in `Worlds/TitleScreen/Materials` (rewritten from
  `TitleScreen.Specs` on every build), and the project's Build Settings. Framing constants at the bottom of the builder.
- `Tools/TitleScreen.cs` (in the scene) builds the truck (`Environment/PickupTruck.cs`: the team's deep blue Chevy Colorado,
  crew cab short box, from its size and shape with no badges and a made-up BC plate "SNOWBOT": extruded side profile with wheel
  arches, open bed with wheel wells, tailgate down on cables, chrome step bumper, hitch receiver (its small hitch accessory is
  an easter egg: hold the mouse on the hitch receiver ~1 s and a "CERTIFY TRUCK?" tooltip slowly fades in by the cursor, a click hangs the
  truck nuts on (`TitleScreen.Certify`, `PickupTruck.AddHitchToy`; jiggle physics: a damped pendulum on the pin nudged by a breeze, each lobe a
  soft body on a spring shaken by the swing, squash and stretch; a click on them once certified pokes them, `TitleScreen.Poke`/`Jiggle`; stays for the session, `TitleScreen.TruckCertified`;
  `hitchAccessory` = on from the start), third brake light; visual only, no colliders) and props at run time,
  including the team's comms station ("death ray", from a field camp photo: white 620 mm dish on an aluminium speaker-stand
  tripod with the grey radio enclosure on its pole, a black antenna stand with an omni, battery case, orange extension cord;
  `TitleScreen.CommsSpot` / `MastSpot`, between the menu panel and the cab) and scenery (`BuildScenery`: `UrcSiteProps` shrubs out to
  150 m, pebbles in three colours over the ground in view (only those >= ~4 px), cobbles, a few boulders; seeded, merged into one mesh
  per material, ~730k vertices; materials `Shrub`, `Stone_*` made by the builder),
  on ground shaped by `TitleScreen.GroundHeight` (truck space): flat in the camp ellipse, gently rolling outside it, a terraced, gullied
  badlands mound ~90 m behind the truck (like the one behind the team's camp) and further ridges (`Mound`). The scene file keeps a flat
  plane; `BuildGround` swaps its mesh at run time (800 m grid, 0.4 m spacing in the middle, ~7 m at the fogged edge),
  and shows a still copy of the chosen catalog rover in the bed (its meshes only: no physics, scripts or ROS; renderers on
  cameras and text are left out), facing out over the tailgate. The camera sways a few degrees.
- The menu is SimMenu's title page (`Tools/SimMenuTitle.cs`, same look as the Esc menu; Esc menu, keyboard drive and camera
  keys are off there): WORLD (every scene in the build but the title; default UrcAutonomySite), ROVER (catalog; **default
  CHASSIS 2026**, `TitleScreen.DefaultRover`), CONFIGURATION (NONE / ARM / ROVER LAB, like the Esc menu's: what the rover can't
  carry is greyed out, the rover lab isn't modelled yet; the arm shows on the rover in the truck), TIME OF DAY (random at start-up or
  `--time-of-day`, then kept for the session; `TitleScreen.ChosenTime`, live on the title; START hands it to the world through
  `SkyEnvironment.Pending`, which the world's sky takes in Awake; WaypointTask and SampleScene have no sky), START (or Enter), QUIT.
  At night the truck's headlights, taillights, cab cargo lamp and bed-rail LED strips, a work light on a stand behind the tailgate
  (aimed at the rover) and a lantern under the canopy come on (`BuildNightLights`; lamp materials are runtime copies).
  START loads the world in the follow camera and `PendingRoverSwap` swaps the world's rover for the chosen kind a frame after it
  loads (so its GPS frame carries over: real URC coordinates on the site), then mounts the configuration (`RoverPayload.Apply`). Worlds opened directly in the editor keep their own rover.
- Skipped in automated runs: `-batchmode` or any test flag (`--play-shots`, `--audio-record`, `--sim-menu-shots`, ...) loads the
  first world (or `--audio-scene`), `--world <Scene> [--rover chassis2026|chassis2024|mini]` loads that world. Tools that start
  themselves on the first scene (PlayShots, AudioRecorder, ArmTestRunner) wait for the world (`TitleScreen.DeferIfTitle`) and
  for the rover swap. The Esc menu's world list includes TitleScreen (back to the title).
- Pictures + a start test: `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --title-shots <dir>` (windowed):
  the title, each rover in the truck, each time of day (`title_time_*.png`), a poke of the certified
  accessory (`title_jiggle.png`, log `[TitleShots] jiggle: ...` peak swing / lobe wobble), then START into the first world at night (log
  `[TitleShots] started ..., rover ..., time of day Night (picked Night)`).

## Performance
Measured 2026-11-29 on the URC site (RTX 3060, 2560x1440): **main-thread bound** (main ~84 %, render thread 28 %, GPU 38 %), so
CPU-side work per frame matters more than GPU settings. Plan and open items: `claude/perf-plan.md`.
- **F7 = performance HUD** (`Tools/PerfHud.cs`, creates itself): fps, frame ms p50/p95/max, `FrameTimingManager` main / render / GPU
  (Player Settings > Frame Timing Stats is on for this), physics steps per frame, soil ms per step. `--perf-log <file.csv>`: one row per second.
- **Sensor cameras render only while a ROS node subscribes** to their image topic (`Ros/RosTopicWatch.cs`: asks `/rosapi/subscribers`
  every ~2 s; `rosapi_node` is started next to rosbridge; no answer = render as before). Esc > CAMERA > RENDER WHEN = ALWAYS for the old way.
- **ROCK DETAIL** (Esc > CAMERA, `Environment/RenderDetail.cs`): runtime LODGroups on the URC boulders, culled below a share of the
  screen height (default 0.4 %, FULL = never). Drawing only: colliders and lidar unchanged.
- **RUT DETAIL / RUT DISTANCE** (Esc > SOIL, `SoilRenderer.TessellationScale`, `TessellationDistanceOverride`): tessellation triangle size
  and distance, live, no physics effect.
- Loose stones' visible-ground heightfield (`StoneField.UpdateGround`, ~7 ms to apply) is only built and moved while a loose stone is awake.
- **SHRUB DETAIL** (Esc > CAMERA, `RenderDetail.ShrubCullScreenSize`, default 1 %): player builds give the terrain tree prototypes runtime
  copies with an LODGroup (the TerrainData asset is never touched; the editor keeps the scene's look). Colliders are the prototypes' own.
- **TYRE RAYS** (Esc > SOIL, `SoilWorld.RayRowsAcross`, 0 = all): tread rows across the tyre that ray-cast against colliders; skipped rows
  copy the nearest cast row. **STONES AROUND CAMERA** (`StoneField.CameraRadiusScale`): rovers always keep full stone radii.
- **`--perf-bench <out.csv>`** (`Tools/PerfBench.cs`, windowed, with graphics; add `--no-audio --rosbridge-url ws://192.0.2.1:9` so it stays off
  your ROS graph): drives 1 m/s and runs configs (soil off/low/high, rock cull, camera gating, shadows off, trees 150 m) for 8 s each,
  vsync off, one CSV row + `[PerfBench]` line each. GPU time is n/a on OpenGL. Restore `~/.config/unity3d/.../prefs` after windowed runs.
- First bench (URC site, 1280x720, vsync on so frames sat at 165 Hz; main-thread ms per frame): soil Off 2.3 / Low 3.2 / High 5.3;
  boulder culling off 6.1 vs on 5.1. Uncapped rerun (same build, ms per frame, ~5.1-5.7 at baseline: run-to-run noise ~0.5 ms, so
  only trust differences above ~1 ms): soil Off 4.9 (205 fps) / Low 5.2 / High 6.7; shadows off 4.8 (208 fps); boulder cull 0 vs 0.4 %
  no clear difference in this view. Soil and shadows are the two knobs worth ~1-2 ms; the sim runs 150-200 fps at 1280x720 on the RTX 3060.
- The sound synth is skipped for muted / zero-volume sources (the offline recorder still renders everything).

## Local saves
`Scripts/Saves/LocalSaves.cs`: named saves on this computer for anything the sim lets people keep. One folder per kind
(`LocalSaves.Characters` = `characters` so far), one JSON file per save, in `~/.config/unity3d/DefaultCompany/rover_sim/saves/<kind>/`
(`--save-dir <dir>` for tests). Each file is an `Envelope<T>`: `format` "simflake-save", `kind`, `name`, `version` (per kind: bump it when
the data class changes in a way old files can't follow), `saved` (UTC), `app`, then `data` (the [Serializable] class through JsonUtility),
readable and editable by hand, so people can copy saves to each other. API: `Save<T>(kind, name, data)`, `Load<T>`, `List(kind)` (newest
first, cached until that kind changes; `Changed` event), `Find`, `Exists`, `Delete`. File names are the save name with unsafe
characters as `_`; writes go to a `.tmp` first. New kinds of save: a kind name + a data class, no changes here. A shared or online store
later only has to replace this class. `CharacterLook`'s `character.json` (the look being worn) is separate: it is the auto-save.

## In-game menu and cameras
`Scripts/Tools/SimMenu.cs`: **Esc** in Play / a player opens a menu with seven tabs plus ADVANCED (the last, CHARACTER, is the character creator: see Actors). Tab switches to the astronaut (see Actors). CONTROLS lists every hotkey except the menu's own
(Esc, Q/E) and greys out the ones the scene lacks; add new hotkeys to `SimMenu.Hotkeys()`. CAMERA has free/follow camera, Unity quality level, AA,
shadows, terrain detail, frame cap and the rover cameras' ROS resolution/rate/JPEG. SOIL has quality, ruts and soil ms/step. ROVER AND WORLD swaps the rover (ROVER > MODEL), shows the arm, has an ENVIRONMENT section
(the scene's `SkyEnvironment` time of day and weather, no hotkeys on purpose) and loads another scene of the build. ROS (`Tools/SimMenuRos.cs`)
has DRIVE INPUT (RoverFlake2 wheel speeds vs /cmd_vel direct, see Topics), the RoverFlake2 workspace path, START/STOP for preset nodes
(`RosNodeRunner.Presets`: wheel_speed_node, joy_linux_node / joy_node (exclusive: `Preset.group`; two drivers on /joy double the rate and mix two axis layouts), drive_control_node, joy_arm_control, rviz2), a field to run any command,
and each node's last output lines. Commands that need a terminal (teleop_twist_keyboard) don't work there. The joy presets are rate-capped
(~20 Hz: `coalesce_interval` 50 ms + `autorepeat_rate` 20): joy_linux's default publishes on every stick event (~1 kHz), the chain
triples it, rosbridge falls behind and the rover replays old commands ("phantom" driving; claude/rosbridge-camera-starvation.md, "Joysticks").
`MotorController` only subscribes to the current DRIVE INPUT's topics, and `Ros` unsubscribes on rosbridge when a topic's last local subscriber goes.
AUDIO (`Tools/SimMenuAudio.cs`) has master volume, mute and a volume per part of the sound model (see Sound model).
  Before loading a scene it calls `RosConnection.ResetForSceneChange()`: subscriptions and camera sockets belong to the old scene's
  objects, but the connection is `DontDestroyOnLoad`. rosbridge stays up. Scenes load by build index, so list them in the build.
- Rover swap (`Scripts/Robot/RoverCatalog.cs`): the list is `Resources/RoverCatalog.asset` (label + prefab; being in Resources puts
  both prefabs in every build). A scene rover is matched to an entry by its `DriveWheel.wheel` spec. The new rover goes where the old
  one's moving body was (same heading, 5 cm above the ground under it); the old one is destroyed. It uses the scene's own copy of
  that rover if there is one (copied at scene load, before anything moves, so per-scene overrides survive), else the prefab.
  `/gps/fix` continues in the old rover's frame (`LocationStuff.ContinueFrameOf`), `/odom` restarts at zero. The old rover's
  subscriptions are dropped and its camera sockets closed (`RosPublisher.Close`). Scene objects pointing into the old rover
  (`CameraOrbit`, `RGBCameraObject`, `CameraSwapper`, `SoilRenderer`, `StoneField`) are pointed at the same-named part of the new one.
  `--sim-menu-shots` also swaps to every rover and back (`rover_*.png`).
- It creates itself after the scene loads (`RuntimeInitializeOnLoadMethod`), so scenes need nothing, and it doesn't run in
  `-batchmode` (benches, PlayShots and the soil demo are unaffected). Settings are runtime only. In the editor,
  QualitySettings changes are undone when Play stops, because Unity would otherwise keep them in ProjectSettings.
- **ADVANCED** (button right of the tabs, `Tools/SimMenuAdvanced.cs`, a `partial` of SimMenu): MOTORS (`DriveMotorSpec` + derived top
  speed/torque, per-wheel thermal/rolling resistance), WHEELS & TYRES (`WheelSpec`, tread PhysicMaterial, wheel mass), ROVER BODY (every
  body's mass, `MotorController` turnSlipFactor/geometry/timeout, rocker differential, suspension friction/damping, solver iterations),
  SOIL (`SoilWorld` knobs, every `GroundSpec` + its PhysicMaterial, "clear ruts + apply"), PHYSICS (time scale, physics step, gravity).
  Nothing is saved: spec assets, PhysicMaterials and global physics settings are put back in `OnApplicationQuit` (so in the editor
  a test never changes the project), components reset with Play mode. Spec knobs come from the fields by reflection ([Header] =
  sub-heading, [Tooltip] shown on hover, [Range] = slider), so new spec fields appear without menu changes; fields only used at
  setup (wheel radius, collider shape, motor inertia) are read-only. Tyre changes rebuild the tyre model (`DriveWheel.ReconfigureSoil`).
  `--sim-menu-shots` saves each page and checks that doubling the motor supply voltage doubles top speed and RESET ALL undoes it.
- **Arrow keys drive the rover** (on by default; toggle, speed 0.5 m/s and turn rate 0.8 rad/s in CONTROLS > KEYBOARD DRIVE, Shift = x2).
  For quick tests without ROS. `SimMenu.KeyboardDrive` calls `MotorController.CmdVelCallback` only while a key is held (+ one stop
  on release), so ROS `/cmd_vel` still works. It drives the followed / selected rover. `CameraOrbit` (SampleScene) ignores the arrows while it is on.
  `--sim-menu-shots` drives 3 s forward + 2 s left through the same path and logs the distance and turn.
- **V** toggles `FollowCamera` (third person, on the MainCamera: RMB orbit, scroll zoom, R behind the rover, T next rover).
  Off = `FreeFlyCamera`, which gets added if the scene had none. Camera scripts ignore input while `SimMenu.IsOpen`.
- Look: original "field PDA" style, drawn with IMGUI. Textures are generated in code, so there are no image assets.
- Pictures: `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --sim-menu-shots <dir>` saves the follow view
  plus one PNG per tab, then loads the next world of the build (follow camera kept) and saves that, then quits. It needs a **windowed** run: OnGUI never runs in `-batchmode`, and a batchmode
  backbuffer reads back blank.
- Linux players: fullscreen below the desktop resolution ("downscaled viewport" in the log) offsets the mouse, so IMGUI clicks
  miss. `SimMenu` switches such a player to the desktop resolution at start. Any `-screen-width/-height` run is saved to
  `~/.config/unity3d/DefaultCompany/rover_sim/prefs` and reused by the next normal launch, so restore that file after test runs.

## Actors (the playable astronaut)
Code `Scripts/Actors/`, menu glue `Tools/SimMenuActors.cs`, setup `Editor/AstronautSetup.cs` (menu `SimFlake > Actors > Set Up Astronaut`,
or `-executeMethod SimFlake.EditorTools.AstronautSetup.SetUpFromCommandLine`: import settings, materials, prefab, and the instance in
UrcAutonomySite at the rules' ASTRONAUT point; rebuilds the prefab, so edit the code, not the prefab; ~2 min). Rules it serves: `claude/urc-rules.md`.
- **Tab** (SimMenu) cycles rover -> each `Actor` -> rover; with no actor in the world, one is brought in from `Resources/Actors/Astronaut`
  3 m right of the rover (any scene). The controlled actor owns the view camera and WASD/mouse; the rover keeps running (arrows, ROS).
  V/T are the actor's while it is controlled. New kinds of actor (judge, setup crew): subclass `Actor`.
- **Model:** Quaternius Ultimate Modular Men (CC0, `ThirdParty/Quaternius/UltimateModularMen`, 11 FBX from poly.pizza, 86 MB because each
  embeds the 24 clips; licence file next to them): Casual, Hoodie, Worker, Farmer, Beach, Punk, Adventurer, Business, Swat, King, SpaceSuit.
  All share one 62-bone skeleton (same bone order). Skeleton, Animator and clips come from `Spacesuit.fbx`; the others give meshes only.
  Their colours are linear values: the setup converts them to sRGB and makes them matte (`Actors/Characters/Materials`, one per source
  name), which gives the pale washed-out look of the pack's previews (chosen on purpose, garage / Garry's Mod vibe).
  Plus Quaternius Ultimate Modular Women (CC0, `ThirdParty/Quaternius/UltimateModularWomen`, 10 FBX from the poly.pizza bundle zip,
  materials in `Materials/Women`): Casual, Worker, Adventurer, Punk, Business, Formal, Soldier, Medieval, Witch, SciFi.
  **Two body types, named for the build, not for who plays them:** Masculine (men's pack) and Feminine (women's pack). Their skeletons
  have the same 62 bone names and order but not the same rest pose (feminine hips 11 cm higher, narrower shoulders and hips,
  shoulder/leg/thumb bones rolled up to 90 deg), so parts never cross body types and each has its own skeleton + clips
  (`CharacterParts.Rig`; feminine from `Casual.fbx`, its clips are slower: walk 1.07, run 2.47 m/s). `CharacterLook.bodyType` picks it:
  `Apply` swaps the actor's `Model` for that rig's FBX, and `AstronautController`, `Footprints` and the creator preview rebind bones,
  Animator and clips on `Changed`. The IK works on either (it uses bone positions, not axes).
  Not imported yet: Animated Men, Animated Women (Quaternius, CC0, links in the men's LICENSE.txt).
- **`CharacterLook`** (on the actor): head / body / legs / feet by outfit name from `CharacterParts`
  (`Resources/Actors/CharacterParts.asset`, 45 masculine + 40 feminine parts; each body knows its forearm and hand material for the first-person hands), skinned
  onto the actor's bones by name, plus home-made accessories built from primitives: fishbowl helmet (glass), cardboard box backpack with
  duct-tape straps and a hose, an action camera taped behind the suit camera (moves with M). Change the fields and call `Apply()`;
  the hands and the first-person hiding follow (`Changed`). Default: Casual head and legs, Worker body (hi-vis) and boots.
  The space suit helmet's hoses shared the visor's black material and read as hair: the setup splits them (`SplitHelmet`).
  Colours: `skinTone` / `hairColour` replace the Skin* / Hair*, Eyebrows, Moustache colours (the Punk mohawks are generic `Red` / `Pink`:
  `HairByOutfit`, keyed by body type), `bodyTint` / `legsTint` / `feetTint` multiply the rest of that part (eyes, visor untouched); alpha 0 = the pack's own.
  Done with a `MaterialPropertyBlock` per renderer and material slot, so the shared .mat files never change.
- **Character creator** (Esc > CHARACTER, `Tools/SimMenuCharacter.cs`): BODY TYPE (MASCULINE / FEMININE; outfits a type lacks fall back to its first), per-slot "< outfit >" steppers + WHOLE OUTFIT, colour
  swatches, accessory toggles, RANDOM / RESET, and a turntable preview (drag to turn, scroll / HEAD to zoom). The preview is its own copy of
  the Astronaut prefab stripped to the look (no controller, items, cameras, colliders, sounds: Tab can't pick it, nothing is published),
  5 km above the origin on layer 31, which only its camera and its two studio lights use; it renders only while the tab is shown.
  Each change goes onto every astronaut in the world at once and is saved as JSON (`CharacterLook.Data`) to `CharacterLook.SavePath`
  (`~/.config/unity3d/DefaultCompany/rover_sim/character.json`, shared by players and the editor; `--character-save <file>` for another),
  which every astronaut loads in `Awake` (`useSavedLook`), so it carries across scenes and runs. `--actor-shots` / `--shotgun-shots`
  ignore the save (they show the default look). One look for all astronauts.
  **SAVED CHARACTERS** (bottom of the tab): name + SAVE (OVERWRITE if the name exists, case-insensitive; Enter saves), then each save
  newest first with LOAD and DELETE (asks SURE? once); ● marks the one being worn. Stored by `LocalSaves` (see Local saves).
  Test: `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --character-shots <dir>` (windowed): pictures of the tab with
  a few looks (saved in `<dir>`, never the real save), checks the save round-trips and that a newly brought-in astronaut wears it
  (`[CharacterShots]` lines, exit 1 if not).
- **`AstronautController`:** CharacterController (walk 1.4, run 3.2, crouch 0.7 m/s, jump 0.4 m), PlayableGraph blend of Idle / Walk / Run /
  Run_Back / Run_Left / Run_Right on one shared phase (cycle rate from each clip's own ground speed, measured from the planted foot by the
  setup: walk 1.34, run 3.08 m/s). No jump or crouch clips: done after the Animator by IK (hips lowered, two-bone leg IK onto the feet, which
  also follow slopes; legs tucked in the air). Raised items pull both arms up with arm IK. Head/neck follow the look pitch.
  First person: the body draws only as a shadow for the view camera (per camera, `Camera.onPreCull`), every other camera sees all of it.
  Third person (V): over-shoulder camera, `thirdPersonOrbit` for other angles.
- **Parkour mode** (`Actors/AstronautParkour.cs`, a `partial` of AstronautController): **jump, look down (> 50 deg), tap Ctrl 3 times before
  landing**; the same again turns it off (toast, orange PARKOUR on the HUD's bottom line). Not listed in CONTROLS on purpose (secret gesture).
  Walk 2.0, sprint 7.0 m/s, jump 1.1 m, acceleration 14, air control 0.35 (fields `parkour*`). Jogging: the clip's arm swing scaled 3x
  (`ExaggerateArms`). **Sprint** (forwards above half the sprint speed, on the ground; TF2-Scout cartoon run, fields `sprint*`): a procedural
  cycle replaces the clip's legs and arms. Stance feet are planted (the stride is what the leg reaches from the hip; the stance share of the
  cycle follows from speed, so feet don't slide: 0.4 m/s over the ground at 7 m/s), swing = Bezier (heel kick behind, high knee drive,
  reach and pull back), flight phase with hips 6 cm up, 30 deg lean (40 % pelvis about the hip centre, 60 % chest), pelvis and shoulders
  twist against each other, fists pump from behind the hip to chin height by forward kinematics from the shoulder (elbows open behind,
  tight in front, crossing in). In first person the front fist stops at chest height and 75 % of the bounce is taken out of the eye. Its
  phase follows the clip's (left foot furthest forward = left strike) while the clip has the legs, so the hand-over doesn't skip.
  **Mantle:** in the air, moving forward into a wall whose walkable top is 0.3-2.0 m above the feet (`mantleReach`) with standing room on
  it: CharacterController off; the root follows keyframes on a Hermite spline (`PlanMantle`: pulled up hugging the wall until the arms are
  straight under the shoulders with the chest leaning over the edge, lean from the body's own arm / torso / leg lengths; hips over the edge;
  standing), 0.5-0.85 s. Hands planted on the edge until out of reach, lead (right) foot pushes on the wall face then steps up onto the
  top, trail foot dangles then follows. Refused: taller walls, thin walls / gaps behind the edge, moving bodies (rigid bodies, the rovers).
  Ledges under ~0.3 m above the jump apex are taken by the controller's own step-up.
  Test: `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --no-audio --parkour-shots <dir>` (windowed): gesture (also the
  wrong ones), jump/sprint with and without, stance-foot slip, slow-motion picture sequences of one stride (side, front) and of each mantle
  (1.2 / 2.4 m, no HUD), refuses 4 m, off again; `[ParkourShots]` PASS/FAIL, exit 1 on a fail.
- **Suit camera** (rule 1.e.iv): `RGBCameraCapture` on a child camera; mount Helmet (turns with the look) / Chest / Shoulder (M), P shows
  it in a corner (rendered from the same camera).
- **Hotbar** (`ActorHotbar`, 1-9 / scroll, LMB / RMB): items are `ActorItem` components on children of `Items`, in slot order. Each item
  builds its model in code and says where the body's hands go (`ArmTargets`: wrist position, finger and thumb direction, grip, IK or
  fingers only, elbow `pole`, `animBlend` 0 = at the target .. 1 = the arm keeps its animation, for blending in and out); `PoseWorld` puts the
  model in the hand. Items that know where the *thing* goes use `AstronautController.WristForGrip` (wrist target that puts the hand's grip
  point there) and place the model relative to the hand where it really is (`HandFrame`), so it stays in the hand while the arm blends.
  `CommandDeviceItem`: a 6.6 x 12 cm field handset held like a phone (palm behind, fingers round the left edge below the screen, elbow down),
  at chest height: look down to read it. Its screen is TextMeshPro text (`COMMAND n/5`, the command in big letters, READY / SENDING... /
  SENT TO ROVER; the send flashes it green). RMB (next, shown as « STAY ») and LMB (send, thumb push) bring it up in front of the look for
  1.6 s so it can be read. RMB picks FOLLOW/STAY/FETCH/COME/GIVE (`CommandDeviceItem.Sent` event + toast; not on ROS yet).
  `SignItem`: a 42 cm board with a 30 cm ArUco 4x4_50 tag on a 27 cm handle (tag id printed on the back, for first person). Lowered it
  hangs from the right fist at the side; LMB swings it up through the front (an underdamped spring: ~8 deg past upright, settles; a click
  mid-way turns it round) into both fists on the handle in front of the belly, board at chest height. The hands only touch the handle
  (they used to hold the board's edges and went through it). RMB next id, textures from `Resources/Textures/Aruco`. Items can also use `ActorItem.Reload` (R),
  `Held` (buttons held), `Zoom` (first-person FOV) and `HidesCrosshair`. The device takes typed codes (`CommandDeviceItem.AddCode`).
  Arms are short on these models (upper 0.18 + forearm 0.24 m) and the eye is 0.19 m in front of the root: hold things within ~0.3 m
  of the shoulder or the arm looks straight (`logArms` logs the right arm in the body frame).
- **Pickups** (`ItemPickup`): an item lying in the world (box collider + Rigidbody round a model, `ItemPickup.Drop`); within 2.2 m the HUD
  shows "[E] PICK UP ...", E adds it to the hotbar's next free slot and selects it.
- **Empty slots and poses:** hotbar slots after the items are empty (empty hands). **Hold T** = pose wheel (`SimMenuActors.UpdatePoseWheel`:
  8 places, the mouse flicks instead of turning, release to do it; tap T = stop). Poses are `ActorPose`s (`Scripts/Actors/ActorPose.cs`,
  list `ActorPose.All`), which fill the same hand targets as items (with an elbow `pole`), so the rover sees them; legs keep walking.
  Only `RoverArmPose` so far (the UBC Rover team pose: right forearm up, fist bent down like the gripper, left forearm flat under the
  elbow). The wheel's free places are for more poses / taunts (the beckoning gesture of rule 1.e.vi would be one).
- **True first person (no separate hands):** the camera rides in the body's own head (`Look` follows the head bone, smoothed), and the
  items move the body's real arms by two-bone IK, turn the wrists and close the fingers (`AimHand`, `Curl`: about the hand's own flexion
  axis, so it works whatever the bone axes are). So the player and every other camera (the rover's) see the same arms: the rover can tell
  whether the hands are up. Only the view camera leaves out what is around the eyes (`CharacterLook.HeadObjects`: head, fishbowl,
  hose, shoulder straps; the camera taped on the helmet), keeping their shadows. Switching items drops the arm and brings it back.
- **`Footprints`:** each foot that comes down presses a boot print (31 x 12 cm, tread lugs, rim) into the soil grid with the soil's own
  Bekker numbers (100 kg, 1.2 g walking, 2.2 g landing): 34 mm walking / 59 mm landing in wash sand, none on hardpack (its crust carries it).
  Wheels feel the prints. Needs a `SoilWorld` with ruts on; while an astronaut is controlled the `SoilRenderer` window follows it.
- **Test:** `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --actor-shots <dir>` (windowed, like `--sim-menu-shots`):
  takes control, walks, runs, strafes, crouches, jumps, raises the sign, walks on the nearest sand and looks at the prints, each suit camera
  mount, every outfit of each body type from the front (`look_<type>_<outfit>.png`), back to the rover; PNGs + log lines `[ActorShots]` / `[Footprints]`.
  Items: `... --no-audio --item-shots <dir>` (windowed): the device in first person (ahead, looking down 30/45, next command, send, walking)
  and third person, the sign raised and lowered in slow motion (side), raised from the front / close / behind / first person, walking
  with it; checks every frame that no finger joint or bone is inside the board (`[ItemShots]` PASS/FAIL, exit 1 on a fail).
- **Not done:** ROS for the device (and voice / gesture commands, 1.e.vi), parkour beyond the mantle (vaults, wall runs, a real climb clip), the beckoning gesture (the model has a Wave clip), picking things
  up (Fetch/Give belong to the rover), more actors, named look presets per actor, the creator on the title screen. The walk clip puts the feet nearly in one line, so prints are close to single file.

## Drive physics (drivetrain model)
Code in `Scripts/Robot/Drivetrain/`, data in `Assets/Robots/Drivetrain/`, setup in `Editor/DrivetrainSetup.cs`.
- **`DriveWheel`** (on each wheel ArticulationBody) = motor + gearhead + speed controller. Every physics step it sets the
  joint's velocity drive (type **Force**, damping = P gain) and its force limit to what the motor can give right now:
  DC curve (stall torque falling to 0 at no-load speed), controller current limit (derated by a two-node winding
  temperature model), gearhead efficiency and rating. The setpoint ramps at the controller's acceleration limit.
  It also reads the wheel's collisions: normal load, contact point, slip ratio/angle, ground `GroundSpec`, and applies
  rolling resistance (coefficient x load x radius, against the spin). `MotorController` keeps its topics and just sets
  `DriveWheel.TargetSpeed`; wheels without a DriveWheel use the old ideal velocity drive.
- **Specs (ScriptableObjects, edit in the inspector):** `DriveMotorSpec` (`Motors/Maxon_ECXFL42M_GPX42_26` for chassis_2024
  from the maxon datasheet; `Motors/ES_36PG_3429_100` for mini_rover from the retailer spec, motor side derived; the
  notes field says which values are estimates), `WheelSpec` (collider shape/size, tread PhysicMaterial, rolling-resistance
  scale), `GroundSpec` per ground PhysicMaterial (rolling resistance now; Bekker/Wong soil values for later), all listed in
  `Resources/GroundSpecs.asset`. Unknown materials use its default.
- **Applying:** `SimFlake > Drivetrain > ...` or `-executeMethod SimFlake.EditorTools.DrivetrainSetup.SetUpFromCommandLine`
  (creates missing spec assets, sets the physics settings below, puts colliders/DriveWheels/HUD on both rover prefabs
  in place, sets their calibrated `turnSlipFactor`, rebuilds the test scene). `MiniRoverBuilder` does the same on a rebuild.
  To try a different wheel or motor: duplicate a spec, point the rover at it (`ApplyToPrefab`), run the bench.
- **Physics settings:** fixed timestep 5 ms (200 Hz; a rover-only scene still runs ~18x faster than real time), TGS
  solver, improved patch friction (the default patch friction exceeded Coulomb: the mini climbed 30 deg on 0.35 friction).
  `CustomDirt` is 0.6/0.5 (it was 0.03 static / 0.4), `Asphalt` 0.8/0.7. Tread material `RoverTread` = 1.0, Multiply.
- **Wheels against colliders:** PhysX contacts only with terrains (soil terrains: the soil model), robots and moving bodies.
  Every other collider (steps, ramps, rocks, props) meets the tyre model by rays (see the URC site's stones: *Rays*), on any
  ground, so tyres squash, grip with rubber friction and climb with traction. `--no-tyre-rays` = PhysX as before.
  Bench test `step` (box steps 5-20 cm of the test ground's material, 0.3 m/s; highest climbed, tyre model vs PhysX):
  | rover | CustomDirt (0.6) | Asphalt (0.8) | PhysX CustomDirt / Asphalt |
  |---|---|---|---|
  | chassis_2024 (r 10.8 cm) | 8 cm | 20 cm | 20 / 20 |
  | chassis_2024 + arm | 8 | 8 | 11 / 20 |
  | chassis_2026 (r 10 cm) | 8 | 11 | 8 / 14 |
  | mini_rover (r 6.5 cm) | 5 | 5 | 5 / none (0.35 cap) |
  A step near the wheel radius is climbed only by friction on the riser: lift ~ mu x (push from the wheels behind, itself
  ~ mu x their load), so it is marginal at mu 0.6. PhysX rigid contacts hop up harder steps. Ramps still climb as before
  (chassis_2024 30 deg on CustomDirt; the mini now also 30 deg on Asphalt); holding still on a slope creeps back 9 cm in 3 s
  (was 5-7: the tyre's own shear give), and the PhysX-ground bench runs ~14x real time instead of ~19x (rays on the ramps).
  ChassisPlayground's stairs (hand-placed cubes): not climbed either way. Their risers (~8, 12 and 15 cm onto a 9 deg tilted
  landing, the first step half buried) are 0.23 and 0.37 m apart, the wheel spacing is 0.25 and 0.42 m, so all three wheel pairs
  meet a riser at once and none pushes from a tread; the rear wheels are on dirt (0.6). Even 1.6x grip doesn't help.
- **HUD:** F8 in Play shows per-wheel setpoint, speed, torque, current, winding temperature, load, slip, ground.
- **Test bench:** `tools/drive_bench.sh [--setup] [-- <flags>]` builds `Scenes/Tests/DriveTest` and runs it headless (no ROS):
  per rover x ground, accel/cruise, top speed, point turn, arc, one side dead (`deadside`, see Dead motors), command timeout, 10/20/30 deg climbs + hold, steps 5-20 cm (`step`), perf. Table
  + JSON. Flags for experiments (no rebuild): `--drive-test-trace` (per-wheel state), `--fixed-dt`, `--turnslip`,
  `--speed-gain`, `--integral-time`, `--legacy-drive`, `--solver-iterations p,v`, `--contact-offset`, `--bogie-damping`,
  `--ground-shape box|terrain`, `--drive-test-rovers/-grounds/-only`. Open the scene and press Play to watch it.
- **Masses:** chassis_2024 is 35 kg without the arm (team numbers: wheels 0.9 kg each, < 50 kg with the ~15 kg arm; the
  URDF said 86 kg). `DrivetrainSetup.Chassis2024MassKg` scales the chassis + bogies (URDF proportions, not measured) to
  fit; wheel mass comes from the `Chassis2024Wheel` spec. The arm is a bench payload (`chassis_2024_arm`, +15 kg on the root).
- **Results now (CustomDirt, 35 kg / 50 kg with arm):** 0.125 s to 63 % of 1 m/s, top 3.8 m/s (no-load 3.87), climbs
  30 deg at 0.72 / 0.30 m/s (with the arm the windings reach ~107 °C on the way up) and holds, body vibration
  0.17 m/s² RMS, odom error < 0.5 %. `turnSlipFactor` 2.1 (2.05-2.15 match a point turn for 35-50 kg).
  mini_rover top 0.65 m/s, climbs 20 deg, stalls on 30 deg (0.35 friction cap). On asphalt with the arm chassis_2024
  binds in gentle arcs (high-grip skid steer, outer front wheel lifts): real skid steers do that too, but check against the rover.
- **Why it is built this way (measured, don't undo):**
  - Unity's `Velocity`/`Target` drive types compute their own gains and ignore damping (chassis_2024's imported wheels were
    `Velocity`: bang-bang ±max torque). Revolute drive damping is N·m per **rad/s** (target velocity is in deg/s).
  - Convex mesh tread cylinders jitter on the ground at small timesteps (chassis_2024: wheels unloaded 25-30 % of steps,
    0.5 g vertical vibration; worse at smaller dt; 32 vs 120 sides makes no difference). Sphere colliders roll cleanly.
    The cost: a sphere is 2 x radius wide, so side contact with rocks/walls starts ~75 mm early on chassis_2024.
  - Speed loop is P only by default: with rigid (no tyre compliance) contacts, six wheel integrators fight each other
    (3-4 N·m per wheel of internal torque on flat ground). P only still holds 30 deg slopes (< 1 cm creep).
  - No velocity damping on the rover: `RobotPhysicsSetup` and `DriveWheel` zero Unity's default 0.05 /s linear/angular damping
    (a drag with no physical source that also resisted yaw). Nothing else acts on the rover besides joint drives (motors, rocker
    differential) and contact forces (PhysX, or the soil model's forces applied at each wheel); `turnSlipFactor` only mixes commands.
  - `ArticulationBody.velocity` reads several % high with TGS (1.05 m/s reported at 0.99 true). Angular velocity is fine.
    Use position differences for linear speed (DriveWheel, HUD, bench do; the IMU already did).
- **Dead motors:** `DriveWheel.failed` + `failure`: Seized = locked up to 3x the gearhead rating, Shorted = generator brake n² kt² / R at the
  wheel (chassis_2024: ~3 N·m per rad/s, more than the grip at speed), Open = backdrive friction only (kt I0 n / eta, ~0.3 N·m; what a
  rover with its power off does). Bench test `deadside`: 2.5 s straight at 1 m/s, then the right motors fail, still commanded straight
  for 6 s; nothing steers, the heading change is only the wheel forces. Shorted / Seized spin chassis_2024 and chassis_2026 round the dead
  side (-190..-300 deg, 0.7-1 rad/s) on every ground. Open: exactly straight on PhysX grounds (rigid Coulomb contacts: the yaw moment,
  ~left traction x half track ~5 N·m, is far below what static friction on the six wheels resists, and rigid contacts have no lateral
  creep; a real rubber tyre's slip angles would give a few degrees), 47-60 deg on hardpack and 115-150 on sand (the soil model's shear does
  creep). The mini rover turns 110-130 deg either way (0.35 tread friction, weak drive).
- **Start-up:** for up to 1.5 s after start (until all six wheels carry load) the motors are off and, on soil, the tyres
  have 5 % grip, so the suspension settles. `DrivetrainSetup.LevelBogies` also turns each bogie in the prefab until its two
  wheels are level (chassis_2024's URDF zero pose had every bogie ~12 deg off, three wheels 10 cm in the air). Reason: with
  the speed loop holding every wheel and real grip, a rocker-bogie is locked solid and stays however it was dropped.

## Soil model (ruts, sinkage, tyres)
Code in `Scripts/Soil/`, shaders `Shaders/SoilTerrain*`, setup in `Editor/SoilSetup.cs`, `TreadBaker.cs`, `SoilYardBuilder.cs`.
On a terrain with a `SoilTerrain` component, in a scene with a `SoilWorld` (+ `SoilRenderer`) object, wheels with a
`DriveWheel` ignore the terrain's collider and `WheelSoilModel` computes the contact instead. Everything else (chassis,
rocks, props) still collides with the plain terrain. No SoilWorld, or quality Off = the PhysX contacts described above.
Scenes with soil: `Scenes/SoilYard` and BadlandsTraversal's centre terrain.
- **`WheelSoilModel`** (plain C#, per wheel, per physics step). The tread is cut into elements that turn with the wheel;
  each has a lug-top part and a void part at their own radii (from the baked tread). For each element under the soil:
  - normal pressure: tyre rubber as a spring layer (stiffness from Shore A and thickness) in series with the soil, which
    gives way by Bekker's law (`p = (kc/b + kphi) z^n`) once pressure exceeds what that spot has carried (crust, or an
    earlier wheel pass: wheels following in a rut sink less). On hard ground only lug tops touch;
  - shear: Janosi-Hanamoto on the slip accumulated since the element touched down; strength = rubber friction, limited
    by the soil's own strength (cohesion + pressure x tan phi), plus soil pushed by buried lug faces (passive earth
    pressure, separately for rolling and sideways directions: this is where tread pattern matters). One ellipse for
    traction + side slip, so skid-steer scrub comes out of it;
  - pressure acts along the wheel radius, so rolling resistance from sinkage needs no coefficient;
  - soil buried against the tyre's sides resists sideways sliding in a rut; rubber hysteresis (`lossTangent`) gives the
    small rolling resistance on rock.
  Then the grid is updated: pressed down to the tread, part of the volume (1 - `compaction`) piled beside the rut, soil dug
  out by slipping lugs (`excavation`) thrown behind (the wheel digs in), slopes slumped to `reposeAngle`.
- **`SoilField`**: sparse 64x64 tiles of cells (0.5-2.5 cm by preset), only where a wheel has been: deformation, highest
  pressure carried, a "disturbed" mark. Base = terrain height (same triangle interpolation as Unity, checked to 0.02 mm)
  + small-scale relief (`SoilNoise`, two wavelengths, amplitudes per `GroundSpec`), identical in physics and shader.
- **`GroundSpec`** per terrain layer (`SoilTerrain.layerSpecs`, assigned by layer name in `SoilSetup.ForLayer`):
  `Grounds/Utah_{LooseSand,Hardpack,BentoniteCrust,Gravel,Slickrock}`. Literature values for similar soils (Wong), adjusted
  for a dry desert by judgment. **Nobody has measured the URC site or our wheels: treat every number as a starting point.**
- **`WheelSpec` tyre fields:** `shoreA` (Mold Max 40 = 40), `rubberThickness`, `lossTangent`, `gripScale`,
  `gripPressureExponent`, and `tread` (`TreadData`: radius over 180 angles x 16 positions across, baked from the wheel's
  visual mesh by `TreadBaker`, which also finds where the tyre sits along the axle per wheel: `DriveWheel.tyreOffset`).
  mini_rover's STL gives: tip radius 65.5 mm, tread 46 mm wide, 24 staggered lugs per side x 3.1 mm, 36 % land.
  chassis_2024's STL has no tread (smooth, 101 mm wide). New tread = new STL, then `SimFlake > Drivetrain > Set Up Everything`.
- **Quality** (`SoilWorld.quality`; F9 in Play; `--soil-quality off|low|medium|high|ultra`; changing it clears the ruts).
  Mini rover, headless, soil cost per physics step for 6 wheels (computed on several cores, `--soil-serial` to compare):
  | preset | cells | tyre elements | physics | ruts drawn as | soil ms/step | faster than real time |
  |---|---|---|---|---|---|---|
  | Low | 2.5 cm | 60x3 | 200 Hz | shading only (no tessellation, for iGPUs) | 0.15-0.18 | ~10-12x |
  | Medium | 1.5 cm | 90x4 | 200 Hz | tessellated, coarse | 0.18-0.25 | ~9-11x |
  | High (default) | 1 cm | 120x8 | 200 Hz | tessellated | 0.23-0.28 | ~9-10x |
  | Ultra | 0.5 cm | 180x16 (lugs resolved, lug prints in the ruts) | 400 Hz | tessellated, fine | 0.45-0.6 | ~3x |
  Results agree across presets within ~10 % (sand cruise 0.23-0.25 m/s, hardpack identical). Low/Medium shake more
  (vertical accel 0.5-1.3 m/s² RMS on sand vs 0.2-0.3) because coarse ruts are bumpy for the following wheels.
  Frame rate with graphics has not been measured; the demo screenshots were rendered on the Radeon iGPU.
- **Rendering:** `SoilRenderer` keeps a window of the grid around the rover in a wrap-around texture (uploads only changed
  tiles) and swaps soil terrains to `SimFlake/SoilTerrain(Tess)` at runtime (the terrain's own material is restored on
  exit; Draw Instanced is turned off on them). Same look as Unity's terrain shader + displacement by tessellation +
  normals from the soil height + darker disturbed soil. Materials in `Resources/` only exist so player builds include
  the shaders. Tessellation needs the one-argument `vertex:` overload (see `SoilTerrain.cginc`).
- **Numerics (don't undo):** forces are explicit. Real rubber on rock is far too stiff for 5 ms steps, so the tread hangs on a
  series spring of `stabilityFactor` x wheel mass / dt² (hub sits 1-3 mm low); pressures and which tread parts touch stay
  physical. Shear give is floored the same way. Element soil state travels with the element (lug prints can't be stored in
  1 cm cells) and follows the slope when the element slips (without that a spinning wheel climbed any slope). Soil more than
  20 deg behind a moving wheel only gives passive pressure (else it leans on its own spoil). Hub velocity from positions.
  A hub jump > 0.5 m in a step is treated as a teleport.
- **Tools:**
  - Wheel test rig (no PhysX, seconds): `-executeMethod SimFlake.EditorTools.WheelRig.RunFromCommandLine [-wheel MiniRoverWheel]
    [-ground Utah_LooseSand,...] [-load 13] [-slope 20] [-summary 1] [-variants "smooth:lugs=0,tall:lugs=2,soft:shore=20,wide:width=1.5"]
    [-out x.csv]`: drawbar pull, torque, sinkage, efficiency vs slip for a wheel and changed copies of it. `-stone <d>`: roll over
    one stone instead, stamped or by rays (see the URC site's stones).
  - Bench: `tools/drive_bench.sh -- --drive-test-grounds none --soils LooseSand,Hardpack [--soil-quality high]
    [--soil-relief 0] [--soil-stability 1] [--no-ruts]` runs the same tests on a soil terrain (slopes in the heightmap).
  - `Scenes/SoilYard` (`SimFlake > World Generation > Build Soil Yard`): five 12 m lanes (sand, hardpack, bentonite, gravel,
    slickrock), bumps, 15/25 deg ramps, a mini_rover. `--soil-demo <dir>` in a player (batchmode, with graphics) drives each
    lane and saves pictures (`Tools/SoilDemo.cs`; it respawns the rover, see gotchas).
  - HUD (F8) shows sinkage, contact patch, pressure and grip in use per wheel, and the soil preset.
- **Results (High, 5 ms):** mini_rover (7.7 kg, ~13 N per wheel):
  | soil | cruise at 0.3 cmd | odom over-reads | sinkage | 0.5 rad/s point turn gives | climbs |
  |---|---|---|---|---|---|
  | loose sand | 0.24 m/s | 22-30 % | 17-21 mm | 0.47-0.50 | 10 deg barely, not 20 |
  | hardpack | 0.29 | 4-5 % | 2 mm (lug prints) | 0.63 | 20 deg, not 30 |
  | bentonite crust | 0.27 | 12 % | 13 mm | 0.44 | 10 deg, not 20 |
  | gravel | 0.26 | 16 % | 5 mm | 0.58 | 10 deg, not 20 |
  | slickrock | 0.30 | 0.3 % | 0 | 0.85 | 30 deg |
  Rig, 13 N: sand sinkage 18 mm (Bekker's closed form for a rigid wheel: 14 mm), peak pull 0.23 x load at 60 % slip,
  rolling resistance 0.23 x load. chassis_2024 with arm: sand 15 mm, climbs 20 deg sand, not 30; hardpack and slickrock 30 deg.
  `turnSlipFactor` now depends on the ground (mini: 2.2-2.3 sand, 1.75 hardpack, 1.3 slickrock; chassis_2024 1.4-1.7):
  left at the old values, which match sand. In loose sand the mini rover sinks to within ~1 cm of its bogies' clearance.
- **Known rough edges:** chassis_2024 on soil is less tested than the mini (on slickrock some wheels read unloaded ~13 % of
  steps at 1 m/s; its STL has no tread). On soil, stones and boulders on layer `SoilStone` meet the tyre model (stamped into the
  grid or by rays, pressed into the soil; see the URC site's stones), and so does every other static collider (rays). The belly and rocks collide with the undeformed terrain. Only wheels deform soil. Wet soil is not modelled. Ruts
  are not saved between runs, and only the window around the rover is drawn (the rest is kept in memory, up to 6000 tiles).
- **Ideas not done:** rays against terrains without soil (they stay PhysX: cheap and smooth); PI speed loops (the shear
  give should now allow it: test `--integral-time`); `ArticulationBody.velocity` bias; saving ruts; a tyre mesh that
  visibly squashes; calibrating soils and `turnSlipFactor` against the real rover (drawbar pull with a luggage scale,
  sinkage with a ruler, odometry vs GPS over 10 m are enough to pin the main numbers).

### Working on the soil model (how it was built, start here)
Read in this order: `WheelSoilModel.cs` (class comment, then `Compute`), `SoilField.cs`, `DriveWheel.SoilBegin/SoilEnd`,
`SoilWorld.FixedUpdate` (steps all wheels: Begin on the main thread, Compute in parallel, End on the main thread).
- **Iteration loop, fastest first.** (1) Wheel rig, ~20 s, no player build: change the model, run `WheelRig.RunFromCommandLine
  -summary 1 -load 13 [-slope 25]`, compare flat vs slope and against Bekker's closed form
  `z = (3W / (b (3-n) k sqrt(D)))^(2/(2n+1))`. (2) Bench, ~1-3 min: `tools/drive_bench.sh [--no-build] -- --drive-test-rovers
  mini_rover --drive-test-grounds none --soils LooseSand --drive-test-only accel,slope [--drive-test-trace]`. The trace prints
  per wheel: load, slip, height above ground, sinkage, spring, traction/limit, patch, contact normal angle, force. (3) Pictures:
  build a player of `Scenes/SoilYard`, run it `-batchmode` (not `-nographics`) with `--soil-demo <dir> --soil-demo-lanes 0,1
  --time-of-day sunset`, then look at the PNGs. Always check `build.log` for `error CS`: a failed build silently reruns the old player.
- **How bugs were found (the pattern that worked):** when the rover and the rig disagree, reproduce it on the rig and switch
  features off one at a time (`-relax 0`, `-nodig`, `-noaside`). When a rover result looks too good, add up the forces: total
  traction vs weight along the slope showed the contact normal was tilted uphill. When a wheel hangs in the air, print hub
  height and the bogie joint angle, and compare with `--soil-quality off` (PhysX).
- **Mistakes already made, don't repeat:**
  - The series spring as a distance along last step's contact normal: in a corner (a step's top under the wheel, its riser or
    the next step's face in front) the normal swung between the faces every step and the shift pushed the tread into the
    other face: 25 x load spikes, once the rover's joints came apart (ChassisPlayground stairs). It is a vector now (`springV`).
  - Grip falls with pressure (`gripPressureExponent`); on a rigid edge only a few tread rows touch and the model's pressure
    runs to MPa. The pressure used for grip is capped at 1 MPa (a Shore 40 tread wraps the edge instead).
  - Averaging a collider's static and dynamic friction for the tyre's grip (0.55 on CustomDirt < tan 30 deg) lost the 30 deg ramp,
    and using the wheel's PhysicMaterial (the mini rover's 0.35 anti-rollover cap) lost 20 deg: static friction, no tread material.
  - Element soil memory on rock cells: an element kept the stone's old height after the stone was pressed in, so the wheel
    pushed on a phantom and the stone sank again and again. Rock cells are always read as they are now.
  - The series-spring solve (Newton, `Trial`) could jump past a hard contact (a stone's face): no contact left, the wheel fell
    through the ground. It is bracketed now. (It also made chassis_2024's rig sinkage too deep: 17 -> 14 mm sand, 23 -> 9 bentonite,
    now near Bekker's 15 and 8.5.)
  - Sinking a stone to what the full push needs (ignoring that the push eases as it gives way) made it sink 3x too far and the wheel hop.
  - Softening the rubber for stability let lug voids touch rock. Fix: physical rubber + one series spring per wheel.
  - Stamping each cell to its lowest element made coarse presets sink more. Fix: stamp the wheel's round profile at the cell centre.
  - Storing an element's soil level as a fixed world height: on slopes a slipping wheel pushed on soil it had left. Fix: advect by the ground slope.
  - Spoil thrown right behind the contact, and uncapped pressure behind the wheel: the wheel leaned on its own heap.
  - Sharp "grit" in the relief noise made heavy wheels hop at 1 m/s. Relief is now smooth (15-20 cm and 0.5-1 m).
  - A lower clamp on the landing force scale gave 10x forces on hard landings.
  - Changing a field default in code did nothing: the prefab kept the old value (see gotchas).
- **Tuning knobs and what they move:** `rubberFriction` and `frictionAngle` set peak pull (max slope ~ atan of rig "DP max");
  `kphi`, `n`, `crustStrength` set sinkage and so rolling resistance; `shearModulus` sets how much slip is needed;
  `excavation` sets how fast a spinning wheel digs in; `SoilWorld.stabilityFactor` trades hub sag against buzz on rock.
- **Not understood yet:** why bogies settle slowly (not at all with motors on) from a tilted pose under this model when
  PhysX contacts settle in 0.5 s (worked around by `LevelBogies` + start-up coast); the `TeleportRoot` tumble; why a smooth
  tyre out-pulls the lugged one above ~60 % slip on the rig (lug digging vs the soil-strength cap, may be wrong).
- **Good next steps:** measure frame rate per preset with graphics (iGPU and RTX 3060); give chassis_2024 a treaded STL and
  retest on slickrock; rays against rocks so tyres squash on them; calibrate against the real mini rover.

## Arm (steppers, gripper, breakage, mounting)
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

## Chassis breakage (wheels, bogies, rockers, mast)
Code `Scripts/Robot/ChassisBreakage.cs` (added to every rover at runtime by `MotorController.Awake`), menu `Tools/SimMenuChassis.cs`,
test `Tools/ChassisTestRunner.cs`.
- **Parts:** every wheel (on its motor shaft), bogie pivot, rocker pivot (by name), and any other fixed-joint body = chassis_2026's camera
  mast (`PTZ_Link`; the camera block under `base_link/Sensors` within its head rides along when it breaks). The differential bar
  is not breakable. chassis_2024's camera has no mast body, so it has none.
- **Load** = the arm's Newton-Euler sum (`ArmBreakage`) over everything beyond the joint, minus outside forces: PhysX contacts
  (`ArmLinkContacts`, normal impulse only), the tyre model's force (soil + rays, exact) and, on PhysX ground, an estimated
  Coulomb friction (`DriveWheel.PhysxFrictionEstimate`: Unity reports no friction impulse, and sideways scrub in skid turns is
  what pulls a wheel along its axle). Load **vectors** are low-pass filtered (0.1 s) in the part's frame before taking sizes;
  filtering magnitudes (as the arm does) rectified the soil model's ~100 Hz buzz into a fake steady load (mast 7 W·r on sand).
  Wheel: force along the axle (slides off the shaft) + bending (radial load is the motor's bearings, axle torque the motor's).
  Pivots: force + bending. Mast: force + moment at its foot (lowest point of its colliders).
- **Strengths** are hardcoded multiples of the rover's weight W and W x wheel radius (`ChassisBreakage.Strengths`), so the mini
  rover is as strong for its size. Order: wheel < mast < bogie < rocker. Only the wheels have a dial: **WHEEL STRENGTH**
  (ROVER AND WORLD > CHASSIS, `ChassisBreakage.WheelStrength`, `--wheel-strength 0.5`), because the team's wheels came off in
  testing. Measured peaks and margins: below.
- **Coming off:** like the arm (body out of the articulation, own root, keeps its velocity, ignores the part it was on). Wheels in it
  `DriveWheel.Detach()`: no drive, no tyre model, no sound, colliders on Default and colliding with soil terrains/stones again.
  Sensors on it go offline (`RobotDamage.Apply` checks `ChassisBreakage.OnRover`). Parts on a part that came off (`carried`: no
  more load checks) can still be shot off the debris (a rocker's bogie, then its wheels), each its own loose body. `RockerDifferential` lets go when a rocker is gone.
  **FIX CHASSIS** (ROVER AND WORLD > CHASSIS, ADVANCED > ROVER BODY > BREAKAGE, `ChassisBreakage.Repair`) puts the same objects
  back at their rest pose (and what came off with them), reconnects, re-ignores self-collisions. Toast + `[ChassisBreakage]` log line.
- ADVANCED > ROVER BODY > BREAKAGE: each part's load now / peak (% of its limit), RESET PEAKS. Shots: see `claude/cake/` (structure
  health: wheel 75, mast 120, bogie 300, rocker 500; hits lower the strengths).
- Flags: `--no-chassis-breakage` (loads still measured), `--chassis-peaks` (logs `[ChassisBreakage] PEAKS` per rover when it goes
  away, e.g. every bench spawn; `tools/drive_bench.sh -- --chassis-peaks`).
- Test: `<player> -batchmode -nographics --chassis-test --world ChassisPlayground --rover chassis2026|chassis2024|mini`: hard regular
  driving (nothing may come off), shoots a wheel, the mast and a rocker off, then each part still on the rocker debris, checks the wheel lies on the ground and the rover drives
  on five, repairs (all back within 3 cm, drives straight), then wheel strength x0.05 until a wheel comes off by load. `[ChassisTest]` PASS/FAIL, exit 1 on a fail.
- **Measured** (0.1 s vector filter, highest load in % of the limit at default strength; `--chassis-peaks`):
  | run | wheels | mast | bogies | rockers |
  |---|---|---|---|---|
  | hard keyboard driving (1 m/s, 1.6 rad/s arcs + point turns, 2 m/s + full stop, reverse; `--chassis-test`) | 19-21 | < 5 | < 20 | < 15 |
  | full drive bench, every rover x ground x soil (slopes, 20 cm steps, dead motors) | 39 | 35 | 46 | 17 |
  | URC site flats / T1 ridge at 1.5 m/s, 20 s | 20-25 / 21-47 | | 25 / 33 | |
  | chassis_2026 crashing at the T1 talus toe (449 m/s2 jolt, spins round) | 42 | | 32 | |
  | ChassisPlayground 0.6 / 1.0 m drop at 1 m/s | 19-41 / 40-46 | 41 / 39 | 24-27 / 25-31 | |
  Limits (`Strengths`): wheel 0.8 W along the axle / 1.0 W·r bending, mast 1.5 W / 5 W·r, bogie 3 W / 4 W·r, rocker 5 W / 8 W·r;
  chassis_2024 (343 N, r 0.119 m): wheel 275 N / 41 N·m. So nothing comes off in regular driving at x1, and WHEEL STRENGTH ~0.5 makes
  hard drops and crashes take wheels off. Each step's input is capped at 3x the limit before the filter: the tyre model's one-step
  spikes against rock (12.8 kN on one wheel at the talus toe) otherwise took a wheel off; to break, an overload has to last ~35 ms+.
- **Repair stands it up:** after a rocker or bogie came off the rover lies on its belly, and parts put back sat in the ground (it
  spun or jammed). `Repair` resets every joint to its rest angle, zeroes velocities and `TeleportRoot`s it upright (same heading)
  5 cm above the ground. Also restores the joint anchors (a body made root may get them recomputed).

## Sound model (all synthesised from the physics)
Code `Scripts/Audio/`, no audio assets. Not in `-batchmode` (benches unaffected) and not with `--no-audio`. Volumes: Esc > AUDIO (runtime only).
- **Engine:** `ProcSynth`: sine partials (`Tone`), band-passed noise (`Band`), banks of decaying resonances hit by impulses (`Ring`:
  Poisson grains, a pulse train, single hits). Targets are physical (Hz, Pa at 1 m), set by the main thread every physics step, interpolated
  over each audio buffer. Each source is a `SoundEmitter` (AudioSource looping a clip of 1.0, Unity spatialises it, `OnAudioFilterRead`
  multiplies in the synth: so Unity's 1/r rolloff from `minDistance` 1 m makes the levels physical). `SimAudio.FullScalePa` (0.4 Pa = 86 dB)
  is digital full scale. Sources are not clipped (their signal is the level at 1 m, before the rolloff): the whole mix goes through
  `SimAudioLimiter` on the AudioListener (1.5 ms look-ahead, -1 dBFS, only acts on rare peaks; the recorder uses the same `Limiter`). Pitch follows the simulation speed (time scale, a sim that can't keep up). If a scene has no AudioListener, one is
  added to the main camera.
- **Levels = acoustic efficiency x a power the physics already has** (sound power -> Pa at 1 m). Efficiencies are fields on the spec assets
  (Acoustics headers; **all estimates**, set so levels land in the range of real machines, nothing measured on our rovers):
  | Part (menu) | Source and pitch | Power it comes from |
  |---|---|---|
  | DRIVE MOTORS | BLDC six-step: 6 and 12 x electrical frequency (pole pairs x shaft); brushed: 2 x segments x shaft + brush ticks; PWM tone (+2x, 3x) if < 20 kHz; bearing hiss | `electromagneticNoise` x I²R; PWM: L/R current ripple at the duty cycle; `mechanicalNoise` x friction loss (I0 kt w) |
  | GEARHEADS | per planetary stage: sun teeth x relative speed, 2x/3x, planet-pass sidebands; knock when the torque reverses (only while turning) | `gearNoise` x (load loss from the efficiency + churning); knock = torque x `backlashDeg` |
  | TYRES ON GROUND | grain clicks at the rate the tread crosses grains of `grainSize` (1-cycle clicks: crunch, not tones). Pitch = 1 / Hertz contact time of the grain on the tyre rubber (`RubberClickHz`: Shore A, grain size; 3 mm grain ~1.2 kHz, 12 mm ~300 Hz); on gravel/talus part of it is stones knocking each other (their own ring, `GrainHz`). Above ~600 grains/s the clicks blur into noise of the same pitch (packed dirt: nearly all noise; gravel: crunch); sand = smooth low hush only. Lug slap at lugs x wheel speed on rock | `rollingNoise` x rolling loss |
  | SLIP AND SCRUB | scrub noise (on rock pitch = slide speed / 1 mm texture), stick-slip squeal on rock (slide 1-60 cm/s, good grip), soil shear grains (rubber contact pitch) | `slipNoise` x slip loss |
  | IMPACTS AND RATTLE | wheel/hub thump; frame hits; suspension at its stops; loose parts rattling above 0.8 g | ½ m Δv² of the hub (> 6 g over 10 ms); J²/2m of a body collision; ½ I Δw² at a joint limit |
  | ARM STEPPERS | full-step rate and harmonics (detent), electrical frequency (a quarter of it) and 2x (phase mismatch: about half the ripple at 16 microsteps), steady (crystal step clock); each step rings the motor case (pulse train, NEMA 23 lower: the mechanical buzz), gear mesh, link collisions (J²/2m), pole slips at their (smoothed) rate = a regular grind when stalled, crash when a link breaks | `stepNoise` x ripple x torque x speed (ripple from `microsteps`); pole slip = 2 T / rotor teeth |
  | FOOTSTEPS | heel strike, crunch/hiss of the ground under the boot (`Footprints.Planted`) | ½ m v² of the heel (0.4 m/s walking, landing speed); print work x `rollingNoise` |
- **Rolling vs slip loss on soil** come from the soil model's energy balance: the ground absorbs D = -(F.v + T.w) (whole force, hub velocity
  over 4 steps, axle torque); with net traction F = H - R and slip speed vs, D = H vs + R v + side scrub gives the rolling resistance R
  (`WheelSound.RollingResistanceN`; mini rover: sand and bentonite ~0.12 x load, slickrock ~0). On PhysX contacts: rolling-resistance torque x
  speed and traction x slip speed + friction x side speed. Don't project the soil force onto the contact plane: its backward tilt is R.
- **Real hardware it is based on:** mini rover = FirmFlake `mini_rover_stm32g431cbu6` (`Core/Src/app/app_main.cpp`): L298 drivers, PWM on the
  enable pins at 1 kHz (TIM1/TIM4, 16 MHz / 16 / 1000): an audible whine; PWM on EN = fast decay (`fastDecay`); open loop with 0 = coast
  (`coastAtZero`: parked is silent, though the sim's speed loop still holds the wheel). chassis_2024's Phidget DCC1100 BLDC controllers: PWM not published,
  25 kHz assumed (inaudible). Pole pairs, inductances, stages, teeth, backlash: estimates (asset notes say so).
- **Measured** (`--audio-record`, microphone 3 m beside the rover, dB SPL): chassis_2024 on CustomDirt 59 at 0.5 m/s, 64 at 1.5 m/s, 69 in a
  point turn (scrub); URC site 58 / 63 at 0.5 / 1 m/s; mini rover 56-61 at 0.26 m/s, motors + gearheads dominate (cheap brushed gearmotors), tyres
  slickrock 33 < sand 43 < hardpack 46 < bentonite 51 < gravel 52-57. Footsteps 55-66 at the head. Spectra match the physics: chassis_2024 at
  3049 rpm has its stage-1 mesh at 501 Hz (12 x 50.8 Hz x (1 - 1/5.1) = 490), mini rover commutator ripple 1345 Hz (10 x 131), lugs 31.5 Hz.
  Synth cost ~7 ms per second of audio per wheel (Mono), on the audio thread.
- **Why it is built this way (measured, don't undo):** impacts are not taken from load jumps (rigid PhysX contacts move ±50 % of the load
  between wheels every step) nor from the hub's step-to-step acceleration (soil contacts buzz at 100 Hz with 4-15 g on the URC site; 1167
  false hits in 6 s): velocities over 2 steps (10 ms, what a tyre smooths) and > 6 g. Backlash knocks use the torque smoothed over 40 ms and
  only while the drive turns (holding still, the P loop dithers the torque sign). Grain arrivals are timed in mean gaps (a fixed-time schedule
  fired huge clicks when the rate dropped) and at least 30/s. Six identical wheels landing together added up in phase: modes are detuned per wheel.
  Three rounds of team feedback ("deep fried", fizz, rattle when parked, crackle, glorpy arm, loud turns) and what fixed each:
  **`claude/sound-model.md`** (all the details, formulas, constants, measured numbers, open issues; read it before changing `Scripts/Audio/`).
- **Tools:** `<player> -batchmode -nographics --audio-record <dir> [--audio-scene SoilYard] [--audio-record-at x,z --audio-record-heading 0]
  [--audio-record-speeds 0.3,0.6] [--audio-mic-distance 3] [--audio-trace]` drives the scene's rover (settle, slow, stop, point turn, fast, brake,
  reverse) or the arm's axes (+ a gripper stall), renders every source offline in sim time (add `--rosbridge-url ws://192.0.2.1:9`: a
  non-loopback URL skips the rosbridge auto-launch; otherwise a node on your ROS domain, e.g. joy_arm_control, can take over the arm mid-recording): `mix.wav`, `stem_<part>.wav`, `segments.csv`
  (physics + dB per part), `trace.csv` (wheel 0 per step), log lines `[AudioRecorder]`. `--audio-capture <dir>` does the same drive through
  Unity's real audio (windowed; checks spatialisation: within 3 dB of offline = Unity's centre pan law). `--audio-listen <dir>` records the
  listener during any run (e.g. `--actor-shots`). Windowed runs make sound: route them to a null sink
  (`pactl load-module module-null-sink sink_name=x`, run with `PULSE_SINK=x`, unload after).
- **Not done:** the astronaut's breathing, the command device's beep, wind/ambience (no wind model), Doppler, air absorption, reflections
  (open desert anyway), rocks hit by tyres use the generic wheel thump. Efficiencies are not calibrated against recordings of our rovers: record
  the real one at 3 m on a phone (same drive as `--audio-record`), compare dB per segment and spectra, then tune the Acoustics fields.

## Importing URDFs
Package `com.unity.robotics.urdf-importer` v0.5.2 (git URL in `Packages/manifest.json`, downloads automatically).
Copy the ROS description package into `Assets/Robots/Descriptions/`, right-click the `.urdf` and choose **Import Robot from Selected URDF
file**. Use the VHACD collider option for exact meshes (chassis and arm). Then add `MotorController` / `ArmController`
and sensors, and save it as (or into) the prefab under `Assets/Robots/`.

## Windows and macOS players
Built on Linux (cross-compiled, Mono): `tools/build_players.sh [--no-zip] [--out dir]` (all three + zips, ~2-4 min), or
`SimFlakeTools.BuildWindows` / `BuildMac` (same `-scenes` / `-out` as `BuildLinux`), `BuildAll -out-dir <dir>`, menu `SimFlake > Build ... Player`.
Needs the editor modules `windows-mono` and `mac-mono` (installed on this laptop with `unity install-modules --editor-version 2022.3.62f3
-m windows-mono mac-mono --child-modules --accept-eula`). Windows = x64, D3D11. macOS = Universal (Intel + Apple Silicon, set by reflection
in `SetMacUniversal` so the editor compiles without the Mac module), Metal, ad-hoc signed by Unity, not notarized (`xattr -cr`).
- Builds and shaders compile clean (no D3D11 / Metal errors, only third-party shader warnings). **Not run on real hardware yet.**
- ROS processes are Linux only: `RosProcess.Supported` (Linux editor/player). Elsewhere the rosbridge auto-launch logs one warning with
  `RosProcess.UnsupportedHint` (run rosbridge on Linux / WSL2 / Docker, `--rosbridge-url`), the ROS tab's node buttons say so,
  and cameras use the main rosbridge connection (no 9091 streams server). README "Windows and macOS" is the user guide.
- `SimMenu.FixDownscaledFullscreen` is Linux players only.
- Not checked on Windows / macOS: camera readback orientation (see Gotchas), `persistentDataPath` saves (should just work), the
  tessellated soil shader on Metal, performance.

## Checking your work (Claude can run all of this headless)
Other `-executeMethod` entry points in `SimFlakeTools`: `CheckMissingRefs` (opens every scene, logs missing scripts/prefabs
and broken references, exit 1 if any; run it after moving or deleting assets), `UpgradeScenes [-dryrun]` (scene migration), `ReportUnusedAssets` (see Housekeeping), and
`TestUrdfImport -urdf Assets/<copy>/x.urdf -prefab Assets/<copy>/x.prefab` (run it on a throwaway copy of a description
package without .meta files, then delete the copy).
```bash
U=~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity     # the editor GUI must be closed (project lock)
$U -batchmode -nographics -projectPath rover_sim -executeMethod SimFlake.EditorTools.SimFlakeTools.SelfTest -logFile -   # compile + JSON/frames self-test
$U -batchmode -nographics -projectPath rover_sim -executeMethod SimFlake.EditorTools.SimFlakeTools.BuildLinux \
   -scenes Assets/Scenes/TaskWorlds/WaypointTask.unity -out /tmp/simbuild/rover_sim.x86_64 -logFile build.log
/tmp/simbuild/rover_sim.x86_64 -batchmode -nographics --rosbridge-url ws://127.0.0.1:9090 -logFile player.log &   # physics/sensors without a GPU window
python3 tools/sim_check.py --drive          # topic rates + drives the rover (cmd_vel at 20 Hz) and checks odom/GPS/IMU agree
                                             # (player needs --drive-input cmdvel, or --ros-run "ros2 run drive_control wheel_speed_node")
tools/drive_bench.sh                         # drivetrain test bench (no ROS), see Drive physics and Soil model
/tmp/simbuild/rover_sim.x86_64 -batchmode -nographics --audio-record <dir>   # sound model: wavs + dB per part (see Sound model)
/tmp/simbuild/rover_sim.x86_64 -batchmode --play-shots <dir> [--play-shots-drive 1.0] [--play-shots-seconds 12] \
   [--play-shots-at x,z] [--play-shots-heading 135] [--play-shots-trace x.csv --play-shots-trace-dt 0.005]   # any scene in Play (needs graphics): the rover drives straight, the log
                                             # gets speed made good + ride roughness, <dir> gets pictures (Tools/PlayShots.cs):
                                             # 0a-0c = close-ups of the rover before it drives, then the drive and terrain views
```
For automated tests, use an isolated ROS graph so you don't publish onto the team's domain:
`ROS_DOMAIN_ID=199 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, start rosbridge yourself on a spare port, and pass `--rosbridge-url`.

## Notes in `claude/`
Detailed write-ups live in `claude/` (index: `claude/README.md`); add new ones there with a one-line pointer here.
- `claude/TODO.md`: the team's wish list with notes (more character parts, sound, lie-down pose, more task worlds). Check it before starting new features.
- `claude/urc-rules.md`: URC 2027 rules (source, summary, astronaut sub-mission), what the task worlds model.
- `claude/rosbridge-camera-starvation.md`: fast `/cmd_vel` starved by camera streams; joystick-rate "phantom" driving.
- `claude/cake/`: never open, list or search it unless the user explicitly asks for `cake/` (not when exploring or looking for context).
- `claude/sound-model.md`: the sound model in full (engine, every source's formulas and constants, tuning history from team feedback, metrics, open issues).
- `claude/perf-plan.md`: performance findings (URC site is main-thread bound), what is done, what is left (shrub LODs, instanced soil terrain, arm hulls, IL2CPP, sliders).

## Gotchas found during the Jazzy migration
- rosbridge's JSON (ujson) escapes `/` as `\/`. Envelope strings go through `RosJson.Unquote`; JsonUtility handles it in bodies.
- The imported wheel joints had velocity-drive damping 0, which produces no torque. `MotorController` sets
  `wheelDriveDamping` when it's 0 (legacy path, wheels without a `DriveWheel`).
- Skid steer slips: `turnSlipFactor` scales the effective track width for both commands and odometry. Calibrated on
  CustomDirt with the drive bench so a commanded 0.5 rad/s point turn matches: chassis_2024 2.1 (was 2.3 before the
  drivetrain model and the 86 -> 35 kg mass fix), mini_rover 2.2. Retune against the real rover if needed.
- Saving a scene writes every serialized field. Changing a default in code does NOT change existing scenes; use
  `SimFlakeTools.UpgradeScenes` (or the inspector). Same for prefabs: a field added to a component later keeps the
  default it had when the prefab was first imported, so setup code sets such values explicitly (`startupCoast`).
- `TerrainData.SetAlphamaps` before `AssetDatabase.CreateAsset(terrainData)` is lost (splat maps come back as layer 0
  everywhere). Create the asset first (`SoilYardBuilder`).
- `ArticulationBody.TeleportRoot` on a rover that has been driving can leave it tumbling (seen in the soil demo, cause
  not found). Destroy and re-instantiate instead (`DriveTestRunner.Spawn`, `SoilDemo.Teleport`).
- GPU readback row order: camera RenderTexture readback is top-row-first on OpenGL Core (Linux default) **and Vulkan**
  (`-force-vulkan`; both checked with real `/camera/image_raw` frames). `ImageConversion.EncodeArrayToJPG` wants bottom-row-first.
  See `SensorCamera.ReadbackIsTopDown`. It used to be `!graphicsUVStartsAtTop`, which made Vulkan (and so presumably D3D11 / Metal)
  images upside down. D3D11 and Metal are not checked on hardware: `--camera-readback bottom-up|top-down` overrides it.
- `Shader.Find` returns null in player builds for shaders nothing references. ArUco uses `Resources/ArucoUnlit.mat`.
- The URDF importer's `UrdfAssetPathHandler.GetRelativeAssetPath` cuts `len(Application.dataPath)` characters off any path longer than
  that, even a relative `Assets/...` one, so a relative URDF path only works when it happens to be short enough (the mini rover's was
  exactly 37 characters). Pass an absolute path to `UrdfRobotExtensions.Create` (the builder does); the symptom is "Creating asset at path
  sis_2026/Materials/Default.mat failed".
- Ubuntu 24.04 has no `libdl.so` symlink; the URDF importer's Assimp (COLLADA `.dae` only) needs it. `setup.sh` offers
  to create it. STL meshes and VHACD colliders work without it (tested: dev_arm imports to a prefab headless).
- Don't `pkill -f <pattern>` from a shell whose own command line contains the pattern. It kills itself.
- Stopping Play while the launch shell is still reading `~/.bashrc` used to interrupt RoverFlake2's `setup.bash`
  halfway (so no `ROS_DOMAIN_ID`/RMW) and leave an orphaned rosbridge on domain 0 that every later Play connected to.
  `RosBridgeLauncher` now runs with `set +m` and SIGKILLs the whole session on stop. If topics vanish, check the
  `[rosbridge] starting rosbridge (... ROS_DOMAIN_ID=...)` line in the Console.
- The arm listens on `/arm/command` directly (needs `rover_msgs`, i.e. RoverFlake2 sourced for rosbridge). The sim has no
  limit switches or differential wrist: 'H' drives axes back to the URDF zero (driving into a joint limit stalls the stepper and
  loses steps, like the real one), motor-space commands are treated as axis space.
  The HMI's status panels read `/arm/moteus_feedback`, which the sim does not publish (yet).
- Terrain shaders hit the 16 sampler limit in some light variants (the error only shows in a player build log: "maximum
  ps_4_0 sampler register index (16) exceeded"). `SoilTerrain.cginc` therefore declares layer textures with
  `UNITY_DECLARE_TEX2D` and lets the normal maps and the ground-colour map borrow their samplers. Don't add `sampler2D`s there.
- The scenes' `CompressedCameraCapture` components are disabled (team choice); enable them for a JPEG feed.

## Housekeeping
- `Library/`, `Temp/`, `Logs/`, `UserSettings/`, `Builds/` are local only (gitignored).
- `Assets/ThirdParty/TerrainSampleAssets` (Unity's free Terrain Sample Asset Pack, ~1.9 GB) is kept whole on purpose: the brushes,
  heightmaps and extra plants are for future worlds. Deleted assets can be restored from history with
  `git checkout <commit> -- <path>`; slimming clones would need a history rewrite (team decision, not done).
- Before deleting assets, run `SimFlakeTools.ReportUnusedAssets -check "Assets/<folder>,..." -out unused.txt`. It follows
  dependencies from everything SimFlake uses (scenes, Robots, Worlds, Scripts, Resources...) plus the files the builders
  load by path (`PathLoadedAssets()`; add to it when a builder or `tools/` script loads something new by path).
  Delete each file together with its `.meta`, then run `CheckMissingRefs` and the builders.
