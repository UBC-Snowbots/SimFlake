# SimFlake: notes for Claude (and humans)

Unity simulator for the UBC Snowbots rover. It talks to the ROS 2 **Jazzy** stack in
[RoverFlake2](https://github.com/UBC-Snowbots/RoverFlake2) on **Ubuntu 24.04**, so the team can test rover software
(drive, autonomy, arm, URC tasks) without the rover. Claude Code reads this file every session: keep it short. Details
live in `claude/` (index below); put new write-ups there with a one-line pointer here.

## Requirements

Hard requirements (don't break these):
- Runs on Ubuntu 24.04 with ROS 2 Jazzy and works with RoverFlake2 (same topics as the real rover where possible).
- Keeps every current feature: GNSS, RGB cameras, IMU, drive control, URDF prefabs of the arm and chassis,
  task worlds, ArUco markers, lidar, wheel/joint odometry.
- URDFs can still be imported as prefabs with as little work as possible (Unity URDF-Importer, `claude/robots.md`).
- Unity assets (Asset Store etc.) can be added and reach everyone else through git. Commit them under `rover_sim/Assets/ThirdParty`
  (Unity imports packs at the `Assets/` root; move the folder in the editor).

Design philosophy:
- **ROS compatibility first:** the sim stands in for the real hardware nodes (same topics, message types, contracts, frame ids),
  so RoverFlake2 runs unchanged against it.
- **Realism from physics, not tuning:** drivetrain, soil, tyres, arm steppers, breakage and even sound are computed from
  physical models with datasheet / literature numbers. Estimates are marked as such; nothing is calibrated against the real
  rover yet. Measure before and after a change (benches, rigs, logs) and record numbers in the notes.
- **Performance and ease of use:** a new member only installs Unity Hub, clones SimFlake, runs `./setup.sh`, adds `rover_sim`
  in Unity Hub and installs the Unity version it asks for. Keep it running well above real time on a laptop.
- **Few dependencies:** don't add packages or ROS nodes we don't need. No native plugins. (Burst, added 2026-12-21 at the user's request, compiles
  the soil tools' hot loops; same results without it: `--no-burst`.)
- **Generated, not hand-edited:** worlds, prefabs and setups come from editor builders (`Scripts/Editor/`). Change the builder
  and rerun rather than editing generated objects.

Roadmap (wanted, not started; don't do these unless asked; more in `claude/TODO.md`):
- RGBD camera that mimics the RealSense cameras (color + aligned depth + camera_info, RealSense topic names).
- Standalone player members can open without Unity: started (title screen, Linux/Windows/macOS builds). Still wanted: more
  settings on the title.

## How it fits together

```
 RoverFlake2 nodes  <-- DDS (any RMW / domain) -->  rosbridge_websocket  <-- WebSocket JSON :9090 -->  Unity (rover_sim)
```
- **ROS connection = rosbridge** (`ros-jazzy-rosbridge-suite`, the only ROS-side dependency). The Unity side is our own small
  client in `Scripts/Ros/`. Unity starts rosbridge on Play if nothing is on 9090 (plus `rosbridge_streams` on 9091 for cameras,
  see `claude/rosbridge-camera-starvation.md`), with the launching terminal's env or `bash -i` (`~/.bashrc`), and sources the
  RoverFlake2 workspace if `rover_msgs` isn't found (`Ros/RosProcess.cs`; nodes started from the menu: `Ros/RosNodeRunner.cs`).
- **Why not Ros2ForUnity / ROS-TCP-Connector?** Ros2ForUnity (used before) ships per-distro native binaries and only supports
  Humble (that broke the sim on Jazzy); ROS-TCP-Endpoint isn't packaged for Jazzy. rosbridge is packaged and RMW/domain agnostic.
- **rosbridge bandwidth:** raw 640x480 @ 30 Hz fine, 720p ~15 Hz, 1080p ~6 Hz. Raw cameras default to 640x480; high-res feeds use
  `CompressedCameraCapture` (JPEG). Each camera stream has its own WebSocket. Keep the `Ros.Advertise/Subscribe` API so a native
  transport could replace it later.
- **Unity 2022.3.62f3 LTS**, built-in render pipeline. To upgrade, change `ProjectSettings/ProjectVersion.txt` via the editor and rerun the checks.

## Writing sim code

```csharp
using SimFlake.Ros;
var pub = Ros.Advertise<sensor_msgs.msg.Imu>("/imu/data");               // in Start()
pub.Publish(msg);                                                         // any thread; drops if not connected/behind
Ros.Subscribe<geometry_msgs.msg.Twist>("/cmd_vel", msg => { ... });       // callback runs on the main thread
```
- Messages live in `Scripts/Ros/RosMessages.cs` as `[Serializable]` classes whose **field names match the ROS .msg exactly**.
  Fixed-size arrays must be created at the right length. Big `uint8[]` fields implement `IBinaryMessage` (see `Image`).
  Custom `rover_msgs/...` types work if RoverFlake2 is sourced for rosbridge.
- Timestamps: `RosTime.Now()` / `RosTime.Header(frame)`, wall-clock (no `/clock` yet).
- Coordinates (`RosFrames`): Unity x = east, y = up, z = north; ROS world = ENU, body = FLU. Use `RosFrames.UnityToEnu`,
  `UnityToFlu`, `UnityRotationToEnu`. Unity angular velocities are left-handed: negate after converting (see `ImuSensor`).
- A MonoBehaviour's class name must equal its file name. Scenes reference scripts by the `.meta` GUID: when rewriting a script keep
  the file, its `.meta` and serialized field names. Never delete `.meta` files.
- Changing a field default in code does NOT change existing scenes or prefabs (they store every serialized field). Use
  `SimFlakeTools.UpgradeScenes`, the inspector, or set the value explicitly in setup code.
- `SimFlake` editor menu: `World Generation` / `Environment` submenus, then build/test tools. Put new `[MenuItem]`s in the matching
  submenu (priorities 100s / 200s / 300s). New files only show in an open editor after it refreshes (Ctrl+R).

## Topics (what RoverFlake2 sees)

| Topic | Type | Script |
|---|---|---|
| `/left_wheel_speeds`, `/right_wheel_speeds` (sub) | Float64MultiArray | `MotorController`, default DRIVE INPUT: stands in for RoverFlake2's `motor_control_node` (`/cmd_vel` then needs `wheel_speed_node`, Esc > ROS) |
| `/cmd_vel` (sub) | Twist | `MotorController`, DRIVE INPUT = /CMD_VEL DIRECT (`--drive-input cmdvel`): skid-steer, stops 0.5 s after the last command |
| `/drive/feedback` | rover_msgs/DriveFeedback | `MotorController`, 1 Hz |
| `/odom`, `/wheel_joint_states` | Odometry, JointState | `MotorController` (`odom` -> `base_link`) |
| `/imu/data` | Imu | `ImuSensor` (on `chassis_link`) |
| `/gps/fix` | NavSatFix | `LocationStuff`: origin 49, -123 (per-scene override); 1 unit = 1 m |
| `/scan` | LaserScan | `HorizontalLidarScanner`: 10 Hz, CCW, +inf = no hit |
| `/camera/image_raw`, `/camera/camera_info`, `/camera/image/compressed` | Image, CameraInfo, CompressedImage | `RGBCameraCapture`, `CompressedCameraCapture` |
| `/arm/command` (sub) | rover_msgs/ArmCommand | `ArmController`: same contract as the real arm driver ('V','P','S','Z','H','G'); legacy `/arm/sim_command`, `/arm/ee_command/sim` |
| `/joint_states`, `/arm/sim_feedback`, `/arm/camera/*` | JointState, Float64MultiArray, Image | `ArmController`, arm camera |
| `/astronaut/camera/*` | Image, CameraInfo | astronaut suit camera (multiplayer host: `/astronaut2/...` for each joined player's) |
| `/chatter` / `/listener` | String | `testnode` (connection test) |
| `/sim/keyboard/key`, `/sim/keyboard/typed`, `/sim/keyboard/clear` (sub) | String | `KeyboardRos`: sim-only ground truth for typing autonomy (Warehouse panel keyboard) |
| `/sim/hammer/pose`, `/sim/hammer/lifted` | PoseStamped (`sim_world`), Bool | `HammerRos`: sim-only ground truth for Fetch / Give (URC site and Warehouse floor hammer) |
| `/sim/lander/joint_states`, `/sim/lander/events`, `/sim/lander/{key,tube,cache,coupler}_pose` | JointState, String, PoseStamped | `LanderRos`: sim-only ground truth for the mock lander (locks, valve, controls, drawer, panel, fuel inlet, cache, the loose objects) |

Exact contracts (wheel speed signs, clamps, ramps, feedback layout, arm commands) and rosbridge launch details: `claude/ros.md`.

## Folder layout (`rover_sim/Assets`)
```
Robots/        Chassis/ (chassis_2024, mini_rover, chassis_2026 prefabs), Arm/, Descriptions/ (URDF packages), Drivetrain/ (spec assets)
Actors/        astronaut materials; prefab Resources/Actors/Astronaut.prefab, part library Resources/Actors/CharacterParts.asset
Prefabs/Props/ props we place in worlds (ArucoMarker_75cm, Keyboard/: K552 prefab, switch spec, material templates; EPaper/: display; Hammer/: rock pick; Lock/: lock + key)
Scenes/        TitleScreen, TaskWorlds/ (UrcAutonomySite, BadlandsTraversal, WaypointTask), ChassisPlayground, SoilYard, Warehouse, ArmScene,
               SampleScene, Tests/DriveTest
Worlds/        per-world data (Generated/ = builder output, wiped on rebuild; UrcSite/Source = processed real data, keep), Skies/
Scripts/       Actors/, Audio/, Props/ (keyboard, e-paper display, rock pick hammer, Lock/, Lander/ controls, ArUco tag, IPressable, ITurnable, PropJoints, PropGeometry), Net/ (multiplayer), Ros/, Robot/ (motors, arm, breakage, Drivetrain/, Damage/), Soil/, Sensors/, Environment/,
               Tools/ (menu, cameras, test runners), Saves/, Editor/ (builders, SimFlakeTools)
Materials/, Shaders/, Resources/   ours
ThirdParty/    Asset Store / downloaded packs, unchanged
TextMesh Pro/  stays at the root
```
Builders and `SimFlakeTools.PathLoadedAssets()` load some assets by path: grep for `"Assets/` before moving things. Move assets with
their `.meta` (editor, or `AssetDatabase.MoveAsset`), then run `CheckMissingRefs`.

## Robots, worlds and systems (read the note before working on one)

- **Rovers are prefabs** (`chassis_2024`, `mini_rover`, `chassis_2026`; `Arm.prefab`). Change the rover in the prefab, not in a
  scene. One rover per scene (they share topics). mini_rover and chassis_2026 are generated from RoverFlake2's URDFs by
  `MiniRoverBuilder`. Prefabs, builders, adding a robot, importing URDFs: `claude/robots.md`.
- **Worlds** are generated by builders: ChassisPlayground features, sky / time of day / weather (`SkyEnvironment`),
  BadlandsTraversal: `claude/worlds.md`. `TaskWorlds/UrcAutonomySite` is the real URC site built from USGS lidar + aerial
  photos, with soils and physically modelled stones, shifted so the C2 area is at the Unity origin (float precision): `claude/urc-site.md`.
  It holds three tasks, picked on the title (TASK) or with `--task`: AUTONOMY (default), ASTROBIOLOGY (own C2 830 m away, 0.5 km site
  staked, NRCS soil survey; `TaskSite` re-centres the world on the task's C2): `claude/astrobiology.md`, and SERVICING (the autonomy C2,
  the mock lander 90 m south; drawer, panel, fuel hose, tube and cache all work): `claude/servicing.md`. URC rules and what the sim models: `claude/urc-rules.md`
  (read before anything task-related). Course objects to recreate (lander, delivery objects, ...): `claude/urc-interactables.md`.
- **Props** (interactable course objects, built in code; LMB presses, Shift+LMB pulls, the mouse wheel turns) and the **Warehouse** world that holds them: `claude/props.md`.
  Done: the K552 keyboard (physical keys, Outemu Blue clicks), the keyboard panel with ArUco tags and the Waveshare 4.2" e-paper launch-key display, the KEILEOHO rock pick hammer
  (URC Fetch/Give: mass from its shape, clang/thud from its modes, `--hammer-test`), the two tubular cam locks and their key (1 cm tags,
  pins, capture, 90° turn) on the mock lander with a ¼-turn valve, buttons, guarded switches and knobs (`--lander-test`; its shape is the real one's, measured on photos);
  drawer, latched panel, cache, sample tube, cam-lock fuel hose (`claude/servicing.md`; `--servicing-test` = a friction-only gripper does every job, `--servicing-rig arm` = the arm does).
  The lander, a hammer and an AR post are also staged by the C2 in the URC site; `--servicing-photo` poses the rover, arm and astronaut for pictures.
- **Title screen** (build index 0: pick world, rover, configuration, time of day): `claude/title-screen.md`.
- **Esc menu, cameras, rover swap, ADVANCED tuning page, local saves**: `claude/sim-menu.md`. Arrow keys drive, V = follow camera,
  Tab = astronaut, F6 = look through a sensor camera (or click one in CAMERA), F7 perf HUD, F8 wheel HUD, F9 soil quality.
- **Drive physics:** motors, gearheads and speed controllers from datasheets drive the wheels; tyre model against colliders by rays;
  dead motors; the frame meets the soil, not the terrain's collider (`RoverGround`); drive bench: `claude/drive-physics.md`.
- **Soil:** deformable ground with Bekker/Janosi-Hanamoto terramechanics (ruts, sinkage, lug shear), rendered with tessellation:
  `claude/soil.md` (includes how it was built and mistakes not to repeat).
- **Arm** (the old stepper arm; don't model the Maxon one yet): stepper motors with lost steps, backlash, flex, gripper squeeze, Newton-Euler breakage, mounting on the rover: `claude/arm.md`. The gripper moves the sand it
  reaches into, the sand pushes back, and props lie in it (`SoilProp`) and are picked up off it, loose grains fly and it scrapes (Esc > SOIL switches it off for A/B); open: phase 5's speed budget in `claude/arm-soil-plan.md`.
- **Chassis breakage** (wheels, bogies, rockers, mast come off under load): `claude/chassis-breakage.md`.
- **Playable astronaut** (character creator, items, footprints in soil, K = go limp as a ragdoll / get up): `claude/actors.md`.
- **Sound** is synthesised from the physics (no audio files): `claude/sound-model.md`.
- **Performance** (URC site is main-thread bound; F7 HUD, `--perf-bench`, detail knobs): `claude/perf-plan.md`.
- **Windows / macOS players** (cross-built from Linux, untested on hardware; ROS processes are Linux only), **releases**
  (`tools/release.sh vX.Y.Z [--publish]`: GitHub releases), the **launcher** people download once (`launcher/`, its own small
  Unity project: installs and updates the game and itself; bump `Launcher.Version` when it changes) and the in-game UPDATE
  (hands over to the launcher): `claude/players.md`.
- **Multiplayer** (LAN / ZeroTier, no external services): one host runs the world and talks to ROS, clients run the same build
  with physics frozen and show the host's rover and astronauts from snapshots. Own sync on LiteNetLib behind `INetTransport`
  (`Scripts/Net/`), UDP 9400, `--net-host` / `--net-join`, Esc > NETWORK. Phases 1-4 done (spectating; every client plays its own
  astronaut, which the host's sensors see; shared soil, props, hammer, stones, debris, sound; players drive only if the host
  allows it; chat (Enter), kick; run-time items (the shotgun) for everyone, hidden health, ragdolls, no respawn); plan, protocol,
  bandwidth, `--net-test`: `claude/multiplayer.md`. Health, damage per body part and ragdolls: `claude/actors.md`.

## Checking your work (Claude can run all of this headless)
```bash
U=~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity     # the editor GUI must be closed (project lock)
$U -batchmode -nographics -projectPath rover_sim -executeMethod SimFlake.EditorTools.SimFlakeTools.SelfTest -logFile -   # compile + self-test
$U -batchmode -nographics -projectPath rover_sim -executeMethod SimFlake.EditorTools.SimFlakeTools.BuildLinux \
   -scenes Assets/Scenes/TaskWorlds/WaypointTask.unity -out /tmp/simbuild/rover_sim.x86_64 -logFile build.log
/tmp/simbuild/rover_sim.x86_64 -batchmode -nographics --rosbridge-url ws://127.0.0.1:9090 -logFile player.log &
python3 tools/sim_check.py --drive          # topic rates + drive check (player needs --drive-input cmdvel or wheel_speed_node)
tools/drive_bench.sh                         # drivetrain bench, no ROS
tools/arm_test.sh                            # arm tests
/tmp/simbuild/rover_sim.x86_64 -batchmode --play-shots <dir>   # any scene in Play, needs graphics: drive + pictures + ride roughness
```
- Always check `build.log` for `error CS`: a failed build silently reruns the old player.
- Other `SimFlakeTools` entry points: `CheckMissingRefs` (run after moving/deleting assets), `UpgradeScenes [-dryrun]`,
  `ReportUnusedAssets`, `TestUrdfImport` (full usage and `--play-shots` flags: `claude/testing.md`). Each feature's own test flag (`--title-shots`, `--sim-menu-shots`, `--actor-shots`,
  `--chassis-test`, `--audio-record`, ...) is in its note.
- Windowed test runs (`-screen-fullscreen 0 -screen-width ...`) are needed for anything IMGUI; they overwrite
  `~/.config/unity3d/DefaultCompany/rover_sim/prefs`, so restore it afterwards.
- Use an isolated ROS graph for automated tests: `ROS_DOMAIN_ID=199 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, your own rosbridge on
  a spare port, `--rosbridge-url`. (`--rosbridge-url ws://192.0.2.1:9` = no ROS at all.)

## Notes in `claude/` (index: `claude/README.md`)
- `TODO.md`: the team's wish list. Check it before starting new features.
- `gotchas.md`: non-obvious traps (rosbridge JSON escaping, GPU readback row order, `Shader.Find` in players, URDF importer path bug,
  `pkill -f` killing itself, terrain shader sampler limit, ...). Skim it when something behaves strangely.
- `robots.md`, `worlds.md`, `urc-site.md`, `astrobiology.md`, `servicing.md`, `urc-rules.md`, `urc-interactables.md`, `props.md`, `title-screen.md`, `sim-menu.md`, `drive-physics.md`, `soil.md`, `arm.md`,
  `chassis-breakage.md`, `actors.md`, `ros.md`, `testing.md`, `sound-model.md`, `perf-plan.md`, `players.md`, `multiplayer.md`, `rosbridge-camera-starvation.md`: see above.
- `claude/cake/`: never open, list or search it unless the user explicitly asks for `cake/` (not when exploring or looking for context).

When a system changes, update its note (not this file) unless the change affects the overview here.

## Housekeeping
- `Library/`, `Temp/`, `Logs/`, `UserSettings/`, `Builds/` are local only (gitignored).
- `Assets/ThirdParty/TerrainSampleAssets` (~1.9 GB) is kept whole on purpose (for future worlds).
- World rebuilds rewrite tens of MB of generated assets with new GUIDs: commit rebuilds sparingly.
- Before deleting assets, run `SimFlakeTools.ReportUnusedAssets -check "Assets/<folder>,..." -out unused.txt` (follows dependencies
  plus `PathLoadedAssets()`; add to it when a builder loads something new by path). Delete each file with its `.meta`, then run
  `CheckMissingRefs` and the builders.
