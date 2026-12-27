# In-game menu (Esc), cameras, rover swap, ADVANCED page, local saves

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

`Scripts/Tools/SimMenu.cs`: **Esc** in Play / a player opens a menu with eight tabs plus ADVANCED (CHARACTER is the character creator: see Actors; NETWORK, the last, hosts / joins a multiplayer session: `Tools/SimMenuNet.cs`, see `claude/multiplayer.md`; on a client SOIL, ROVER AND WORLD and ROS are the host's and say so; in a session other players' names float over their astronauts, **Enter** opens the chat line, NETWORK has the players (host: KICK), a chat box and SERVE DOWNLOADS). Tab switches to the astronaut (see Actors; a multiplayer client starts as its own astronaut and Tab toggles it with following the rover). CONTROLS lists every hotkey except the menu's own
(Esc, Q/E) and greys out the ones the scene lacks; add new hotkeys to `SimMenu.Hotkeys()`. CAMERA has free/follow camera, Unity quality level, AA,
shadows, terrain detail, frame cap and the rover cameras' ROS resolution/rate/JPEG. SOIL has quality, PHYSICS RATE (50-500 Hz for all physics, `Tools/PhysicsRate.cs`, see `claude/soil.md`), ruts, ARM AND PROPS MOVE SOIL (on/off at run time for A/B: gripper, push back and props together, `SoilTools.ArmAndProps`; off = the gripper on the hidden hard layer, props on the terrain's collider; `arm-soil-plan.md` phase 5) and soil ms/step. ROVER AND WORLD swaps the rover (ROVER > MODEL), shows the arm, has an ENVIRONMENT section
(the scene's `SkyEnvironment` time of day and weather, no hotkeys on purpose) and loads another scene of the build (a world with several tasks,
`TaskSite`, has a row per task, e.g. `UrcAutonomySite · ASTROBIOLOGY`, `· SERVICING`; see `claude/astrobiology.md`). ROS (`Tools/SimMenuRos.cs`)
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
  SOIL (`SoilWorld` knobs, every `GroundSpec` + its PhysicMaterial, "clear ruts + apply"; ARM AND PROPS IN THE SOIL: bearing and drag scale 0.25-4, `ToolSoil.BearingScale` / `DragScale`, not the wheels, put back on quit), PHYSICS (time scale, physics step, gravity).
  Nothing is saved: spec assets, PhysicMaterials and global physics settings are put back in `OnApplicationQuit` (so in the editor
  a test never changes the project), components reset with Play mode. Spec knobs come from the fields by reflection ([Header] =
  sub-heading, [Tooltip] shown on hover, [Range] = slider), so new spec fields appear without menu changes; fields only used at
  setup (wheel radius, collider shape, motor inertia) are read-only. Tyre changes rebuild the tyre model (`DriveWheel.ReconfigureSoil`).
  `--sim-menu-shots` saves each page and checks that doubling the motor supply voltage doubles top speed and RESET ALL undoes it.
- **Arrow keys drive the rover** (on a multiplayer client they go to the host, which drives only with NETWORK > PLAYERS MAY DRIVE; on by default; toggle, speed 1.0 m/s and turn rate 1.2 rad/s (defaults since 2026-12-05, the user's call; were 0.5 and 0.8) in CONTROLS > KEYBOARD DRIVE, Shift = x2).
  For quick tests without ROS. `SimMenu.KeyboardDrive` calls `MotorController.CmdVelCallback` only while a key is held (+ one stop
  on release), so ROS `/cmd_vel` still works. It drives the followed / selected rover. `CameraOrbit` (SampleScene) ignores the arrows while it is on.
  `--sim-menu-shots` drives 3 s forward + 2 s left through the same path and logs the distance and turn.
- **Camera feeds** (`Tools/CameraFeeds.cs`, menu part `Tools/SimMenuFeeds.cs`): look through any sensor camera (every camera with an
  `RGBCameraCapture` / `CompressedCameraCapture`: rover camera, arm camera, each astronaut's suit camera). CAMERA tab, top: a live
  thumbnail per feed (320 px wide, one camera re-rendered per frame, only while the tab is showing) plus GAME VIEW; a click closes the menu
  and fills the screen with that feed. **F6** / Shift+F6 step through the feeds and the game view in play. What is shown is the topic's own
  render (`SensorCamera.Render` at the stream's resolution, so it is shared with the publisher in the same frame), letterboxed, with a
  caption bottom-left. A camera with raw + JPEG streams is one feed (raw unless only the JPEG stream is on). While a feed is up the game
  view camera keeps running (Camera.main drives audio, soil and stone detail, the astronaut and free camera still move) but culls
  nothing and clears to black, set in `Camera.onPreCull` and put back in `onPostRender` for each render, so no camera is left
  changed. The feed is drawn at GUI.depth 100, under F7/F8 and the menu; actor HUD and name tags are hidden (they belong to the game
  view). A feed is remembered by topic, so it survives a rover swap; the death view drops it. `--sim-menu-shots` saves `feed_<i>_<topic>.png`.
- **V** toggles `FollowCamera` (third person, on the MainCamera: RMB orbit, scroll zoom, R swings behind the rover, T next rover). Critically damped springs on heading,
  height, zoom; look-ahead with speed. The rover's bodies move in 5 ms physics steps and frames don't: the camera is worked out at the physics time and the
  rest of the frame's motion added back, so the rover stands still in the picture (0.10 px of shake at 60 Hz, was 0.41) and the ground takes the steps.
  Obstacles: a 0.35 m probe eases it in, a 0.12 m one is the limit, 0.25 s hold before it lets go; loose small things and posts under 0.3 m wide are ignored.
  Off = `FreeFlyCamera` (glides to a stop), added if the scene had none. Camera scripts ignore input while `SimMenu.IsOpen`.
- **`CameraFlight`**: Tab, V, T and the astronaut's first / third person switch fly the picture from the old view to the new one (0.36-0.55 s, minimum jerk, arches over what is in the way; blocked or over
  30 m: a 0.32 s dissolve; any input speeds it up). The camera's transform is the flight's only between onPreCull and onPostRender: every other script reads
  the new pose from the first frame on (aiming, sound, soil detail). Off in `-batchmode` unless a test turns it on. A new way of changing the view calls
  `CameraFlight.Begin()` before it moves the camera.
- **`SimMenuMotion.cs`**: everything that moves in the menu (open 0.14 s, close 0.10, tab 0.12, sliding highlights, button hover / press / flash, up to 4 stacked toasts, the
  cover while a world loads). Input is taken from the first frame. Use `Btn` / `Seg` rather than `GUILayout.Button`. Rich-text colours ignore `GUI.color`'s alpha,
  so text is uncovered (`Cover`), not faded. `SettleUi()` finishes everything: call it before taking a picture. `Ease.Dt` is the clock (unscaled, follows
  `Time.captureDeltaTime`; Unity's own `unscaledDeltaTime` does not).
- CAMERA > WHEEL DUST (`WheelDust`, `--wheel-dust off|low|high`, default low): fines off the wheels from slip power, speed and ground type. Not in the sensor cameras.
  Host / single player only (a client's rover has no wheels that compute soil).
- Look: original "field PDA" style, drawn with IMGUI. Textures are generated in code, so there are no image assets.
- Pictures: `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --sim-menu-shots <dir>` saves the follow view
  plus one PNG per tab, then loads the next world of the build (follow camera kept) and saves that, then quits. It needs a **windowed** run: OnGUI never runs in `-batchmode`, and a batchmode
  backbuffer reads back blank.
- Linux players: fullscreen below the desktop resolution ("downscaled viewport" in the log) offsets the mouse, so IMGUI clicks
  miss. `SimMenu` switches such a player to the desktop resolution at start. Any `-screen-width/-height` run is saved to
  `~/.config/unity3d/DefaultCompany/rover_sim/prefs` and reused by the next normal launch, so restore that file after test runs.


## Local saves
`Scripts/Saves/LocalSaves.cs`: named saves on this computer for anything the sim lets people keep. One folder per kind
(`LocalSaves.Characters` = `characters` so far), one JSON file per save, in `~/.config/unity3d/DefaultCompany/rover_sim/saves/<kind>/`
(`--save-dir <dir>` for tests). Each file is an `Envelope<T>`: `format` "simflake-save", `kind`, `name`, `version` (per kind: bump it when
the data class changes in a way old files can't follow), `saved` (UTC), `app`, then `data` (the [Serializable] class through JsonUtility),
readable and editable by hand, so people can copy saves to each other. API: `Save<T>(kind, name, data)`, `Load<T>`, `List(kind)` (newest
first, cached until that kind changes; `Changed` event), `Find`, `Exists`, `Delete`. File names are the save name with unsafe
characters as `_`; writes go to a `.tmp` first. New kinds of save: a kind name + a data class, no changes here. A shared or online store
later only has to replace this class. `CharacterLook`'s `character.json` (the look being worn) is separate: it is the auto-save.
