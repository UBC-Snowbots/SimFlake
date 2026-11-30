# Gotchas (found during the Jazzy migration and since)

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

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
- The project is in **Gamma** colour space: `Material.SetColor` takes the colour as is. Don't pass `Color.linear` (emission came out dark).
- ConfigurableJoint linear limits are symmetric about the anchor (put the anchor at mid-travel), and a small `contactDistance` lets a fast
  light body run ~0.3 mm through the limit in one 5 ms step: use a large one (keys use half the travel).
- Shooting a keyboard makes it freak out and rebuild itself. **That's wanted** (team, 2026-11-30); see `claude/props.md`, "Shotgun bug".
