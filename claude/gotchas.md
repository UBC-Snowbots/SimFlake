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
- **Taking a link out of an articulation, or putting one in** (`SetActive`, `SetParent`), makes Unity build the whole articulation anew, at once, with every joint
  at 0: one step later all links jump to their zero pose (a bent arm stretched out and broke into five pieces; the rover's bogies and wheel angles went to 0 too). Wrap it in
  `ArticulationMemory.Of(body)` ... `Restore()`, same frame. In the part that was switched off and on, `matchAnchors` also moves the joints' zero to the pose of that moment; `Restore` undoes that.
  And after moving a rover by hand call `ArmBreakage.Moved()`: its loads come from position differences (5 cm in one step = 288 N m on the base). Test: `arm_test.sh`, `bent` (2026-12-14).
- **Solver iterations:** putting a link into an articulation also sets its root back to the project's 6 / 1 (taking one out doesn't). Until 2026-12-14 every rover with a mounted arm ran at 6 / 1 instead of 30 / 20;
  `ArticulationMemory` and `ArmController.Start` keep them now (+0.22 ms per physics step, chassis_2026 + arm). PhysX solves what it batches together with the highest count among it: a second arm at 30 / 20 in the scene
  (ArmScene's own) hides the difference, so compare with `--arm-test-alone` / `--arm-test-solver 6,1` (`arm_test.sh`; `solvertime` = ms per step).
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
- ConfigurableJoint linear limits are symmetric about the anchor (put the anchor at mid-travel). PhysX only enforces a limit that is
  within `contactDistance` of the body at the start of a step, so a light part pushed hard crosses its whole range in one 5 ms step and
  runs through the far stop (a button cap under 8 N went 16.7 mm on a 4 mm stroke). Use a `contactDistance` larger than the whole range
  (`PropJoints.Always`): both stops are always in the solver. The keyboard's keys use half the travel and only get away with it
  because a finger's force ramps up.
- **PhysX's twist is the opposite sense to Unity's rotation** about a ConfigurableJoint's x axis (`PropJoints.TwistSign = -1`). With the
  wrong sign every one-sided angular range is mirrored. Unity also clamps angular X limits to ±177°. So build a turning part at the
  middle of its range with symmetric limits, then turn it to its start (`RotaryControl`); that doesn't depend on the sign at all.
- After creating a joint, set a start pose on the **Rigidbody** too (`body.rotation`), not just the transform: an interpolated body
  kept its own pose, and knobs started at mid-range.
- An implicit spring (`PropJoints.ImplicitSpring`) needs the other forces acting this step (`fExt`). Without them a spring holding a
  static load reads 1 + k dt²/m too soft (~3x on an 8 g button cap).
- Float precision far from the origin: at ~850 m positions resolve ~0.06 mm, so mm-scale mechanisms misbehave under slow pushes
  (a key jumped 2 mm after "sticking") and faces < 1 mm apart z-fight (the chassis_2026 fans flickered). The URC scene is shifted
  so its task area is at the origin (`claude/urc-site.md`); keep detailed work within ~100 m of the origin. ArmTestRunner still
  tests at (4000, 0, 4000) (~0.5 mm).
- TextMesh labels must not use `font.material`: its GUI/Text Shader doesn't depth-test, so labels drew through walls and props in
  camera images. Builders use `WorldText.Material(font)` (Resources/WorldText.mat, shader SimFlake/WorldText). Scenes built
  before that are fixed when they load (`WorldText.FixLabels`, logs `[WorldText] n labels moved`).
- `Unity -version` is the editor's own flag (prints its version and quits, no log, no build): our build flag is
  `-simflake-version`. Setting `PlayerSettings` in a build script makes Unity re-save ProjectSettings.asset (new default fields):
  write build-time data into the built player instead (`StreamingAssets/simflake-version.txt`).
- Unity's `Input` doesn't see keys while an IMGUI text field has the keyboard (Linux player), and a key that opens a text field
  arrives as an IMGUI event a frame later: text entry (the chat line) must use IMGUI key events only.
- `pkill -f <pattern>` / `pgrep -f` match the shell running them when the pattern appears anywhere in the command (also later in
  the same command line): stop test players by PID.
- **A lead-in must be one convex piece with its block.** A bevel as its own collider leaves a seam that sliding parts catch on (2026-12-12).
- **Gripping small jointed parts:** `maxDepenetrationVelocity` of 0.1 m/s lets squeezing pads sink through them. Use ~3 and 32 solver iterations, and
  check the pad gap against the part's real thickness: a test can pass with the pads inside the part.
- **`Rigidbody.Sleep()` on a part about to be touched** makes it a wall: PhysX only wakes it when the pair is new (~1 cm off), not on contact (`PropTouch`).
- **`Quaternion.Angle` reads 0 below ~0.2 deg**: use the quaternion's vector part for small angles.
- **`Resources.GetBuiltinResource<Mesh>("Cylinder.fbx")` has radius 1**, the cylinder primitive's mesh 0.5 (its file is `New-Cylinder.fbx`). Take the mesh from a primitive.
- **Update the URC site's staged props and then its tasks:** `UpdateServicingFromCommandLine` replaces the staged group, so the autonomy task's object list
  points at nothing until `UpdateTasksFromCommandLine` runs (seen: both landers shown in the servicing task).
- **Editor aborts at start with `ToFileDescriptor ... fd < sysconf(_SC_OPEN_MAX)`** (2026-12-12, once): Unity's compiler pipe, before any of our code ran. Run it again, and check
  that the step you asked for really happened.
- **PhysX spherical articulation joints blow up when a link beyond them turns through 180 deg** (2026-12-12, first version of the arm's flex): use hinges in series. `arm_test` `roll` guards it.
- **`immovable`, `solverIterations` set on an inactive articulation don't stick:** set them after `SetActive(true)`.
- **Improved patch friction gives a pinched light body about half the set friction** (0.5 for 1.0, rigid bodies and articulations alike; iterations don't matter). Without it a box or rod gets the full
  value, but wheels then exceed Coulomb. The gripper's pads are set to 2x instead; `arm_test` `slip` measures it.
- **A body passes on at most inertia x `maxAngularVelocity` per step:** a spring torque on a tiny lever (2.5 g toggle, 5e-7 kg m^2) reached the finger at 1/7 of its value. Give such parts an inertia floor.
- **A contact-modified terrain loses thin parts:** shifting a fingertip's contacts down works only until its middle is under the surface. Drop those contacts and put a hidden box underneath (`ArmInSoil`).
- **A failed build leaves the old player:** check the log for `error CS` before believing a run.
- **Set `hasModifiableContacts` before the other body's first physics step:** PhysX decides when the pair is made and keeps it. A component added in `Start` gets its first `FixedUpdate` a step late when a
  frame runs several steps, so do it in `OnEnable` (2026-12-13: the arm stood on soil terrain only when the CPU was busy).
- **A link taken out of an articulation (`SetActive(false)`, reparenting) zeroes every joint's `jointPosition`** in what is left, at the pose it is in: drives that hold old targets then yank it apart (`TODO.md`, bent arm).
- **An ignored contact (`IgnoreContact`) can still report an impulse** in `OnCollisionStay`, a leftover value: skip such pairs when adding up forces (`ArmInSoil.Drops`).
- **`ContinuousDynamic` makes energy on a spinning body** (2026-12-14: a hammer dropped from 1 m gained up to 70 J in one contact, with hardly any contact impulse reported): use `ContinuousSpeculative`.
- **A `TerrainCollider` changed or moved at run time:** a resting pair keeps its old contacts until one of them moves, and a hull gets no contact before it is inside the heightfield. `Physics.IgnoreCollision` is forgotten when a
  collider is switched off. More of this: `arm-soil-plan.md`, Traps.
- **Changing the layer collision matrix wakes every body:** do it in `RuntimeInitializeOnLoadMethod(BeforeSceneLoad)`.
- **Adding up `|v| dt` counts the solver's jitter as travel** (mm per second): count net movement (`Travel` in `SoilPush.cs`).
- **Mono works float expressions out in double** and rounds only when it stores the result. A Burst (or any float-only) port of a sum like
  `a * (b - c)` or `m10*x + m11*y + m12*z + p` differs in the last bit unless it is written in double and cast once (ToolRig volumes moved by
  0.0002 cm³; `ToolSoil.Kernels`, 2026-12-21).
- **A static heightfield that moves every few steps disturbs an articulation near it even with every contact dropped** (contact modification):
  the rover sat 5 mm higher and the arm missed by 2 cm (2026-12-21, tried for `RoverGround`). Free rigidbodies on such a ground are fine (`SoilProp`).
  For an articulation, shift the contacts it already has (`ModifiableContactPair.SetSeparation`) instead.
- `ModifiableContactPair.GetNormal` points from the other collider towards `colliderInstanceID`'s (checked on 8848 frame-terrain contacts).
