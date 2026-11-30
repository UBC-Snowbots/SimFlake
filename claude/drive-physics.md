# Drive physics (drivetrain model)

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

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
