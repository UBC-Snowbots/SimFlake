# Chassis breakage (wheels, bogies, rockers, mast)

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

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
  `DriveWheel.Detach()`: no drive, no tyre model (it only sounds when it knocks on the ground), colliders on Default and colliding with soil terrains/stones again.
  Sensors on it go offline (`RobotDamage.Apply` checks `ChassisBreakage.OnRover`). Parts on a part that came off (`carried`: no
  more load checks) stay on the debris. `RockerDifferential` lets go when a rocker is gone.
  **FIX CHASSIS** (ROVER AND WORLD > CHASSIS, ADVANCED > ROVER BODY > BREAKAGE, `ChassisBreakage.Repair`) puts the same objects
  back at their rest pose (and what came off with them), reconnects, re-ignores self-collisions. Toast + `[ChassisBreakage]` log line.
- ADVANCED > ROVER BODY > BREAKAGE: each part's load now / peak (% of its limit), RESET PEAKS.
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

**Effects and sound (2026-12-27):** `DamageParticles.cs` (part of `DamageEffects`): sparks, dust, a part's burst come from shared pooled systems; plumes, shorts and fire belong to their part. Unity's particle
drag is a constant braking unless `multiplyDragByParticleVelocity` is on (smoke stood still in a ball without it). Particles aren't lit: colours are multiplied by `SceneLight()`.
A detached wheel's drive and tyre are silent, but the break and every knock of the part on the ground sound (`DebrisSound`).
