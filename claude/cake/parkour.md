# Parkour mode (secret, astronaut)

Moved here from `claude/actors.md` (2026-11-30). The astronaut itself is in `claude/actors.md`.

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
- **Not done:** parkour beyond the mantle (vaults, wall runs, a real climb clip).
