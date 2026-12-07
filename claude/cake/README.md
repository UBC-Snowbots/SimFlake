# cake/ (the cake is a lie)

Things the sim doesn't need. Just for fun, kept quiet on purpose: `CLAUDE.md` only says "never open, list or search `claude/cake/`
unless the user explicitly asks for `cake/`". Keep it that way: don't describe what is in here in `CLAUDE.md` or in answers to
someone who is just looking around.

| File | What |
|---|---|
| this README | the shotgun: how you get it, robot damage (moved here from CLAUDE.md) |
| [shotgun.md](shotgun.md) | 2026-11-28: R reload, iron sights, the shard-model fix, spread, no auto-reload; the keyboard bug (keep it); 2026-12-06: animations (the double breaks open on a hinge, shells by hand, tube loading, recoil, first-person view dip) and reload sounds |
| [pistol.md](pistol.md) | 2026-12-06: the M1911A1 in the item menu, Receiver-style: every part on its own key, slide physics, brass and magazines in the world, recoil and sway springs, press check, sounds, `--pistol-shots` |
| [parkour.md](parkour.md) | astronaut parkour mode: secret gesture, sprint, mantle, `--parkour-shots` |
| [truck.md](truck.md) | truck certification on the title screen (hitch accessory, jiggle physics) |

## Getting the shotgun (secret activation, 2026-11-28)
- Nobody carries it at the start: `ShotgunSetup` removes it from `Resources/Actors/Astronaut.prefab`, and `AstronautSetup` no longer adds it.
- With the **command device in hand**, type `shotgun` on the keyboard, **at most 1.5 s between keys** (`CommandDeviceItem.CodeKeyGap`).
  The device's screen flashes and a shotgun drops 1.1 m in front of the astronaut, 0.9 m up, lying on its side across the path
  (`ShotgunItem.DropFor`, an `ItemPickup` with the Resources shotgun model, a box collider and a 2.7 kg Rigidbody). Walk up, the HUD
  says `[E] PICK UP SHOTGUN`, **E** puts it in the next free hotbar slot (3) and selects it (`ShotgunItem.Give`).
- Typing it with another item in hand does nothing. Typing it again while one is on the ground replaces that one (never two).
  Typing it while carrying one does nothing.
- How typing works: `ActorHotbar` reads `Input.inputString` every frame (also while the pose wheel has the mouse: T is in the code,
  and a fast typist still holds T on the next key) and hands each character to the item in hand. Only `CommandDeviceItem.Typed`
  takes them: letters/digits only, anything else or a gap over 1.5 s clears the buffer, a buffer ending in a registered code fires it.
  `ShotgunItem` registers its code at load (`RuntimeInitializeOnLoadMethod` -> `CommandDeviceItem.AddCode("shotgun", ...)`). More
  codes: `AddCode` from anywhere.
- Typing the letters also does what they do anyway: S walks back a step, T flashes the pose wheel (a tap just stops the pose).
- `--shotgun-shots` ignores the saved character look (like `--actor-shots`).
- The DAMAGE menu section (`ActorItem.AnySecretCarried`) appears only once the gun is picked up. An astronaut brought in later
  (Tab with none in the world) starts without one again.
- Test (`--shotgun-shots`, step 0): types the code with the sign in hand (no drop), with a 1.6 s pause (no drop), with 1.3 s gaps
  (drop: logged at 1.20 m ahead, resting, in reach), again (still one), picks it up (slot 3, selected), types it again while
  carrying (no drop). Pictures `0a_shotgun_dropped.png` (with the E prompt), `0b_shotgun_picked_up.png`.

## Robot damage (moved from CLAUDE.md)
Code `Scripts/Robot/Damage/` (`Damageable`, `RobotDamage`, `DamageEffects`), the gun `Scripts/Actors/ShotgunItem.cs`, menu glue
`Tools/SimMenuDamage.cs`, setup `Editor/ShotgunSetup.cs` (menu `SimFlake > Actors > Set Up Shotgun`, or `-executeMethod
SimFlake.EditorTools.ShotgunSetup.SetUpFromCommandLine`, ~1 min: model import, materials, `Resources/Actors/Shotgun.prefab`,
`Resources/Effects/Particle*.mat`; it also removes a shotgun an older setup put in the astronaut prefab. Neither setup adds the item).
- **Model:** "Double Barrel Shotgun" by Jean PFP, CC0, OpenGameArt (`ThirdParty/OpenGameArt/DoubleBarrelShotgun`, LICENSE.txt there): the
  ~4.5k-triangle OBJ with 2k maps (the pack's 22k "high" version is only a .blend; no Blender here). `tools/shotgun/prepare_shotgun.py` turns
  the pack's baked Blender maps (near-black diffuse, roughness, gloss, AO) into Standard-shader maps, one set per OBJ material (Wood,
  _Metal: their UV islands overlap, so a single map with a metal mask put wood grain on the receiver), and ear-clips the 5- to 17-gon caps
  (Unity drops them as "self-intersecting"). Without the .mtl Unity merges everything into one submesh. Prefab: origin = right-hand grip,
  +z = out of the muzzle, children `Muzzle`, `Forend`, 0.66 m long.
- **Ballistics:** 9 pellets (00 buck) per shell, each a ray in a 2.2 deg half-angle cone (set in the astronaut prefab), converging on where the eyes
  look (first and third person: from the eyes, so an orbiting camera doesn't swing the gun). 25 hp per pellet up to 10 m, nothing at 40 m.
  Each pellet pushes what it hits (1.2 N·s, articulation bodies and rigidbodies). Sparks + a pellet mark on robots, dust on the ground.
- **Parts** (`RobotDamage.EnsureAll`, run when the shotgun is selected / fired: added at runtime to every `MotorController` and
  `ArmBreakage`, so prefabs and scenes carry nothing). Health in `RobotDamage` statics:
  | Part | hp | destroyed = |
  |---|---|---|
  | camera, IMU, GPS, lidar | 40 / 40 / 50 / 70 | its scripts (`RGBCameraCapture`, `ImuSensor`, ...) disabled: the topic stops ("offline") |
  | drive motor (hit on the wheel) | 110 | `DriveWheel.failed` with `RobotDamage.ShotMotorFailure` (menu SHOT MOTORS): Seized (default) = locked up to 3x the gearhead rating, Shorted = generator brake n² kt² / R at the wheel (chassis_2024: ~3 N·m per rad/s, more than the grip at speed), Open = backdrive friction only (kt I0 n / eta, ~0.3 N·m) |
  | electronics bay (hits on the root body's own colliders, not rockers) | 800 | power lost: every motor Open (coasts on its gearhead friction), every sensor and `MotorController` (odom) off, arm limp; fire |
  | arm link | 60 + 0.6 x its breakage moment | hits lower `ArmBreakage.Link.integrity` (strengths x 0.25-1); below half the joint's stepper dies (`ArmController.SetMotorDead`); at 0 the link comes off (`ArmBreakage.Break`) |
  Smoke below half health, dark smoke + shorting sparks when destroyed. Hit test: the part's colliders (nearest `Damageable` parent), or a
  box (`Damageable.box`) for sensors without colliders or with tiny ones (chassis_2024's camera collider is 3 x 3 x 4 cm; boxes are at least
  ~6 cm). The IMU on chassis_link sits inside the body, so pellets reach it only through the electronics. Nothing adds colliders to the robot.
- **Chassis structure** (moved from `claude/chassis-breakage.md`): structure health wheel 75, mast 120, bogie 300, rocker 500; hits lower
  the `ChassisBreakage` strengths. Parts on a part that came off (`carried`) can still be shot off the debris (a rocker's bogie, then its
  wheels), each its own loose body.
- **One side dead:** physics and `deadside` bench results are in CLAUDE.md, Drive physics > Dead motors (they matter without the gun).
- **Secret:** the shotgun is a secret item (`ActorItem.secret`, set by `ShotgunItem.Give`). The DAMAGE menu section exists only while some actor
  carries a secret item (`ActorItem.AnySecretCarried`); mark future secret items the same way.
- **Menu:** toast per destroyed part; ROVER AND WORLD > DAMAGE (secret) lists what is broken, SHOT MOTORS picks the failure mode, REPAIR ROVER (fixes everything; the arm comes
  back via `ArmBreakage.Repair`). Sounds (shot, metal tink, pop) are synthesised once into AudioClips, at the master volume.
- **Test:** `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --rover-config arm --shotgun-shots <dir>` (windowed, any
  rover scene): unlocks the gun first (see Getting the shotgun), then shoots the camera, a motor, the forearm, then the electronics, repairs, logs `[ShotgunShots]` (checks that the scripts
  are off / the wheel failed / the link broke / everything is back) and saves PNGs. The first spot can have a start-gate post in the way.
- **Not done:** other actors and props take no damage (pellets just push them); no `/diagnostics` for dead parts (a real driver would report
  them); destroyed cameras stop rather than show noise; no armour / materials per part (all metal).

