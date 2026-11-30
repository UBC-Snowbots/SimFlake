# The shotgun: handling, iron sights, model repair (2026-11-28)

How you get the gun and the robot damage model: [README.md](README.md). This file covers the handling changes of 2026-11-28 and why.

## Controls now
| Input | Does |
|---|---|
| LMB | fire one barrel. Empty: the hammer clicks (`DamageEffects.Click`, the tink clip at 2x pitch, quiet), a tiny kick, status flashes `EMPTY: [R] RELOAD` |
| R | break open and reload (`reloadTime` 1.8 s). **The only way to reload**: no auto-reload when empty (user's call) |
| RMB (hold) | aim down the iron sights |

## Reload and ejection
- Only the fired cases pop out: 2 after two shots, 1 after one shot and R. The count is taken when the reload starts
  (`StartReload`: `spentAtReload = 2 - Loaded`) and they are ejected 30 % into the reload, when the gun is broken open.
- Old bug (fixed): the count was sampled in `ShotgunItem.Update`, which runs before `ActorHotbar.Update` (execution order 40).
  The old auto-reload started in the same frame as the second shot, so the sample still said 1 loaded, and only 1 case came out.
- Cases spawn at the breech (gun frame `(±0.012, 0.06, 0.055)`), are thrown up and back (`2.2 m/s` up, `1.6` back, a bit
  sideways), 8 g Rigidbodies, destroyed after 30 s. With one fired barrel the case comes out of the right one.

## Iron sights (RMB)
- **Sights are ours:** the model only has a plain rib. `ShotgunItem.AddSights` adds a black rear notch (two 3.5 mm blades,
  3.5 mm gap) at gun z 0.07 and a brass front bead (4.5 mm) at z 0.49. The constants come from the OBJ: the rib between the
  side-by-side barrels runs level at `RibTop` = 82.5 mm above the grip (OBJ y ~0.375, grip y -0.19, scale 0.1458), from the
  breech (z 0.06) to the muzzle (z 0.50). The line of sight is `SightLine` = rib + 4.5 mm (top of the notch = top of the bead).
- **Pose:** at full aim the gun's rotation is `Look.rotation` (plus recoil) and it is placed so the line of sight runs through
  the eye along the look: grip at `(0, -SightLine, aimEyeToGrip)` in the eye frame. The bead therefore sits on the view centre,
  which is the aim point the pellets already converge on. Hip and aim poses blend with `Aim` (0..1 over `aimTime` 0.18 s,
  smoothstep). Reloading drops `Aim` to 0, and it comes back up if RMB is still held. Left hand 7 cm further back on the
  forend while aiming (arm's reach); both elbow poles rise.
- **Distances:** `aimEyeToGrip` 0.245 m (rear notch 0.31 m from the eye, bead 0.73 m). 0.19 put the stock very close to the
  eye; 0.27 looked too far; the user asked for 10 % closer than 0.27.
- **View:** `ActorItem.Zoom` (shotgun: up to `aimZoom` 1.35) narrows the first-person field of view
  (`AstronautController.ApplyZoom`, `fov = 2 atan(tan(base/2) / zoom)`) and divides the mouse sensitivity by the same factor.
  The base FOV is re-read whenever the camera's FOV differs from what was set last frame, so Esc > CAMERA's FOV slider still
  works, and it is restored when control goes back to the rover. No zoom in third person (the gun is shouldered, camera unchanged).
  `ActorItem.HidesCrosshair` hides the HUD crosshair when `Aim` > 0.5.
- **New item API** (`ActorItem`): `Reload()` (R, from `ActorHotbar`), `Held(primary, secondary)` (every frame while selected,
  both false when the menu is open, the actor isn't controlled or the pose wheel has the mouse; not called while `scripted`,
  so tests set `gun.aiming` directly), `Zoom`, `HidesCrosshair`. Other items ignore them.
- **Why the aim settings are `[NonSerialized]`:** they were public fields at first. The first player build serialized the new
  field's value (0.19) into the Resources astronaut prefab's build data, and the next build kept it after the code changed to
  0.27. That matches the CLAUDE.md gotcha "a field added later keeps the default it had". Code-only fields always take effect.

## Spread
`spreadDeg` (pellet cone half-angle) 3.2 -> **2.2 deg** (0.77 m across at 10 m). The astronaut prefab had stored 3.2 since the shotgun
was added, so the code's 1.2 default (and the old CLAUDE.md text) never applied. Both the prefab and the code default say 2.2
now, so an `AstronautSetup` rebuild keeps it. Up close it still sprays across parts: at 2.8 m one shell hit the electronics,
arm base and lidar.

## The model looked like shards (fixed)
- **Symptom:** the receiver and stock rendered as a fan of sharp wood and steel triangles, from every camera.
- **Cause: our `tools/shotgun/prepare_shotgun.py`, not the pack.** Its old `write_obj` fanned each polygon of more than 4 sides
  round a centre vertex that it wrote into the middle of the file ("v" right after a face), but it copied every later face line
  unchanged. Those still used the source's indices, so from the first fan on every face pointed at the wrong vertices: 15 off
  for the hinge (`Cylinder.007`) and the whole receiver/stock (`Circle.004`). Hence triangles from the butt to the barrels.
- **How it was found:** the pack's vertex normals disagreed with about half the receiver's faces (random), edge lengths had a
  p99 of 0.66 vs a median of 0.03, and the hinge referenced vertices 862-876, which belong to the barrels object. A matplotlib
  render of the stock showed long crossing triangles.
- **Fix:** `write_obj` now ear-clips big polygons in their own plane (`triangulate`; no new vertices, works on the concave
  receiver side plates, where a centre fan also folds back). `prepare_shotgun.py --repair <obj>` fixes an OBJ from the old
  version in place: it drops each inserted centre (and its vt/vn), which puts every index back on its vertex, and ear-clips
  the fanned polygon. Running it again changes nothing. Then `ShotgunSetup` (or a reimport).
- **After the fix the pack is clean:** normals agree with 100 % of faces (1287/1287, 935/935, 36/36), winding is consistent.
- **Dead ends, don't redo:** recomputing normals in Unity (`ModelImporterNormals.Calculate`) and re-orienting winding per
  piece (volume sign, ray parity, double-siding open plates) only treated symptoms, and they flipped correct faces. Both were
  removed. The pieces overlap and cut into each other, so ray-parity tests against the whole gun come out about 50/50.
- The original pack zip isn't on this laptop (OpenGameArt, "Double Barrel Shotgun" by Jean PFP, CC0) if a full re-run of the
  script is ever needed.

## Test
`<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --rover-config arm --shotgun-shots <dir>` (route sound to a
null sink; restore `~/.config/unity3d/DefaultCompany/rover_sim/prefs` afterwards). New step 1b, after the camera:
- refills the gun, aims at the rover with `gun.aiming = true`, logs `iron sights: ... rear notch top x,y px, bead top x,y px from
  the centre` (both must be 0.0,0.0) and saves `3b_fp_iron_sights.png`;
- fires (at the ground off to the side, so the electronics survive for step 5) and saves `3c_fp_iron_sights_recoil.png`;
- fires the second barrel, then once more on empty: `both barrels fired + a click on empty: reloading False, loaded 0`;
- R: `reload ejected 2`; one shot + R: `reload ejected 1`.
`FireUntil` presses R itself when the gun is empty. Last run (2026-11-28, ChassisPlayground in the personal build): all pass.

## Files touched
`Scripts/Actors/ShotgunItem.cs`, `ActorItem.cs`, `ActorHotbar.cs`, `AstronautController.cs` (zoom, mouse), `Tools/SimMenuActors.cs`
(crosshair, CONTROLS: R), `Tools/SimMenuDamage.cs` (test), `Robot/Damage/DamageEffects.cs` (`Click`), `Resources/Actors/Astronaut.prefab`
(spread), `ThirdParty/OpenGameArt/DoubleBarrelShotgun/doubleBarrel.obj` (repaired), `tools/shotgun/prepare_shotgun.py`.

## Keyboard bug: KEEP IT (happy accident, moved from `claude/props.md`)

Shoot a keyboard with the astronaut's shotgun and it **freaks out, then rebuilds itself**. The team found it 2026-11-30 and wants it kept,
just for fun. **Don't fix it**, and check it still happens after changing anything below (the keyboard itself: `claude/props.md`).

**Probable cause** (not investigated; a guess from the numbers):
- **Huge kick:** each pellet hands over 1.2 N·s (`ShotgunItem.pelletImpulse`). That's ~460 m/s for a 2.6 g keycap, against a joint that
  allows 3.7 mm of travel and locks everything else.
- **Snapping back:** the joint's projection (`PositionAndRotation`, 0.2 mm) and the half-travel limit contact distance yank each key back
  into its slot.
- **Slow reassembly:** keys knocked into each other or into the case are pushed out at no more than `maxDepenetrationVelocity` 0.05 m/s,
  which looks like the keyboard putting itself back together.

**Settings that probably make it happen** (change with care; if one of them changes, shoot a keyboard to check):
- `KeyboardKey.Init`: the key mass, solver iterations, projection, `maxDepenetrationVelocity`, the limit's `contactDistance`;
- `ShotgunItem.pelletImpulse`.
