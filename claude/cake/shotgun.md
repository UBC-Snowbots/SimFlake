# The shotgun: handling, iron sights, model repair (2026-11-28)

How you get the gun and the robot damage model: [README.md](README.md). This file covers the handling changes of 2026-11-28 and why.

## Controls now
| Input | Does |
|---|---|
| LMB | fire one barrel. Empty: the hammer clicks (`DamageEffects.Click`, the tink clip at 2x pitch, quiet), a tiny kick, status flashes `EMPTY: [R] RELOAD` |
| R | break open and reload (`reloadTime` 2.0 s, was 1.8; see Animations below). **The only way to reload**: no auto-reload when empty (user's call) |
| RMB (hold) | aim down the iron sights |

## Reload and ejection
- Only the fired cases pop out: 2 after two shots, 1 after one shot and R. Each chamber has a state (`Barrel(i)`: Live / Fired /
  Empty; 0 = right, fires first); the fired ones are counted when the reload starts and thrown out at `DEject` (see Animations).
- Old bug (fixed): the count was sampled in `ShotgunItem.Update`, which runs before `ActorHotbar.Update` (execution order 40).
  The old auto-reload started in the same frame as the second shot, so the sample still said 1 loaded, and only 1 case came out.
- Cases leave from the chambers of the open barrels, thrown back along the bore at 2.4-3 m/s plus ~1 m/s up (over the
  shoulder: the ejectors), 8 g Rigidbodies with a `SpentCase` (ticks when they land), destroyed after 30 s.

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

## Animations and sounds (2026-12-06)

The user: "very scuffed", "don't need to be perfect", "add some sound to the reloads". Before: the double's "reload" tipped the
whole gun forward (the model was one mesh, nothing opened); the Mossberg's tube loading had no shell; in first person the reload
happened below the view (you saw nothing); recoil held its peak for a few frames, then eased back (floaty).

**How it was looked at:** `--gun-anim-shots <dir>` (`Tools/SimMenuGunAnim.cs`) gives both guns, fires, reloads, pumps and loads,
grabbing frames at a fixed 30 fps of game time (`Time.captureDeltaTime`; a grab can take more than a frame, so frames are taken by
game time, not counted) from a side camera of its own (`SimMenu.shotCamera`) and in first person, and writes the reload sounds as
WAVs. `tools/gun_anim_sheet.sh <dir>` makes a contact sheet per sequence. Run it in `-batchmode` with a GPU (camera-only pictures),
any rover scene, e.g. `-screen-width 800 -screen-height 450 --rosbridge-url ws://192.0.2.1:9 --gun-anim-shots <dir>`.

**The double breaks open for real.** `tools/shotgun/prepare_shotgun.py --groups` (and `write_obj`) names the OBJ's three objects as
groups (`Barrels` = barrels + forend, `Frame`, `Triggers`): Unity's OBJ import ignores `o` and made one mesh "default", but makes a
child per `g`. After `ShotgunSetup` the prefab has `Model/Barrels`; `ShotgunItem.SetUpHinge` moves it, the `Muzzle` and `Forend`
markers and the front bead onto a `Hinge` at the pin. The OBJ's origin is the pin (seen as a circle on the action's side), so the
pivot is `Model`'s local position (its x is the gun's side face: use 0). Chambers from the OBJ: bores 0.1 either side of the centre
line, 0.255 above the pin, breech face at x -0.664 (gun frame: ±14.7 mm, 65 mm up, 139 mm ahead of the grip). Opens 42 deg. A
prefab from before the split still works (warning, nothing moves).

**Double reload timeline** (`DLowered` ... `DEnd`, s of a 2 s reload, scaled to `reloadTime`): gun down in front of the belly in a
pose of the body frame (turns with the body, not the look: `DoubleLoadPos/Rot`), barrels fall open 0.14-0.30 with a ~5 % bounce off
the stop, fired cases out at 0.34, left hand to a belt pouch (front left, `Pouch`), shells appear at 0.68, up behind the breech by
1.04, pushed in by 1.2 (chambers Live), hand back to the forend by 1.42, barrels swung shut 1.42-1.52 (loaded), gun back up by 2.0.
Shells in the chambers are visible when it is open (`chamberShells`, heads flush with the breech face).
- The hand holds shells from their **left side, palm on them, fingers towards the eyes** (`HoldShells`): held from below in the
  barrels' frame, the hand ended up between the eyes and the shells (open barrels' "up" faces forward) and hid them; held from
  above, the forearm came up in front of the face. It holds them 45 mm from the base while carrying (rims show) and slides back to
  the rims as it pushes them in.
- Cases thrown in the shell frame's "up" went straight up and fell in front; they now go back along the bore + world up.
- The first loading pose had the gun 32 deg muzzle down; with the barrels open the bores hung nearly vertical. Now 14 deg.

**Mossberg:** racking pulls the gun 15 mm into the body, muzzle down 3 deg, canted 4 deg; tube loading in a body-frame pose
(rolled 55 deg right side down under the arm, `PumpLoadPos/Rot`), each shell (`loadTime` 0.7 s, was 0.6): hand from the port to
the pouch, a shell from it to under the loading port, up into it, thumbed forward into the tube (`LoadAtPouch` ... `LoadUp`).

**Both:** recoil is `(1 - e^(-t/8 ms)) e^(-t/90 ms)` (peak at ~20 ms, gone by ~0.3 s) instead of a linear decay through a
smoothstep. First person: `ActorItem.ViewDip` tips only the camera down while loading (up to 24 deg, less if already looking down;
`AstronautController.PlaceViewCamera`), so the breech / loading port is in view; the aim (`Look`) doesn't move. The left elbow
drops while loading. Other players: `NetState` bit 16 = reloading; their copy plays the same timeline (barrels, tube loading,
sounds; no shells in the hand: they need the body's frame).

**Sounds** (`Actors/GunSounds.cs`, synthesised once, played like the shot through `DamageEffects.Play`): break open (top-lever click,
barrels onto the stop), cases ejected, shell seated, break closed (barrels ring + latch), rack back / forward (slide friction noise,
receiver + barrel ring at each stop), shell into the tube (carrier, shell stop, spring), case landing (`SpentCase`, and
`ShellFall` on clients). Parts ring at their bending modes: free-free steel tube f = (bL)^2 / (2 pi L^2) sqrt(EI / rho A): the
sawn-off's 0.36 m barrels ~1.0 / 2.75 / 5.4 kHz, the Mossberg's 0.47 m ~0.56 / 1.55 / 3.0 kHz; small steel parts 3.3-7.9 kHz; the
aluminium receiver 2.2-6.3 kHz (estimates). Hits are Hertz half-sine contact pulses (steel 0.1-0.2 ms, brass/plastic 0.3-0.5 ms).
The first version used white-noise clicks: spectral centroids ~8 kHz (hiss); with contact pulses 1.1-4.5 kHz (power-weighted).
Levels relative (0.3-0.6 of the shot clip's): nothing measured. Not heard by Claude: judged from the WAVs only.

**Checked (2026-12-06, ChassisPlayground):** `--gun-anim-shots` sheets; `--shotgun-shots` all as wanted (reload ejected 2 / 1,
iron sights 0.0,0.0 px for both guns, Mossberg pump/tube counts).

