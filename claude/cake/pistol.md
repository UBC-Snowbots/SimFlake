# The M1911A1 (2026-12-06)

The user asked for a realistic M1911 in the secret item menu (Konami code with the command device in hand, see
[README.md](README.md) and `claude/actors.md`), with animations "like Receiver" (Wolfire's 2012 7DFPS game: every part of
the gun is its own control and you have to know what state it is in). The model and the controls here are our own, built
from the real pistol's published size and how a 1911 works. None of Receiver's assets or key layout are used.

Code: `Scripts/Actors/PistolItem.cs` (the item: mechanism, hands, recoil, network state), `Actors/M1911Model.cs` (the model,
built in code like the Mossberg), sounds in `Actors/GunSounds.cs` (M1911 section), test `Tools/SimMenuPistol.cs`.
Item menu entry 3 (`PistolItem.Label` "M1911A1"); `ItemPickup` kind, so it drops where its holder dies and shows on other players.

## Controls (pistol in hand)
| Key | Does |
|---|---|
| LMB | trigger: fires only with the safety off, the slide in battery (disconnector) and the hammer cocked; a cocked hammer on an empty chamber clicks (then it is down: rack or H) |
| RMB (hold) | sights: arms out, the rear notch and front blade on the view's centre, zoom 1.25 |
| R (hold) | the left hand racks the slide: back while held, flies home when let go (a tap = a full pull and let go). Ejects what is chambered, cocks the hammer, feeds the top round on the way forward. Slide locked open: slingshot |
| F | slide stop: locked open, pushes it down (slide home, chambers a round); with R held, pushes it up (slide stays open) |
| Q | magazine catch: the magazine falls out with whatever is left in it (a physical object, 120 s, at most 8) |
| Z | a fresh magazine (7) from the belt pouch (unlimited), into the well, palm-seated. A locked-open slide stays open |
| G | thumb safety. Goes on only with the hammer cocked and the slide forward; locks the slide and the trigger |
| H | hammer: cock it with the thumb, or lower it (thumb on it, trigger pressed, eased down 0.45 s) |
| I (hold) | press check: the 1911 pinch (thumb in the front of the trigger guard, index finger on the front of the slide), slide 10 mm back; the round's brass shows in the port and the status line says `CHAMBER: ROUND` / `EMPTY` |

It starts in "condition one": a round chambered, hammer cocked, safety on, full magazine. The status line shows only what
you could see on the gun (SAFE, COCKED / HAMMER DOWN, SLIDE LOCKED, NO MAG) plus a hint for the next step. There is no round
counter, on purpose (Receiver). These keys are listed only in the item menu's blurb and the status line, not in Esc > CONTROLS.
Keys chosen to miss the astronaut's (E pick up, T poses, V view, M / P suit camera, C swaps chassis_2024's cameras).

## Mechanics (gun frame of `M1911Model`: origin = middle of the grip, +z muzzle)
- **Published:** 216 mm long, 127 mm barrel, 165 mm sight radius, 140 mm tall, 23 mm slide, 1.1 kg with an empty magazine,
  7-round magazine; .45 ACP ball 230 gr (14.9 g) at 253 m/s; case 22.8 mm, round 32.4 mm. **Estimates:** slide stroke 42 mm
  (the round has to clear the breech face), slide stop catches at 38 mm, bore 58 mm over the grip's middle, 18 deg grip angle,
  slide 0.37 kg, recoil spring 40 N in battery / 71 N back (16 lb), hammer resistance 30 N, stripping friction 15 N, 30 %
  rebound off the frame, every small part's size.
- **Slide:** a mass on the recoil spring in 0.2 ms steps (`StepSlide`). A shot gives it 7.5 m/s (`SlideKick`: ~4.3 N·s of bullet
  plus gas on slide + barrel, less the frame's own recoil). Thresholds as it passes: hammer cocked at 12 mm, the ejector throws the
  case at 30 mm, the follower of an empty magazine lifts the slide stop at 38 mm, a round is stripped going forward past 34 mm,
  chambered at 0. **Measured: back at the frame 5.8 ms, home 20.0 ms after the shot** (so one frame at 60 fps). The shot sound puts
  the slide's clacks at those times. A hand racking it moves it at 0.45 m/s, so a slow rack throws the round out gently.
- **Barrel:** goes back 2.5 mm with the slide, then its rear drops 1.5 mm (unlocking). A round on the breech face rides with
  the slide (extractor) until ejected, so in a press check it comes out of the chamber a little, as on the real gun.
- **Recoil in the hands:** springs (estimates for a two-handed hold). Muzzle rise starts at 9.4 rad/s (momentum 70 mm above
  the wrists, I ~0.032 kg·m²), at 22 rad/s with damping 0.55; back 1.2 m/s at 25 rad/s, damping 0.7. **Measured: peak 11-13 deg, under
  1 deg after 0.17 s.**
- **Sway (Receiver-ish):** the gun lags the look (40 ms of the view's turn rate at the hip, 18 ms aimed, at most 6 deg, spring 14 rad/s),
  walking bob, breathing and tremor (0.35 / 0.2 deg, more when aimed). **The bullet goes down the bore**, so sway, lag and a
  shot fired during recoil all land where the gun points, not where the crosshair is. Zeroed at 25 m; no bullet drop (the
  shot is a ray like the pellets).
- **Damage:** one projectile through `ShotgunItem.Blast` (`BlastSpec.pellets = 1`, 0.04 deg dispersion). Rover parts take 45 hp
  per hit (a 00 buck pellet 25: 480 J vs 280 J, crush cavity ~(11.5 / 8.4)^2), full to 75 m, nothing at 300 m (estimate). People:
  `BlastSpec.PowerAt` now counts in 00-buck pellets at full power (`ShotgunItem.ReferencePelletDamage` 25). That is unchanged for the
  shotguns and 1.8 pellets for a .45 (a chest hit 72, the head 180). Push 3.4 N·s (the keyboard still freaks out: [shotgun.md](shotgun.md)).
- **Report:** `ShotgunItem.Report` picks the .45's sound and a smaller muzzle flash (`DamageEffects.Muzzle(size 0.55)`) for a
  one-projectile spec, on every machine (the network shot messages carry the spec).

## Hands and poses
Two hands at the ready (low in front of the chest, lower right of a first-person view) and on the sights (isosceles, grip 0.46 m
from the eye). Every job happens in front of the face in the look frame, as in Receiver, so in first person you watch it:
- rack: rolled 68 deg right side up (the brass flies up past the eye), left hand overhand on the rear serrations;
- magazine: muzzle 48 deg up so the well swings towards the eye, the hand fetches a magazine from the belt (front left), pushes
  it in and slaps the floorplate;
- press check: rolled 50 deg, the pinch from below the dust cover;
- hammer: tipped up for the thumb; safety and slide stop: a slight cant.
Poses found by looking at the frames. Rolled 72 deg the right forearm covered the port. Muzzle swung left turned the port away from the eye.
Below about 25 deg under the eye, everything happened off the bottom of the screen.

## Multiplayer
`NetState`: bits 0-7 rounds / cases thrown, 8 magazine in, 9 slide stop up, 10 cocked, 11 safe, 12-15 slide position (held or
locked), 16 hand on the slide, 17 magazine not empty, 18 chambered. Another player's copy shows the parts, kicks its slide and throws
brass when the count rises (no hand on the slide = a shot), and drops a magazine when bit 8 goes off. Brass and magazines are
local (cosmetic): `ShellFall` on clients (now with `radius` and `sound`), Rigidbodies elsewhere. The magazine in the hand isn't
shown on other players' copies (like the shotgun shells).

## Sounds (`GunSounds`, synthesised, levels relative, not heard by Claude)
Modes: slide (box beam 0.19 m) ~4.4 / 12 kHz, frame ~2.6 / 6.8 kHz (estimate), barrel ~5.7 kHz, brass case wall ~5.6 / 16 kHz,
magazine ~1.8 / 3.4 / 5.9 kHz (estimate). Clips: the .45 report (no bullet crack: subsonic; 1.1 ms N-wave, short roar, thump,
slide clacks at 6 / 21 ms, terrain slap), slide back by hand, slide home (louder when faster), slide lock, magazine out / in,
hammer cock (two notches), hammer drop, safety, brass and magazine landing (`GunSounds.Land`, also used by `SpentCase`).
Spectral centroids 1.5 kHz (report, 90 % of the energy in 115 ms) to 6 kHz (brass).

## Test
`<player> -batchmode -screen-width 1024 -screen-height 576 --rosbridge-url ws://192.0.2.1:9 --pistol-shots <dir>` (GPU, any rover
scene; camera-only pictures). It logs `[PistolShots] PASS / FAIL ...` and exits 1 on a fail. Covered: the Konami code and the menu, condition one,
the safety blocking the trigger, a shot (slide timing, feed, case, hammer), recoil, emptying it (slide locks open, trigger dead),
Q, Z, F, R tap (live round out), R held + F (stays open), decock / cock, the safety refusing with the hammer down, press check,
a shot without a magazine (no lock, then a click), the sight picture (notch and blade tops 0.0 px from the centre), and a network copy
fed from `NetState`. Pictures: the model alone (`m1`..`m4`), the hands close (`h1`..`h3`), the port during a press check, and
sequences (`tp_*` from the side, `fp_*`), including the shot at 1 ms per frame. `tools/gun_anim_sheet.sh <dir>` makes the sheets.
Last run (2026-12-06, ChassisPlayground): all pass; `--gun-anim-shots` (shotguns) unchanged.

## Not done
No malfunctions (stovepipes, failures to feed), no half-cock notch, no topping up a magazine round by round, spare magazines are
unlimited, no holster, the grip safety is assumed squeezed. Not tried in a real multiplayer session (`--net-test`) or with a
person playing it in a window yet.
