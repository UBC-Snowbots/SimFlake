# SimFlake to-do (wanted, not started)

Things the team wants next, with what is already there to build on. Pick one up and move it to its note in `claude/` (as how it
works) once it is done. Smaller "not done" items live in the notes (actors.md, soil.md, arm.md, urc-site.md).

## End effector and arm in the soil (digging)

**Planned in detail (2026-12-13, phases 0-2 done): [arm-soil-plan.md](arm-soil-plan.md)**: phases, checks, a tried-out prototype (`tools/soil/arm_soil_proto.py`). Start there.

The arm should dig into the sand a little. Nobody knows yet whether the lander will stand on soft sand or hardpack.

- **Now (placeholder):** `Robot/Arm/ArmInSoil.cs`: the arm passes through the top layer (wash sand ~5 cm, bentonite crust 2.5, gravel 0.3, hardpack 0) and
  stands on a hidden hard layer. The gripper leaves prints, furrows and heaps, but the soil doesn't resist on the way in (`arm.md`).
- **To build:** resistance to fingers pushed in and dragged through it, load on the joints (it would count for breakage); then
  picking things up off sand (the hose end, the hammer) and scooping a sample.

## A bent arm falls apart when one part breaks off (found 2026-12-13, not fixed)

Break a finger with the arm bent (shoulder 57 deg, elbow 86 deg) and the mount, base, shoulder, elbow and forearm break right after it (650 N m on the base); in the home pose only the finger goes.
`ArmBreakage.Break` takes the link out of the articulation, Unity makes the articulation anew and every joint then reads 0, while the steppers (`StepperDrive.field`) still hold the old angles and yank the arm
there. Likely fix: remember the joints' positions and speeds before the break and put them back (the rover's joints are in the same articulation: check those, and `ChassisBreakage`, too). Nothing in
`arm_test.sh` breaks a bent arm on purpose: add that first.

## End effector vs. props (the rest)

The arm does every servicing job on a stiff carriage (2026-12-12, `servicing.md` "With the arm itself") and picks up the rock pick hammer (`arm.md`). Still to do: the key in the
locks and the keyboard with the arm; picking the hammer off the URC terrain / soil; the jobs from the rover, parked at the lander; rubber that gives (the pads are rigid faces);
measuring the real arm's flex and play (`arm.md`, "Not checked").

## Character creator (the rest)

The creator is done (`actors.md`: Esc > CHARACTER, saved to `character.json`). Still wanted:

- **On the title screen** too (pick the look before START). The tab's drawing (`SimMenu.DrawCharacter`) and preview are reusable;
  the title page would need room for it (a CHARACTER button that swaps the left panel, say).
- **Per-actor looks** (astronaut, setup crew): named saves exist (Esc > CHARACTER > SAVED CHARACTERS, `LocalSaves`), but every
  astronaut wears the one current look; an actor could remember which save it wears.
- **Sharing saves** between team members: `LocalSaves` is local only (copying the JSON files works); a shared store would replace it.
- **More parts:** Quaternius Animated Men, Animated Women (CC0, same style, links in
  `ThirdParty/Quaternius/UltimateModularMen/LICENSE.txt`). Ultimate Modular Women is done (the Feminine body type, `actors.md`):
  its skeleton had the men's bone names but another rest pose, so it became its own `CharacterParts.Rig`. Check the next pack's bind
  pose the same way (compare inverse bind matrices, not just names); a pack matching an existing rig can share it.
- **Mixing across body types** (e.g. a feminine head on a masculine body): heads would almost work (Chest/Neck/Head bind identically),
  bodies and legs need retargeting (Humanoid avatars, or rotations mapped through the two rest poses).
- The menu is getting crowded (seven tabs): regroup the tabs at some point.

## Sound (the rest)

The sound model is done for the rover, arm and footsteps (`sound-model.md`; details and known issues in `claude/sound-model.md`,
section 11: hardpack still a bit crackly, mini rover motor pitch a bit low). Still wanted:

- **Astronaut:** breathing inside the helmet in first person, the command device's beep. The URC suit needs a microphone the C2 can
  monitor (rule 1.e.iv), and voice commands are worth 10 points (1.e.vi): a capture pipeline (`ListenerCapture` in
  `Tools/AudioRecorder.cs` already records the listener) would be the base for both.
- **Calibration:** record the real rovers at 3 m (phone, the same drive as `--audio-record`: idle, slow, stop, point turn, fast, brake,
  reverse) and tune the Acoustics fields on the motor, ground and stepper specs to match dB per segment and the spectra.
- **Ambience:** wind (would need a wind model; SkyEnvironment's weather could drive it), distant sounds at the C2.
- If assets are ever added: only CC0 / clearly licensed, under `Assets/ThirdParty/` with a licence file. Keep the total small.

## Astronaut lie-down pose (calm)

Lying down on purpose (resting, or "astronaut down" for the rover to find), not falling.

- **Already there:** K goes limp (a ragdoll: lies wherever it falls, the lidar sees its colliders, first person from the
  head) and K again gets up with a keyframed animation (`Actors/AstronautLimp.cs`, `claude/actors.md`).
- **To build:** a controlled lie-down: the get-up keys played backwards (`SupineKeys` from the end) into a still lying
  pose instead of a flop, then the same get-up.

## Limbs shot off

The user's plan (2026-12-10): arms, legs and the head can be shot off.

- **Already there:** body parts per hit (`ActorHealth.Parts`, damage per part), ragdolls with one rigid body per limb segment
  (`Ragdoll.Make`: upper / lower arms and legs, head, joined by CharacterJoints), alive (K) or dead.
- **To build:** health per limb; past it the limb comes off: break its joint (or make the ragdoll then), hide the limb's
  skin (the Quaternius parts are whole meshes: scale the bone to zero on the body and copy the limb out as its own mesh
  with a cap), a loose rigid body for the piece; what a missing leg / arm does to walking and holding; multiplayer
  (host decides, a message per lost limb, debris-like sync of the piece).

## More task worlds

One scene per task, like `TaskWorlds/UrcAutonomySite` (route finding + astronaut, rules 1.e). See `claude/urc-rules.md` for
the rules and what each mission needs, and `claude/urc-interactables.md` for every course object to build.

- **Delivery mission (1.c):** pick up / deliver objects (up to 5 kg, 40 cm, graspable feature up to 7.5 cm), open toolboxes,
  read signs held by astronauts (actors + `SignItem` already exist), search large areas, out of radio line of sight. Terrain
  up to 1 km with drops and steep loose slopes. The URC North site in the same lidar tile is the obvious place
  (`tools/urc_site/fetch_data.py` + `process_data.py` for a new area, then a builder like `UrcSiteBuilder`).
- **Equipment servicing (1.d):** the task, its course and all its props work (`servicing.md`; the arm model does every job by friction).
  Still wanted: the jobs from the rover itself, the astronaut carrying the cache / tube / hose, a scoring helper.
- **Astrobiology (1.b):** the task and its site exist (2026-12-06, `astrobiology.md`: own C2 on the URC site, staked 0.5 km boundary,
  places worth a look, the NRCS soil survey in `nrcs_soils.json`). Still wanted: the ROVER LAB from the team's CAD as a URDF (no
  placeholder), a sub-surface / sample model (digging into the soil grid with the survey's horizons, biology ground truth), a PTZ
  panorama camera on RoverFlake2's `/ip_camera` + `/ptz/control`, a scoring helper. Details in `astrobiology.md`, "Not done".
- **Other competitions:** CIRC-style worlds (BadlandsTraversal is a start), ERC.
- A new task on an existing site: a `TaskSite` entry (markers, `only` objects) from the builder plus `TaskSite.Catalog`; see `astrobiology.md`, `servicing.md` (same C2, no shift).
- Every new world: add it to the player build list (scenes in `SimFlake > Build Linux Player`, the personal build's
  `-scenes` list), give it a `SkyEnvironment`, and a `WorldBlurb` line in `SimMenu`.




Added by human:
Ben wants new theme on the warehouse
