# SimFlake to-do (wanted, not started)

Things the team wants next, with what is already there to build on. Pick one up and move it to CLAUDE.md (as how it
works) once it is done. Smaller "not done" items live in their own CLAUDE.md sections (Actors, Soil, Arm, URC site).

## Character creation scene (with saving)

Pick the astronaut's look before playing, and keep it between runs.

- **Already there:** `CharacterLook` (on the actor) assembles head / body / legs / feet by outfit name from
  `Resources/Actors/CharacterParts.asset` (45 parts, 11 outfits, one shared skeleton) plus the home-made accessories
  (fishbowl, box backpack, taped camera: bools). Change the fields, call `Apply()`; the first-person hiding and renderer
  lists follow its `Changed` event. `CharacterParts.Outfits(slot)` lists the choices per slot. `--actor-shots` already renders
  every outfit (`look_*.png`), handy for thumbnails.
- **To build:**
  - A screen: either a small scene in the build (title-screen style; the roadmap's standalone player wants a title screen
    anyway) or a SimMenu tab/overlay. A turntable view of the astronaut, per slot "< outfit >" pickers, accessory toggles,
    maybe colour tints (materials are shared per name in `Actors/Characters/Materials`: tint with a
    `MaterialPropertyBlock` per renderer, don't edit the shared .mat).
  - Saving: a small JSON (`JsonUtility`) of the CharacterLook fields in `Application.persistentDataPath`
    (`~/.config/unity3d/DefaultCompany/rover_sim/` on Linux), loaded in `CharacterLook.Awake` before `Apply()`. Several
    named presets would suit several actors (astronaut, setup crew). Players and the editor share that folder; mind that
    tests (`--actor-shots`) should not overwrite a real save.
  - More parts: Quaternius Ultimate Modular Women, Animated Men, Animated Women (CC0, same style, links in
    `ThirdParty/Quaternius/UltimateModularMen/LICENSE.txt`). Check first whether their skeletons match the men's 62 bones
    (bone names and order); if not, a part needs its own skeleton or retargeting, and the IK bone names may differ.

## Sound (the rest)

The sound model is done for the rover, arm and footsteps (CLAUDE.md, "Sound model"; details and known issues in `claude/sound-model.md`,
section 11: hardpack still a bit crackly, mini rover motor pitch a bit low). Still wanted:

- **Astronaut:** breathing inside the helmet in first person, the command device's beep. The URC suit needs a microphone the C2 can
  monitor (rule 1.e.iv), and voice commands are worth 10 points (1.e.vi): a capture pipeline (`ListenerCapture` in
  `Tools/AudioRecorder.cs` already records the listener) would be the base for both.
- **Calibration:** record the real rovers at 3 m (phone, the same drive as `--audio-record`: idle, slow, stop, point turn, fast, brake,
  reverse) and tune the Acoustics fields on the motor, ground and stepper specs to match dB per segment and the spectra.
- **Ambience:** wind (would need a wind model; SkyEnvironment's weather could drive it), distant sounds at the C2.
- If assets are ever added: only CC0 / clearly licensed, under `Assets/ThirdParty/` with a licence file. Keep the total small.

## Astronaut lie-down pose

The astronaut lying on the ground (resting, or "astronaut down" for the rover to find).

- **Already there:** poses are `ActorPose` (`Scripts/Actors/ActorPose.cs`, wheel on hold T, 7 free places), but they only
  move the arms (hand targets + IK on top of the walking animation).
- **To build:** a whole-body pose. Options: hold the last frame of the model's `Death` clip (it falls over; check how it
  ends) as an extra input on the PlayableGraph mixer, or a hand-made static pose (bone rotations saved from the editor).
  The `CharacterController` can't lie down: switch it off and use a lying box/capsule collider (the rover's lidar must
  still see the body), keep the root on the ground, no walking while lying (any move key = get up, with a transition).
  First person while lying: camera from the head bone looking up. Hiding in first person and the arms' IK must stand
  down while lying.

## More task worlds

One scene per task, like `TaskWorlds/UrcAutonomySite` (route finding + astronaut, rules 1.e). See `claude/urc-rules.md` for
the rules and what each mission needs.

- **Delivery mission (1.c):** pick up / deliver objects (up to 5 kg, 40 cm, graspable feature up to 7.5 cm), open toolboxes,
  read signs held by astronauts (actors + `SignItem` already exist), search large areas, out of radio line of sight. Terrain
  up to 1 km with drops and steep loose slopes. The URC North site in the same lidar tile is the obvious place
  (`tools/urc_site/fetch_data.py` + `process_data.py` for a new area, then a builder like `UrcSiteBuilder`).
- **Equipment servicing (1.d):** a mock lander within 100 m on flat ground: drawer for a cache, latch panel, keyboard
  typing with 2 cm ArUco 4x4_50 tags, key between tubular locks (1 cm tags), 1.5" cam-lock hose, 1/4-turn valve, buttons,
  switches, knobs. Mostly arm work (`ArmController`, breakage, gripper squeeze).
- **Astrobiology (1.b):** sites within 0.5 km of the C2, panoramas with cardinal directions and scale, sub-surface sample
  from 10 cm deep. Would need a digging / sample model in the soil grid.
- **Other competitions:** CIRC-style worlds (BadlandsTraversal is a start), ERC.
- Every new world: add it to the player build list (scenes in `SimFlake > Build Linux Player`, the personal build's
  `-scenes` list), give it a `SkyEnvironment`, and a `WorldBlurb` line in `SimMenu`.
