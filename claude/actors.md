# Actors: the playable astronaut (model, character creator, controller, parkour, items, footprints)

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

Code `Scripts/Actors/`, menu glue `Tools/SimMenuActors.cs`, setup `Editor/AstronautSetup.cs` (menu `SimFlake > Actors > Set Up Astronaut`,
or `-executeMethod SimFlake.EditorTools.AstronautSetup.SetUpFromCommandLine`: import settings, materials, prefab, and the instance in
UrcAutonomySite at the rules' ASTRONAUT point; rebuilds the prefab, so edit the code, not the prefab; ~2 min). Rules it serves: `claude/urc-rules.md`.
- **Tab** (SimMenu) cycles rover -> each `Actor` -> rover; with no actor in the world, one is brought in from `Resources/Actors/Astronaut`
  3 m right of the rover (any scene). The controlled actor owns the view camera and WASD/mouse; the rover keeps running (arrows, ROS).
  V/T are the actor's while it is controlled. New kinds of actor (judge, setup crew): subclass `Actor`.
- **Model:** Quaternius Ultimate Modular Men (CC0, `ThirdParty/Quaternius/UltimateModularMen`, 11 FBX from poly.pizza, 86 MB because each
  embeds the 24 clips; licence file next to them): Casual, Hoodie, Worker, Farmer, Beach, Punk, Adventurer, Business, Swat, King, SpaceSuit.
  All share one 62-bone skeleton (same bone order). Skeleton, Animator and clips come from `Spacesuit.fbx`; the others give meshes only.
  Their colours are linear values: the setup converts them to sRGB and makes them matte (`Actors/Characters/Materials`, one per source
  name), which gives the pale washed-out look of the pack's previews (chosen on purpose, garage / Garry's Mod vibe).
  Plus Quaternius Ultimate Modular Women (CC0, `ThirdParty/Quaternius/UltimateModularWomen`, 10 FBX from the poly.pizza bundle zip,
  materials in `Materials/Women`): Casual, Worker, Adventurer, Punk, Business, Formal, Soldier, Medieval, Witch, SciFi.
  **Two body types, named for the build, not for who plays them:** Masculine (men's pack) and Feminine (women's pack). Their skeletons
  have the same 62 bone names and order but not the same rest pose (feminine hips 11 cm higher, narrower shoulders and hips,
  shoulder/leg/thumb bones rolled up to 90 deg), so parts never cross body types and each has its own skeleton + clips
  (`CharacterParts.Rig`; feminine from `Casual.fbx`, its clips are slower: walk 1.07, run 2.47 m/s). `CharacterLook.bodyType` picks it:
  `Apply` swaps the actor's `Model` for that rig's FBX, and `AstronautController`, `Footprints` and the creator preview rebind bones,
  Animator and clips on `Changed`. The IK works on either (it uses bone positions, not axes).
  Not imported yet: Animated Men, Animated Women (Quaternius, CC0, links in the men's LICENSE.txt).
- **`CharacterLook`** (on the actor): head / body / legs / feet by outfit name from `CharacterParts`
  (`Resources/Actors/CharacterParts.asset`, 45 masculine + 40 feminine parts; each body knows its forearm and hand material for the first-person hands), skinned
  onto the actor's bones by name, plus home-made accessories built from primitives: fishbowl helmet (glass), cardboard box backpack with
  duct-tape straps and a hose, an action camera taped behind the suit camera (moves with M). Change the fields and call `Apply()`;
  the hands and the first-person hiding follow (`Changed`). Default: Casual head and legs, Worker body (hi-vis) and boots.
  The space suit helmet's hoses shared the visor's black material and read as hair: the setup splits them (`SplitHelmet`).
  Colours: `skinTone` / `hairColour` replace the Skin* / Hair*, Eyebrows, Moustache colours (the Punk mohawks are generic `Red` / `Pink`:
  `HairByOutfit`, keyed by body type), `bodyTint` / `legsTint` / `feetTint` multiply the rest of that part (eyes, visor untouched); alpha 0 = the pack's own.
  Done with a `MaterialPropertyBlock` per renderer and material slot, so the shared .mat files never change.
- **Character creator** (Esc > CHARACTER, `Tools/SimMenuCharacter.cs`): BODY TYPE (MASCULINE / FEMININE; outfits a type lacks fall back to its first), per-slot "< outfit >" steppers + WHOLE OUTFIT, colour
  swatches, accessory toggles, RANDOM / RESET, and a turntable preview (drag to turn, scroll / HEAD to zoom). The preview is its own copy of
  the Astronaut prefab stripped to the look (no controller, items, cameras, colliders, sounds: Tab can't pick it, nothing is published),
  5 km above the origin on layer 31, which only its camera and its two studio lights use; it renders only while the tab is shown.
  Each change goes onto every astronaut in the world at once and is saved as JSON (`CharacterLook.Data`) to `CharacterLook.SavePath`
  (`~/.config/unity3d/DefaultCompany/rover_sim/character.json`, shared by players and the editor; `--character-save <file>` for another),
  which every astronaut loads in `Awake` (`useSavedLook`), so it carries across scenes and runs. `--actor-shots` / `--shotgun-shots`
  ignore the save (they show the default look). One look for all astronauts.
  **SAVED CHARACTERS** (bottom of the tab): name + SAVE (OVERWRITE if the name exists, case-insensitive; Enter saves), then each save
  newest first with LOAD and DELETE (asks SURE? once); ● marks the one being worn. Stored by `LocalSaves` (see Local saves).
  Test: `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --character-shots <dir>` (windowed): pictures of the tab with
  a few looks (saved in `<dir>`, never the real save), checks the save round-trips and that a newly brought-in astronaut wears it
  (`[CharacterShots]` lines, exit 1 if not).
- **`AstronautController`:** CharacterController (walk 1.4, run 3.2, crouch 0.7 m/s, jump 0.4 m), PlayableGraph blend of Idle / Walk / Run /
  Run_Back / Run_Left / Run_Right on one shared phase (cycle rate from each clip's own ground speed, measured from the planted foot by the
  setup: walk 1.34, run 3.08 m/s). No jump or crouch clips: done after the Animator by IK (hips lowered, two-bone leg IK onto the feet, which
  also follow slopes; legs tucked in the air). Raised items pull both arms up with arm IK. Head/neck follow the look pitch.
  First person: the body draws only as a shadow for the view camera (per camera, `Camera.onPreCull`), every other camera sees all of it.
  Third person (V): over-shoulder camera, `thirdPersonOrbit` for other angles.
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
- **Suit camera** (rule 1.e.iv): `RGBCameraCapture` on a child camera; mount Helmet (turns with the look) / Chest / Shoulder (M), P shows
  it in a corner (rendered from the same camera).
- **Hotbar** (`ActorHotbar`, 1-9 / scroll, LMB / RMB): items are `ActorItem` components on children of `Items`, in slot order. Each item
  builds its model in code and says where the body's hands go (`ArmTargets`: wrist position, finger and thumb direction, grip, IK or
  fingers only, elbow `pole`, `animBlend` 0 = at the target .. 1 = the arm keeps its animation, for blending in and out); `PoseWorld` puts the
  model in the hand. Items that know where the *thing* goes use `AstronautController.WristForGrip` (wrist target that puts the hand's grip
  point there) and place the model relative to the hand where it really is (`HandFrame`), so it stays in the hand while the arm blends.
  `CommandDeviceItem`: a 6.6 x 12 cm field handset held like a phone (palm behind, fingers round the left edge below the screen, elbow down),
  at chest height: look down to read it. Its screen is TextMeshPro text (`COMMAND n/5`, the command in big letters, READY / SENDING... /
  SENT TO ROVER; the send flashes it green). RMB (next, shown as « STAY ») and LMB (send, thumb push) bring it up in front of the look for
  1.6 s so it can be read. RMB picks FOLLOW/STAY/FETCH/COME/GIVE (`CommandDeviceItem.Sent` event + toast; not on ROS yet).
  `SignItem`: a 42 cm board with a 30 cm ArUco 4x4_50 tag on a 27 cm handle (tag id printed on the back, for first person). Lowered it
  hangs from the right fist at the side; LMB swings it up through the front (an underdamped spring: ~8 deg past upright, settles; a click
  mid-way turns it round) into both fists on the handle in front of the belly, board at chest height. The hands only touch the handle
  (they used to hold the board's edges and went through it). RMB next id, textures from `Resources/Textures/Aruco`. Items can also use `ActorItem.Reload` (R),
  `Held` (buttons held), `Zoom` (first-person FOV) and `HidesCrosshair`. The device takes typed codes (`CommandDeviceItem.AddCode`).
  Arms are short on these models (upper 0.18 + forearm 0.24 m) and the eye is 0.19 m in front of the root: hold things within ~0.3 m
  of the shoulder or the arm looks straight (`logArms` logs the right arm in the body frame).
- **Pickups** (`ItemPickup`): an item lying in the world (box collider + Rigidbody round a model, `ItemPickup.Drop`); within 2.2 m the HUD
  shows "[E] PICK UP ...", E adds it to the hotbar's next free slot and selects it.
- **Empty slots and poses:** hotbar slots after the items are empty (empty hands). **Hold T** = pose wheel (`SimMenuActors.UpdatePoseWheel`:
  8 places, the mouse flicks instead of turning, release to do it; tap T = stop). Poses are `ActorPose`s (`Scripts/Actors/ActorPose.cs`,
  list `ActorPose.All`), which fill the same hand targets as items (with an elbow `pole`), so the rover sees them; legs keep walking.
  Only `RoverArmPose` so far (the UBC Rover team pose: right forearm up, fist bent down like the gripper, left forearm flat under the
  elbow). The wheel's free places are for more poses / taunts (the beckoning gesture of rule 1.e.vi would be one).
- **True first person (no separate hands):** the camera rides in the body's own head (`Look` follows the head bone, smoothed), and the
  items move the body's real arms by two-bone IK, turn the wrists and close the fingers (`AimHand`, `Curl`: about the hand's own flexion
  axis, so it works whatever the bone axes are). So the player and every other camera (the rover's) see the same arms: the rover can tell
  whether the hands are up. Only the view camera leaves out what is around the eyes (`CharacterLook.HeadObjects`: head, fishbowl,
  hose, shoulder straps; the camera taped on the helmet), keeping their shadows. Switching items drops the arm and brings it back.
- **`Footprints`:** each foot that comes down presses a boot print (31 x 12 cm, tread lugs, rim) into the soil grid with the soil's own
  Bekker numbers (100 kg, 1.2 g walking, 2.2 g landing): 34 mm walking / 59 mm landing in wash sand, none on hardpack (its crust carries it).
  Wheels feel the prints. Needs a `SoilWorld` with ruts on; while an astronaut is controlled the `SoilRenderer` window follows it.
- **Test:** `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --actor-shots <dir>` (windowed, like `--sim-menu-shots`):
  takes control, walks, runs, strafes, crouches, jumps, raises the sign, walks on the nearest sand and looks at the prints, each suit camera
  mount, every outfit of each body type from the front (`look_<type>_<outfit>.png`), back to the rover; PNGs + log lines `[ActorShots]` / `[Footprints]`.
  Items: `... --no-audio --item-shots <dir>` (windowed): the device in first person (ahead, looking down 30/45, next command, send, walking)
  and third person, the sign raised and lowered in slow motion (side), raised from the front / close / behind / first person, walking
  with it; checks every frame that no finger joint or bone is inside the board (`[ItemShots]` PASS/FAIL, exit 1 on a fail).
- **Not done:** ROS for the device (and voice / gesture commands, 1.e.vi), parkour beyond the mantle (vaults, wall runs, a real climb clip), the beckoning gesture (the model has a Wave clip), picking things
  up (Fetch/Give belong to the rover), more actors, named look presets per actor, the creator on the title screen. The walk clip puts the feet nearly in one line, so prints are close to single file.
