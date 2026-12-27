# Actors: the playable astronaut (model, character creator, controller, items, footprints)

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

Code `Scripts/Actors/`, menu glue `Tools/SimMenuActors.cs`, setup `Editor/AstronautSetup.cs` (menu `SimFlake > Actors > Set Up Astronaut`,
or `-executeMethod SimFlake.EditorTools.AstronautSetup.SetUpFromCommandLine`: import settings, materials, prefab, and the instance in
UrcAutonomySite at the rules' ASTRONAUT point; rebuilds the prefab, so edit the code, not the prefab; ~2 min). Rules it serves: `claude/urc-rules.md`.
- **Tab** (SimMenu) cycles rover -> each `Actor` -> rover; with no actor in the world, one is brought in from `Resources/Actors/Astronaut`
  3 m right of the rover (any scene). The controlled actor owns the view camera and WASD/mouse; the rover keeps running (arrows, ROS).
  V/T are the actor's while it is controlled. New kinds of actor (judge, setup crew): subclass `Actor`.
- **Multiplayer** (`claude/multiplayer.md`): every joined player gets an astronaut of their own, simulated on their machine and shown
  elsewhere as a stripped puppet posed from bone snapshots. An item that other players must see in a particular state overrides
  `ActorItem.NetState` (sign: tag id; command device: command + flash); `ActorItem.WorldModel` is the model in hand. Items that
  can lie in the world (the shotgun, the Mossberg) register with `ItemPickup.RegisterKind` (give, model, mass): dropped where their holder dies,
  made on other players' astronauts, copied to clients.
- **Item menu and guns** (2026-12-05, the user's call): the **Konami code** (↑ ↑ ↓ ↓ ← → ← → B A, keys at most 1.5 s apart) with the
  command device in hand opens the item menu (`Tools/SimMenuItemMenu.cs`; it replaced the typed code `shotgun`; arrow keys reach
  codes as ↑ ↓ ← →, `CommandDeviceItem.Arrows`). The arrows also drive the rover while you type them (arrow-key drive is always on).
  Click or 1-4: SHOTGUN (sawn-off double-barrel), MOSSBERG 500, M1911A1, ROCK PICK HAMMER, straight into the hand (Esc closes; it counts as
  `SimMenu.IsOpen`). Guns are made locally (`SimMenu.GiveGun`, also on a network client: the host learns from the hotbar labels);
  a hammer is a new world object (`HammerItem.GiveNew`/`SpawnFor`, a scene root "Rock pick hammer (item menu N)", at most 8 per
  world; on a client the host makes it and sends `HammerSpawn`, everyone makes the same one by name, it syncs as a body, the asker
  picks it up). Not a claw hammer: the URC rock pick is the only hammer modelled.
  **Mossberg 500** (`ShotgunItem` with `pump`, model `MossbergModel`: the 18.5" 6-shot pump built in code from its published size:
  1.003 m, 470 mm barrel, 14" pull, drops 1.5" / 2.5", 3.1 kg; receiver, tube, forend and its 95 mm stroke sized from photos,
  estimates). 5 in the tube + 1 chambered, 9 pellets of 00 buck in a 0.8 deg cone (cylinder bore; the sawn-off double is 2.2 deg).
  LMB fires a live chambered shell; with a fired case or nothing chambered LMB pumps (0.42 s: the forend, action bars and bolt slide
  back, the case flies out of the port on the right, forward chambers the next from the tube); empty, it clicks. R loads the tube
  one shell per 0.7 s through the loading port until full (gun rolled right side down under the arm; the left hand fetches each
  shell from the belt and thumbs it in); LMB stops loading. RMB: along the receiver's flat top to the brass bead. `NetState` =
  cases ejected + a reloading bit, so other players' copies pump, break open, load and drop the same cases (with the sounds).
  The double's R really breaks it open (barrels on a hinge, 2.0 s, cases thrown over the shoulder, shells from the belt into
  the chambers). Animations, sounds (`GunSounds`, synthesised) and how they were checked: `claude/cake/shotgun.md`.
  **M1911A1** (`PistolItem`, model `M1911Model`, 2026-12-06): a .45 pistol worked part by part like the guns in Receiver (no
  auto-reload, no round counter; slide, magazine, slide stop, safety, hammer and press check each on their own key; the slide
  is a spring-mass model). Controls, mechanics, numbers and how it was checked: `claude/cake/pistol.md`; test `--pistol-shots <dir>`.
  Hand animation (2026-12-07): `--pistol-anim <dir> [--pistol-anim-dt 0.1] [--pistol-anim-only rack,...]` takes a picture every dt
  of game time through each act, six views at once (first person, body-fixed right and front left, gun-fixed right, left and
  above), and logs `wrist off target R/L mm` per frame (`<-- HAND OFF` over 15 mm: the arm couldn't get there);
  `tools/pistol_anim_sheet.sh <dir>` makes contact sheets. What it found and fixed: the body's arms are short for its hands
  (upper + fore 0.42 m, wrist to knuckles 0.15 m), so aiming 0.46 m out left the gun floating 8-12 cm in front of both hands;
  `PistolItem.KeepInReach` now draws the gun back along its bore until every wrist the act needs is within 97 % of the arm
  (aiming: along the sight line, so the sights stay true; the grip ends ~0.32 m from the eye). Firing grip turned into a
  handshake on the gun (fingers round the front strap, not down it). Rack = overhand push-pull, canted 40 deg; magazine
  drawn fingers-down from the pouch, turned upright on the way, seated with the heel of the palm; press check = pinch under the
  dust cover; cock / decock / slide stop / magazine catch put a thumb tip on the part (`AstronautController.WristForThumbTip`).
  Hands turn smoothly between holds (no snapping). No separate thumb joint: the safety only leans the hand a third of the way.
  Ready and aim arms (2026-12-11, the user: "the pistol arms look like crap"): the ready was held above the shoulders (wrists
  9 cm higher) and followed the look's pitch fully, so looking up lifted it out of reach and `KeepInReach` drew it back into
  the face, elbows flared out sideways, forearms flat across the view (worst on the Feminine body and a wide FOV). Now the
  ready (`HipLocal` (0.05, -0.2, 0.4)) follows half the look's pitch (`readyFrame`; thumb jobs stay in it), arms nearly
  straight, and at the ready / aiming the elbows point down from the shoulders a little out (forearms come up into the view
  from below); the work acts (rack, magazine, cock, ...) keep their old sideways poles (blended by `WorkWeight`).
  `--pistol-anim` takes `--pistol-anim-fov <deg>` (also a big first-person picture `<name>_fp.png` at that FOV),
  `--pistol-anim-pitch <deg>` (+ = down), `--pistol-anim-parkour`; any test takes `--character-save <look.json>` to wear that
  look instead of the default (e.g. a copy of the user's `character.json`).
  **Hand size:** every body's hands are drawn at `AstronautController.HandScale` = 0.75 (the wrist bone scaled each LateUpdate,
  fingers and skin follow; 2026-12-07): wrist to knuckles 0.114 m instead of the model's 0.152 m (a real hand ~0.10 m). Holds
  measure the bones, so they follow; the pistol's grip points (`M1911Model.GripRight/GripLeft`) were retuned for it.
  Tests: `--shotgun-shots` (Konami code timing, menu, both guns; pictures `0a_item_menu`, `m1`..`m8`); `--gun-anim-shots <dir>`
  (frame sequences of fire, reload, pump and tube loading at 30 fps game time, third person from the side and first person, plus
  the sounds as WAVs; `tools/gun_anim_sheet.sh <dir>` makes contact sheets).
  **Running with a gun** (`AstronautCarry.cs`, 2026-12-10; the user: "the guns just float"). Items place themselves from the
  eye (`Look`, steadied), so at a run the gun hung dead still while the chest bounced and twisted under it; in parkour the
  hands left it to pump or swing (it hung in the air, the hands 40-70 cm away). Now:
  `AstronautController.Carried(ref pos, ref rot)` moves an item's pose with the chest's quick motion (the chest in the body
  frame against a 0.3 s low-pass: bob and roll followed 80 %, twist 20 %), then adds the thing's inertia from
  `ActorItem.HeldHeft` (mass, centre of mass ahead of the hold, length, span between the hands): a mass on the two arms'
  springs (4000 N/m per hand, 2.5 kg of forearms and hands, damping 0.6) and its pitch/yaw about the hold (wrists 12 N m/rad
  + the hands' springs across the span), driven by the chest's acceleration; shown through a soft limit (3 cm, 6 / 5 deg).
  All estimates. A gun in hand also squares the shoulders (70 % of the chest's quick twist taken out: the run clip swings them
  ~55 deg peak to peak, which carried the forend out of reach). `RunCarry` (0..1, the run's pace) puts items into a run carry:
  the shotguns go to **port arms** (`TorsoPose`: against the torso, leaning with a sprint; right hand at the right hip, muzzle
  up to the left, left hand on the forend; in first person turned more ahead so the barrel crosses the bottom of the view; a
  reach guard moves it towards the left shoulder if the forend gets out of reach), the pistol to a compressed ready (in to the
  chest, muzzle 25 deg down; 40 % of that in first person). A shot brings the gun straight up to the hip pose for 1 s
  (`raisedAt`: the bore points where the shot goes). `ActorItem.HandsStayRunning` (guns, hammer) keeps the hands on the item
  in the parkour sprint / jog. The hammer's carry moves with the chest too.
  Test: `-batchmode --world ChassisPlayground --gun-run-shots <dir> [--gun-run-only double,pump,pistol]` runs with each gun
  at the normal run and the parkour sprint, pictures from a pacing side camera and first person (`tools/gun_anim_sheet.sh`),
  `[GunRun]` lines (wrist slide on the gun, left wrist short of the forend, bob against chest / ground, swing, chest twist,
  inertia, hold geometry in the eye frame); exit 1 on a hand off its gun by > 3 cm. Before: double / pump left hand 9 cm
  slide at a run, both hands 41-70 cm off every gun in the sprint; gun yaw swing ~0. After: 0 cm everywhere (pump sprint
  needed the reach guard), yaw swing 4-8 deg at a run, muzzle dip +-2 deg per stride at a run, +-5 deg sprinting.
  **How the guns move** (2026-12-27; `Actors/GunHold.cs`, `GunStow.cs`, the "standing behind a gun" part of `AstronautCarry.cs`):
  - *Stance.* These arms are 0.42 m; square to the target the left wrist was 19 cm (double) / 23-29 cm (Mossberg) short of the forend.
    A gun gives a `BodyHold` (`IHeldGun.Hold`) and `AstronautController.HoldStance` bends the body to it before the hands are
    placed: long guns turn the upper body side-on (ready 28 / 40 deg, aiming 40 / 54 deg: double / pump), reach the left shoulder
    blade forward (18-34 deg), lean in, tip the head to the stock and move the eye 3.5 cm over it; the head keeps looking
    ahead. The pistol stays square, leaning 2-5 deg. What is left out of reach is taken by drawing the gun back along its bore
    (`LastPullBack`, 2-7 cm; aiming: along the line of sight). `UpdateCarry` follows the chest as it was before the stance.
  - *Time laws.* `Blend` = a minimum-jerk ramp with a spring behind it (runs 2-4 % past, settles; reversible any time): aim, load,
    draw, the pistol's work poses. `HandPath` = quintic through several places (shells, magazine). `HandTrack` = when a hand's
    job changes it starts from the place and speed it had. `GunSprings` = recoil and jolts, lag behind the look, breathing and drift.
  - *Recoil* from momentum: 12 ga ~14 N s into gun + hands (+ 6 kg of shoulder when aimed): 2.7 m/s back at the hip, ~1.2 aimed;
    muzzle rise from the bore's height over the hold and the gun's inertia (double 6 rad/s, pump 2.7, x 0.6 aimed), then a spring
    (14-18 rad/s, damping 0.5). The chest gives a few ms later (`BodyHold.push`), the view kicks ~2 deg (pistol 0.8). The parts
    push too: barrels dropping onto their stop, shells seating, the latch, the pump at its stops, the magazine, the slide home.
    The M1911's own recoil and slide model are unchanged. All estimates.
  - *Where shots go* has not changed: pellets go to the aim point (limited to 8 deg from the bore without sway and lag), the
    .45 along its bore. LMB while a gun is still coming up (drawn, run carry, loading) waits for it: ~0.1-0.2 s, then fires.
  - *Hands*: shells lie in the fingers on the way from the belt and are pushed in by the thumb; the M1911's magazine goes from
    pouch to well in one sweep, driven home by the heel of the hand; the slide is pulled by an arm that speeds up (14 m/s2 to 0.6 m/s).
  - `GunMath.OwnDraw` = false: the hands draw and stow (`AstronautHands.cs`), the guns only hold. True = their own draw (`GunStow`).
  Test: `-batchmode --world WaypointTask --gun-motion <dir> [--gun-motion-only double,pump_load,pistol_rack,...] [--gun-motion-pitch <deg>]`
  runs every act of the three guns at 60 frames per game second: `[GunMotion]` lines (wrist off its target, slide of the hand on the
  part it holds, wrist acceleration and jerk, upper-arm and gun steps per frame), a CSV and rows of pictures (first person, right,
  front left, close); `tools/gun_motion_sheet.sh <dir>` makes contact sheets; `--gun-motion-set Class.field=1,2,3;...` tries a
  static value without a rebuild.
  - *Muzzle flash* (`DamageEffects.Muzzle`): A ball of burning gas at the muzzle for 2-3 frames, a tongue of streaks ahead of it, burning powder grains for the 12 gauge, and smoke
    thrown out fast that the air stops (sizes, speeds and opacity are estimates by eye, not measured).
- **Health, damage and death** (`ActorHealth`, `Ragdoll`; 2026-12-05): every astronaut (AstronautController adds it) and network
  puppet has hidden health, 100, back to full from nothing in 60 s. Weapons hit body parts: capsules between bones (ray maths,
  no colliders, so lidar / footing / pointing rays don't change), each with its damage per 00-buckshot pellet at full power:
  head and neck 100 (one pellet kills), chest 40 (a blast kills), belly 25, hips 20, thigh 14, upper arm 10, shin 9, forearm 7,
  hand and foot 5; the shotgun's range fall-off scales it (full to 10 m, nothing at 40 m). Being hit flashes the screen red.
  At 0: `AstronautController` lets go (control released, CharacterController, Animator and footprints off, hotbar off), items of a
  registered kind drop as pickups, and `Ragdoll.Make` turns the skeleton into 11 rigid bodies (pelvis on the topmost skinned bone,
  chest, head, upper / lower arms and legs; capsules from the bones; CharacterJoints; ~85 kg; parts don't collide with each other)
  pushed by the pellets that killed. The body stays. Tab skips dead actors (`Actor.CanControl`) and doesn't bring in a fresh
  astronaut once someone has died (or on a network client). No respawn (a new world brings everyone back).
  **Death view** (`Tools/SimMenuDeath.cs`): if you were playing the one who died, the view stays in their eyes as the body falls
  (the eye's pose relative to the head bone at the moment of death, following that bone; the head and helmet hidden from this
  camera only). On a network client it follows the host's body puppet once it arrives (the view holds still until then).
  Tab or V leaves the body and follows the rover. In multiplayer the host decides all of it (`claude/multiplayer.md`, phase 5).
- **Ragdoll on purpose: K, and getting up** (`Actors/AstronautLimp.cs`, part of `AstronautController`; 2026-12-10): K makes
  the living astronaut go limp: the same ragdoll as a death (`ActorHealth.MakeRagdoll` -> `Ragdoll.Make`), each part carrying on at the
  velocity and spin the animation had it at (`TrackMotion` / `PassOnMotion`; a swinging leg swings on), the item in hand put away, controller / Animator / footprints off. You keep
  the body: first person stays in the eyes (the eye's pose on the head bone, the mouse looks round +-90 / +-75 deg), V orbits a
  camera round the hips. Hits still count and push the body (`ActorHealth.Damage` pushes the ragdoll at once); a death while
  limp keeps that ragdoll (no second one); the quick hit reject is centred on the hips (a limp body lies away from its root).
  K again = get up, as soon as the pelvis moves slower than 0.5 m/s (at most 2.5 s wait): `Ragdoll.Remove` takes it apart
  (joints, colliders, bodies, immediately), the root goes under the hips facing the feet (on the back) or the head (face down:
  chest's belly side from its pose at going limp), the pelvis is put back where it lay, and a ~2.7 s get-up animation runs.
  The model has no get-up clips: like the mantle, keyframes (`SupineKeys`, `ProneKeys`) of the hip centre (root frame),
  pelvis tilt, spine bend (spread over Abdomen / Torso / Chest), head, ankle targets with knee directions (two-bone IK) and
  palm-down hand targets, Catmull-Rom between keys, on top of the standing gait pose; the first 0.6 s blends every bone from the
  ragdoll's pose. On the back: prop up on the hands, sit up with the knees drawn in, rock over the feet into a squat (hands
  forward), stand. Face down: push up, hands and knees, kneel on the right knee with the left foot forward (hand on the knee),
  stand. The last key hands back to the clip (weight 0); the item comes back, walking resumes. HUD: RAGDOLL / GETTING UP and
  `[K] RAGDOLL` on the key line. `Teleport` stands up at once (`EndLimpNow`, the pose from before going limp).
  Multiplayer: physics is the host's, so a client asks it (`Limp`), the host ragdolls its puppet and sends the bones back
  (`LimpPose`); the getting up is the client's own (`claude/multiplayer.md`, phase 5).
  **Test:** `<player> -batchmode --world WaypointTask --ragdoll-shots <dir> [--ragdoll-dt 0.15]` (graphics, no window needed):
  shoved onto the back, running and shoved face down, limp and shot in the thigh (hurt, moved, still gets up), and last killed
  while limp (same ragdoll, K does nothing). In this rig the foot bones hang from the root, not the shins (IK targets): `RagdollFeet` holds them on the shins' ends while limp
  or dead, `GetUpFoot` while getting up; knees and elbows are hinges (straight .. 138 deg). Checks lying (hips < 0.45 m), the side it gets up from, item away and back,
  standing (hips 0.75-1.05 m), walking after; pictures `<case>_up_<ms>.png` (side | front | first person). 2026-12-10: all
  pass; up in ~3.0 s after K (2.7 s animation), hips 0.91-0.93 m after, 1.31 m walked in the next second.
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
  which every astronaut loads in `Awake` (`useSavedLook`), so it carries across scenes and runs. `--actor-shots`
  ignores the save (they show the default look). One look for all astronauts.
  **SAVED CHARACTERS** (bottom of the tab): name + SAVE (OVERWRITE if the name exists, case-insensitive; Enter saves), then each save
  newest first with LOAD and DELETE (asks SURE? once); ● marks the one being worn. Stored by `LocalSaves` (see Local saves).
  Test: `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --character-shots <dir>` (windowed): pictures of the tab with
  a few looks (saved in `<dir>`, never the real save), checks the save round-trips and that a newly brought-in astronaut wears it
  (`[CharacterShots]` lines, exit 1 if not).
- **`AstronautController`:** CharacterController (walk 1.4, run 3.2, crouch 0.7 m/s, jump 0.4 m). The body is posed in `LateUpdate` in this order:
  gait (hips, spine, head, legs, arms) -> eyes (`FollowHead`) -> items / poses (arm IK, fingers) -> view camera. First person: the body draws only as a
  shadow for the view camera (per camera, `Camera.onPreCull`), every other camera sees all of it. Third person (V): over-shoulder camera on a spring
  (0.075 s sideways, 0.11 s up; closes in on an obstacle at once, backs off at 4/s), V glides between the views in 0.32 s (`CameraTo`), `thirdPersonOrbit` for other angles.
- **The gait** (`AstronautGait.cs`, part of `AstronautController`; 2026-12-27) is procedural. The clips only give the rig its rest posture and its lengths:
  `MeasureRig` samples Idle / Walk / Run once per skeleton (cached), so it works on both body types.
  - **Feet are planted in the world.** A stride clock (`gaitPhase`: left lifts at 0, right at 0.5, a foot swings for `swingShare`) says when, `Predict` where the
    root will be when the foot lands says where. Between, a Hermite curve from the ankle's velocity at toe-off. On the ground the sole lands heel first, slaps flat and
    rolls off its toe (toes first backwards and crouched). Walking cadence from the walk ratio (step length / cadence = 0.0065 m per step/min), running 0.68-0.76 s
    per stride, sideways and backwards shorter and quicker; each step varies a few %. The legs go over from walk to run at 2.05-2.7 m/s.
  - **Standing:** a foot more than 11 cm or 22 deg from where it should be steps there, one at a time: so stops finish their step and a turn on the spot is stepped
    round. Head and eyes lead a turn, the chest follows, the hips (`HipYaw`) wait until 38 deg (or 0.9 s) and then come round.
  - **Ground:** soles lie on the slope, the pelvis comes down for the lower foot before it lands (`needDrop`), the knee never quite straightens (soft limit), a shoe isn't put
    under a step's face (`Shifts`) and goes up before it goes forward. Steps the controller climbs in one frame are taken by the legs (`stepOff`).
  - **Weight:** springs. Leans into the acceleration (a third of a/g, estimate), arms are loose pendulums under the chest, a landing carries on down at the speed it
    came with (`comp`), a jump's push-off is pose only (the jump itself is immediate). At rest: breathing, a weight shift every 3.5-8.5 s, slow drift of hips, chest and gaze.
  - **For others:** `BreathPhase` (0..1, inhale 0..0.45), `Exertion` (0 rested .. 1), `Breathed(bool inhale)`, `FootDown(foot, ground point under the ankle, heading,
    touch speed, landing)` at the frame the drawn sole touches, `GaitRun`, `HipYaw`. `Footprints` hangs on `FootDown`.
  - **Eyes:** the rest height is the idle clip's; of the body's bob 40 % (walk) / 20 % (run) is left, 38 % of a landing's dip, no rotation: 18 mm up and down walking, 15 running, 24 sprinting.
  - **Test:** `<player> -batchmode --world ChassisPlayground --loco-shots <dir> [--loco-only walk,jump*] [--loco-body Feminine] [--loco-nopics] [--loco-trace] [--loco-fps 30] [--loco-repeat 12] [--loco-item]` (`Tools/SimMenuLoco.cs`):
    40 movements on its own floor, slopes and steps, a contact sheet each (side view on top, front left below), and `[Loco]` lines: slide of the sole's contact point per step,
    sole height, biggest joint jump (deg/frame^2 at 60 fps), pelvis, knees, eyes; exit 1 over a limit. A toe skimming under 12 mm over the ground counts as slide.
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
  `SignItem`: a 42 cm board with a 30 cm ArUco 4x4_50 tag on a 27 cm handle (tag id printed on the back, for first person). Lowered it hangs from the right
  fist and swings there; LMB swings it up through the front (underdamped spring, a few deg past upright). Raised, the right fist is close under the
  board and the open left hand steadies the lower edge (the arms are too short for both fists on the handle). It sways with the grip's
  acceleration, the turn and the air (pendulum 6.8 rad/s hanging, 17 rad/s held; estimates from size and density). RMB = next id: the left
  hand pushes the front sheet up over the top edge into a pocket on the back, the next one is under it; a lowered sign comes up for it by itself.
  Textures from `Resources/Textures/Aruco`. Items can also use `ActorItem.Reload` (R),
  `Held` (buttons held), `Zoom` (first-person FOV) and `HidesCrosshair`. The device takes typed codes (`CommandDeviceItem.AddCode`).
  Arms are short on these models (upper 0.18 + forearm 0.24 m) and the eye is 0.19 m in front of the root: hold things within ~0.3 m
  of the shoulder or the arm looks straight (`logArms` logs the right arm in the body frame).
- **Pickups** (`ItemPickup`): an item lying in the world (box collider + Rigidbody round a model, `ItemPickup.Drop`); within 2.2 m the HUD
  shows "[E] PICK UP ...", E adds it to the hotbar's next free slot and selects it. `hidden` drops the prompt, `needsAim` also wants the
  crosshair on it (the eye's ray hits it first, or a 5 cm cast finds it no further than what the ray hits); the rock pick hammer uses both (an easter egg).
- **Empty slots and poses:** hotbar slots after the items are empty (empty hands). **Hold T** = pose wheel (`SimMenuActors.UpdatePoseWheel`:
  8 places, the mouse flicks instead of turning, release to do it; tap T = stop). Poses are `ActorPose`s (`Scripts/Actors/ActorPose.cs`,
  list `ActorPose.All`), which fill the same hand targets as items (with an elbow `pole`), so the rover sees them; legs keep walking.
  Clockwise from the top: COME HERE (rule 1.e.vi beckoning), STOP, POINT (where you look), THUMBS UP, WAVE, SALUTE (ends by itself, 2.4 s), CELEBRATE (3.6 s), ROVER ARM.
  Given as arm angles (`AstronautController.ArmPose`), so they fit every body; `Body()` adds lean / twist / nod, `Length` = ends by itself. What is in the hand is put away first.
  `ActorPose.All[0]` is no longer the rover arm: look a pose up by type.
- **True first person (no separate hands):** the camera rides in the body's own head (`Look` follows the head bone, smoothed), and the
  items move the body's real arms by two-bone IK, turn the wrists and close the fingers (`AimHand`, `Curl`: about the hand's own flexion
  axis, so it works whatever the bone axes are). So the player and every other camera (the rover's) see the same arms: the rover can tell
  whether the hands are up. Only the view camera leaves out what is around the eyes (`CharacterLook.HeadObjects`: head, fishbowl,
  hose, shoulder straps; the camera taped on the helmet), keeping their shadows.
- **Hands** (`AstronautHands.cs`): items and poses only say where a hand should be *now*; when the source changes (another item, a pose, a new
  `HandTarget.phase`) the hand carries on from its place and speed and the difference dies out as a minimum-jerk quintic, as a turn round the shoulder.
  Elbow swivel and each finger are critically damped springs, half of the hand's twist goes into the forearm, the collarbone follows high reaches.
  Switching: stow -> reach -> hold. `Hotbar.Current` is the choice (at once), `ItemInHand` what is really in the hand, `HandsReady` when it can be used (a click
  before that is kept 0.8 s). Not in the hand, things are worn: `ActorItem.StowPlace` (device in the right pocket, sign between back and pack, hammer on the belt, long guns
  across the back, pistol on the hip), `TakeHold` (how it is grabbed), `StowTurn` (a turn of its own, the sign's), `DrawTime`.
  `ItemPickup` -> `PickUpFrom`: the body bends / steps until the hand is at the thing (`BendFor`), then takes it; `PutDownAt` / `OnStowed` = the same downwards.
  `ItemHandled` event (astronaut, item, taken) for sounds. `HandsBody` / `HandsLean` move hips and spine.
  A move lasts at least as long as the arm needs for its turn round the shoulder (`MaxSwing` 760 deg/s peak); long guns come over the shoulder on a curve of their own (`bulge`), the left
  hand waits in front and meets the forend there (`meetL`). `GunMath.OwnDraw = false`: the hands, not the guns, do draw and stow (true = the guns' own draw).
  Draw / stow of the shotguns: right wrist 302-315 -> 57-65 m/s2, upper arm 36-44 -> at most 13.7 deg per frame at 60 fps (`--gun-motion <dir> [--gun-motion-body Feminine]`).
  **Trap:** the feminine clips don't write the spine bones, so turning them every LateUpdate adds up (the body folded over): `UndoTurns` / `KeepTurns`. Test both bodies.
  **Test:** `<player> -batchmode --world ChassisPlayground --no-audio --hands-anim <dir> [--hands-anim-only sw_*,sign_next] [--hands-anim-body Feminine] [--hands-anim-dt 0.06]`
  (graphics, no window): contact sheets (first person / front / side / behind, poses also from a camera 7 m away), a csv and a `[HandsAnim]` line per case (speed, acceleration,
  elbow, wrist, distance from the target once arrived, slide in the hand). `--hands-anim-only hud` in a window: item bar and pose wheel, frame by frame.
  When something is picked up the gait does the body's part: `HandsDrop` lowers its hips, `HandsShift` moves them, and `StandSpot` puts the left foot out (one step, and one back).
- **`Footprints`:** each foot that comes down (`AstronautController.FootDown`, the visible touch-down) presses a boot print (31 x 12 cm, tread lugs, rim) into the soil grid with the soil's own
  Bekker numbers (100 kg, 1.2 g walking, 2 g running, 2.2 g landing, 1 g stepping on the spot): 34 mm walking / 59 mm landing in wash sand, none on hardpack (its crust carries it).
  Wheels feel the prints. Needs a `SoilWorld` with ruts on; while an astronaut is controlled the `SoilRenderer` window follows it.
- **Test:** `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --actor-shots <dir>` (windowed, like `--sim-menu-shots`):
  takes control, walks, runs, strafes, crouches, jumps, raises the sign, walks on the nearest sand and looks at the prints, each suit camera
  mount, every outfit of each body type from the front (`look_<type>_<outfit>.png`), back to the rover; PNGs + log lines `[ActorShots]` / `[Footprints]`.
  Items: `... --no-audio --item-shots <dir>` (windowed): the device in first person (ahead, looking down 30/45, next command, send, walking)
  and third person, the sign raised and lowered in slow motion (side), raised from the front / close / behind / first person, walking
  with it; checks every frame that no finger joint or bone is inside the board (`[ItemShots]` PASS/FAIL, exit 1 on a fail).
- **Not done:** ROS for the device (and voice / gesture commands, 1.e.vi), picking things
  up (Fetch/Give belong to the rover), more actors, named look presets per actor, the creator on the title screen.
- **Sounds** of the astronaut and the guns: `claude/sound-model.md`, 3.5-3.7. The parkour sprint's and mantle's legs are the gait's (`AstronautGait.cs`); the arms' swing and the climb
  itself are `AstronautParkour.cs`.
