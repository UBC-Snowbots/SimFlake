# Equipment Servicing task (URC 2027 rules 1.d)

The SERVICING task on the URC site (`TaskWorlds/UrcAutonomySite`, picked on the title's TASK row, in Esc > ROVER AND WORLD, or with
`--task servicing`). This note covers what URC asks for, where the sim puts the course, the props on it and how they are tested.
Built 2026-12-07 on the pattern of the astrobiology task (`astrobiology.md`, which also explains `TaskSite`). The props themselves are
in `props.md`; what the rules say about each object (E1-E11) is in `urc-interactables.md`.

## What the rules ask (1.d, PDF sha256 `356549…678d`; Q&A re-read 2026-12-07, nothing new since 2026-11-12)

- **1.d.i:** the mission may start as soon as **10 minutes after Autonomy**, **"operating from the same C2 station on an adjacent
  course"**. The rover travels **up to 100 m across relatively flat terrain** to a mock-up lander. Everything to interact with is
  **between the ground and 1.5 m**. **30 minutes**, points per task done.
- **1.d.ii**, "delivering a cached science sample to a lander and performing maintenance", in any order:
  - sample tube (test-tube sized) into a larger cache container, close the lid, turn the lock;
  - carry the cache to the lander (handle ≥ 10 cm long, ≤ 5 cm across; < 5 kg);
  - open a drawer on the lander, put the cache in a tight-fitting space, close the drawer;
  - undo a latch on a hinged panel and open it;
  - autonomous typing of a 3-6 letter launch key (K552 + e-paper display, 2 cm 4x4_50 tags);
  - key from one tubular lock to another and turn it (1 cm tags);
  - connect a hose from a fuel tank to the lander (1.5" cam-lock, gasket cut to half, push-on);
  - a ¼-turn lever valve; push buttons, flip switches, turn knobs.
- **Q&A:**
  - Equip Q1: every task is doable by an astronaut with one gloved hand.
  - Equip Q2: touching the keyboard in manual control is penalised, the screen never; the lander's metal frame may be touched.
  - Equip Q3, Q6: no auto-repeat; the judges reset the display; best attempt counts.
  - Equip Q4: re-weigh within the 10 minutes if anything was added since Autonomy.
  - Equip Q5: confirmation (not scoring) may be asked for tasks with poor visual feedback.
  - Rover Q9: no drones. Rover Q13: the servicing course is "significantly closer" than 1 km.
- **Not given in the rules:** the lander's look or size (photos: "The lander" below), where the tube and the cache start, the drawer, panel, latch, tank and hose
  (length, kind), the inlet's place. Everything below about those is our choice.

## Where the sim puts it

- **C2:** the autonomy one (1.d.i), so the scene isn't shifted: Unity coordinates are the autonomy task's (unity = site - (-600, 590)).
- **Course:** south of the C2. The autonomy course leaves east (gate, mission start, astronaut, T1 / T2 to the south-east), so the
  plain to the south is the "adjacent course". The lander spot was picked by scoring every 4 m within 60-105 m of the C2 for:
  - flat (steepest within 4 m), not wash sand;
  - the straight lane from the start (slope, shrubs and boulders near it);
  - radio view of the 3 m mast;
  - at least 35 m from the autonomy objects.

  Then it was checked on the aerial photo: a pale, open hardpack plain. `SnapServicing` moves it to the flattest spot within 10 m
  that has no shrub within 5 m and no boulder within 8 m.
- **Numbers** (`servicing.csv`, written by the builder):

  | Place | Site (x, z) | Unity (x, z) | Notes |
  |---|---|---|---|
  | Lander | (-610, 498) | (-10, -92) | 90 m from the C2, under 1° within 4 m, nearest shrub 16 m, hardpack |
  | Rover start | (-608.2, 579.0) | (-8.2, -11.0) | 9 m from the C2 toward the lander, heading 181°; GNSS origin 38.4232295, -110.7839533, 1375.5 m |
  | Lane | | | 81 m start → lander, climb +0.4 m, steepest 4.2°, all hardpack, in radio view the whole way |

- **Stones:** the StoneField keeps clear 6 m round the lander, 4 m at the start and 2.5 m at the sample station. The lane itself
  has its normal stones.
- **Other objects:** the autonomy objects (gate, AR posts, drone pad, flags, the fetch hammer, the staged servicing props by the C2)
  are off in this task. The astronaut (a team member) stands beside the C2, and the spectator camera looks down the lane from the
  side.

## What is on the course

- **Mock lander:** `LanderBuilder`, the same as in the Warehouse and by the autonomy C2, standing on its own legs (the builder lets each foot
  down to the terrain, `LanderFoot` raises it onto the soil's relief at run time), its FRONT face toward the start. Next section.
- **Working props** (2026-12-12; they replaced the static stand-ins). What each is, where its numbers come from and how it works:
  "The props" below.
  - On every lander (`LanderBuilder`): the **drawer** (E4), the **latched hinged panel** (E5), the **fuel inlet** (E9) low on the front, 0.56 m
    up, its plug 0.16 m out.
  - On the course and in the Warehouse (`ServicingBuilder`): the **fuel tank** (a 55 gal drum, PLACEHOLDER) 2.6 m left of the inlet with
    the 25 ft **hose** laid out toward the rover's side and back, its coupler ~1.5 m from the inlet; the **sample tube** in a rack and the
    open **cache** 3.2 m ahead of the rover start. The rover would case the sample there and carry the cache 81 m to the drawer. Our
    reading of "transport it to the lander".

## The lander (`LanderBuilder`, rebuilt 2026-12-12 from photos)

**Sources** (the photos aren't in the repo: not ours):
- **2025:** Utah State's news story
  (<https://engineering.usu.edu/news/main-feed/2025/usu-mars-rover-team-places-among-top-teams-in-international-rover-challenge>, picture
  `mars-rover-2-web.jpg`): the drawer's side, drawer open.
- **2022:** figure 1 of J. Peck's thesis "Training Lander for Rover Arm Testing", Utah State 2025
  (<https://digitalcommons.usu.edu/honors/1022>, opens in a browser only): the controls' side. The same lander from another side. The thesis' own
  plywood trainer has no sizes of the real one.
- **The cache going into the drawer:** a small picture on Waterloo's wiki page "URC Lander Research" (browser only). Its text is the 2022 rules.
- **2022 rules** (PDF sha256 `884db5…f408`): the same task list as 2027's plus three tasks since dropped (tighten the drawer's captive 5/16 in hex screw;
  a 4-way joystick pointing an antenna with a gauge; a USB stick into a slot) and without keys, hose, valve, tube and launch key.

**How it was measured:** one hexagonal prism + roof + three feet, one free camera per photo (focal length, pose), least squares on the corners
in both photos together: every body corner fits within 1 px, from any starting guess. Features were then read off by casting their pixels onto
their face. **Scale** = the rovers' wheels, standing on the same ground, taken as 30 cm ones (our assumption; both photos: hexagon side 0.50-0.57 m; used **0.51**). Checks: the
lamps' bezels come out 31 mm (22 mm industrial ones are 30), lamps in a row agree within 2 mm in height, both latches are at 0.930 m. So
the proportions are good to a few %, absolute sizes to ~5-10 %.

| | m |
|---|---|
| Body | hexagon, side 0.51 (0.88 across the flats), from 0.465 to 1.374 up |
| Roof | pointed, to a 0.20 wide lid at 1.79-1.81 |
| Legs | three, on every other face, ladder-shaped, pads 0.30 across at 0.763 from the axis |

**Faces**, going right round it seen from outside (frames: `LanderBuilder.Face`):
- **CONTROLS** (as in 2022): six buttons (red, yellow, green, twice) at 1.03 m; seven toggle switches under red flip-up covers, six at 0.96 m and
  one at 0.89; a red knob; a small black rectangle we can't identify; the hinged door, 385 x 287 mm, middle at 0.71 m.
- leg. **FRONT**: in 2022-2025 it held the antenna, gauge, joystick and a red tray, all for tasks the 2027 rules dropped. **Our guess:** 2027's new
  tasks go here: locks and key at 1.115 m, the keyboard panel (keyboard 0.80, display above), valve and fuel inlet at 0.55.
- leg. **DRAWER** (as in 2025): name plate, an L-handle and a selector on red bases at 0.93 m, the drawer (front 427 x 245 mm, middle 0.68 m).
- leg.

**Check after changing it:** `--servicing-only drawer,photo` renders `*_photo2025.jpg` and `*_photo2022.jpg` from the photos' solved cameras, same size as the
photos: lay them over each other. It caught rungs and pads twice too fat (Unity's built-in `Cylinder.fbx` has radius 1, the primitive 0.5).

## The props (drawer, panel, cache, tube, hose)

| Prop | From a source | Estimates |
|---|---|---|
| **Drawer** `LanderDrawer` | the photos: front 427 x 245 mm, 0.39 m travel, ball-bearing side slides, dark bar pull between two red brackets, orange nest; the cache stands lengthwise in it | friction 3 N, hold-in detent 15 N over 10 mm, 3 mm gap round the cache ("tight-fitting"), nest shape |
| **Panel** `LatchedPanel` | the 2022 photo: 385 x 287 mm door hinged on the left, a silver lever latch (flat bar ~11 cm) over its right edge | that the bar swings out to unlatch (past 60 deg), 0.25 N m, hinge 0.08 N m |
| **Cache** `CacheContainer` | rules: handle >= 10 cm long, <= 5 cm across (ours 120 x 25 mm); < 5 kg. Photos 2022: a black sheet-metal box marked URC, ~230 x 130 x 160 mm, handle along the lid | lid hinge, quarter-turn wing lock, foam insert (PLACEHOLDER); 1.26 kg empty. 2022's had no tube to hold: 2027's may differ |
| **Tube** `SampleTube` | "test tube sized": a 16 x 100 mm culture tube (a standard size) | 19 mm cap, 4 cm of soil, 24 g |
| **Hose** `FuelHose` | the rules' link is the **DEWALT DXWP69646** kit: 1-1/2 in x 25 ft, white woven polyester over PVC, lay-flat, 4.2 lb with fittings; flat width 63-66 mm (other 1-1/2 in lay-flats) | 4 mm thick empty, 0.165 kg/m (kit less fittings), bending limits |
| **Coupler** `CamLock` | the kit's photo: black polypropylene **type C** with steel arms and pull rings (+ type E and F adapters); 109 mm long, 86 across the lugs (camlockfittings.com.au table), 0.23 kg (Eriks), bore 2-1/8 in, plug 53.4 mm; gasket 41.3 x 55.5 x 6.35 mm (Dixon), halved = 3.2 | 36 mm to the gasket, 3 mm chamfers, friction 0.35 |
| **Tank** | nothing | 55 gal drum |

The Lowe's and Amazon pages refuse automated reads.

**How they work** (`Scripts/Props/Servicing/`, built in code at run time; helpers `PropPart`, `PropHinge`):
- **Nothing snaps together.** The tube in its hole, the cache in its nest and the coupler on its plug are held by contact and friction
  alone. The coupler is a ring of 16 staves round a real bore; the plug is a solid cylinder; contact offset 1 mm on both.
- **Friction is the joint's drive** (no spring, stiff damper, force capped at the friction), so PhysX solves it with the contacts and
  parts sleep by themselves. Friction added as a force each step can't see a gripper's push, and creeps.
- **Latches** (`CamLatch`): closed with the door / lid shut it holds; closed while open, its hook sticks out and it won't shut. An
  unlocked cache lifted by its handle just opens its lid. The panel's lever pulled out unlatches it, and the same pull opens the door.
- **Switch covers** (`ToggleSwitch.guard`): shut, the lever can't leave "off"; an over-centre click keeps them up or shut; pushed shut on a
  switch that is on, they switch it off. LMB flips a cover over, Shift+LMB opens it.
- **Lead-ins are one convex piece with their block.** As separate pieces, whatever slid down caught on the seam under the bevel (the
  cache stopped dead 59 mm up at exactly the clearance).
- **Hose:** 63 flat links (63 mm wide, 8 mm thick for contact) that fold freely across their width, 16 deg per link edgewise. Asleep when
  still. The skin is laid over the soil you see (`SoilWorld.SurfaceHeight`), since soil relief hid a 4 mm hose on the collider.
- **By hand:** LMB pushes the drawer, door or lid, Shift+LMB pulls, the wheel turns the latch and the lock. The tube, the cache and the
  hose can't be carried by the astronaut yet.
- **Ground truth:** the drawer, panel, fuel_inlet and cache are in `/sim/lander/joint_states` (m or rad) and `/sim/lander/events` ("drawer closed with cache",
  "cache locked with tube", "fuel_inlet connected", "panel open"), plus `/sim/lander/tube_pose`, `cache_pose`, `coupler_pose`.

## The gripper test (`--servicing-test <dir>`)

`<player> -batchmode [-nographics] --world Warehouse --rosbridge-url ws://192.0.2.1:9 --servicing-test <dir>` (also `--world UrcAutonomySite
--task servicing`; ~2.5 min each). `Tools/GripRig.cs` is a stand-in for the arm: two pads with the arm's friction (1.0 / 0.9), flex (15 N/mm)
and stall squeeze (37 N a finger) on a springy wrist (20 N/mm, at most 100 N / 18 N m). **No force, joint or pose is ever put on a prop**:
the pads close on it and move, and friction carries the load.
- **Controls:** the same pads with zero friction, squeezing 37 N, must *not* open the drawer or lift the cache. They don't (0.0 mm).
- **Every grip is measured:** the gap between the pads must be the part's real thickness within 1 mm (else the pads are in it, or missed).
- **Results 2026-12-12 on the rebuilt lander, PASS in both worlds** (peak load at the wrist, what an arm has to give; Warehouse numbers):

  | Job | Force, torque | |
  |---|---|---|
  | Drawer open / shut | 20 N / 13 N | 29 / 22 N on the site; bar slips 0.0 mm |
  | Tube out of the rack, into the cache | 5 N | 3 mm off the hole |
  | Lid shut by its handle | 4 N | |
  | Lock wing a quarter turn | 13 N, 7 N m | torque mostly from the wrist not turning exactly about the wing |
  | Cache into the nest | 37-46 N | set down 5.7 mm off; it weighs 12 N |
  | Cache at the rules' limit (4.9 kg) | 56 N | held 1 s, slip 0.0 mm |
  | Panel latch lever / door | 13 N, 2.2 N m / 12 N | latched, the door holds |
  | Hose pushed on / pulled off | 52 N, 5 N m at 1.5 mm off / 5 N (20 N on the site, dragging the hose) | stays on when let go |
  | Valve lever | 19 N, 4.2 N m | |
  | Selector, L-handle | 12 N | |
  | Button / switch cover up / toggle / cover pushed shut on it | 8 / 25 / 11-22 (2 until the lever passed on its spring) / 7 N | the cover must be followed round its arc: rubber fingers pushing straight up wedge on its lip (100 N) |
- **How far off the coupler still goes on** (`--servicing-only sweep`, this wrist, giving up at 70 N; eight directions each, two worlds):

  | Off the axis | Goes on | Up to |
  |---|---|---|
  | 1 mm | 16 of 16 | 35 N |
  | 1.5 mm | 16 of 16 | 52 N |
  | 2 mm | 16 of 16 | 61 N (it jammed once in the test itself) |
  | 2.5 mm | 10 of 16 | jams |

  Tilt: 2 deg goes on (43 N), 4 deg jams (an earlier run had 6 deg go on: don't count on it). A softer wrist would take more: lateral
  stiffness is what wedges it. (The sweep's last rows, offset + tilt, are void: the grip is lost after the 4 deg jam.)
- `--servicing-only drawer,cache,panel,hose,lift,controls,photo`, `--servicing-trace [steps]` (insertions step by step).

### With the arm itself (`--servicing-rig arm`, 2026-12-12)

`Tools/ArmRig.cs`: the real Arm.prefab (its steppers, play, flex, fingers; `arm.md`) on a stiff carriage that stands in for the rover, driven by the same joint
velocity commands as on the rover. Motors 5x as strong by default (`--arm-strength`), so that what is tested is the gripper on the prop, not the arm's power.
**PASS in both worlds, and in the Warehouse also at `--arm-strength 1`.** Not covered: the rover's own softness, and whether it can park where the carriage is.

| Job | Stand-in, N | Arm, N | |
|---|---|---|---|
| Drawer open / shut | 20 / 13 | 17 / 47 | shut with the cache in it; bar slips 0-2 mm (up to 5 seen) |
| Tube out of the rack | 5 | 13 | |
| Lock wing a quarter turn | 13 | 45-57, 6 N m | |
| Cache into the nest / 4.9 kg lifted | 37-46 / 56 | 12 / 51-54 | slips 0.4 mm |
| Panel lever | 13 | 19-21 | |
| Hose on / off | 46-56 / 5-20 | 8-51 / 19-28 | the arm gives way, so it is mostly easier |
| Valve | 19 | 8-11, 2.6 N m | |
| Selector, L-handle | 12 | 38 | |
| Button / toggle | 8 / 11-22 | 11 / 12 | |
| Switch cover up / down on the switch | 25 / 7 | 78-82 / 46-80 | pinched by its sides |

(Peaks at the wrist. The arm's come from its joint torques and include pushing against the stop at the end.)

**What the real gripper's shape changes** (useful for practising):
- **Hold the coupler 1-5 mm high.** Pushed straight with no corrections (27 tries, `--servicing-only sweep --sweep-try mm,round,deg`, one player each) it goes on 5 of 5 when held high (12-27 N) and
  **jams when dead centred, low, to a side or tilted 2 deg** (over 70 N). 1.5 mm off diagonally is on the edge: went on in 16 of 17 runs. The test backs off and aims higher if it jams.
- **Reach over a handle** until it sits behind the gripping strip's 1 mm step: 15 mm deeper than the tips. Else 4.9 kg twists out.
- **Pinch a switch cover by its sides.** The closed tips are 55 mm wide with rounded corners and push it shut instead of up.
- The open lid's handle can't be gripped from behind with the arm on a deck: push the lid over with closed fingers. Swing them round the hinge (22-30 N); straight along, the lid's edge
  jams in the fingers' step, and 100 N on its back edge tips the box on soft ground.
- **Work along the box's own axes,** it stands 2-5 deg off upright on soil: gripped crooked the cache squares up in the pads on the way and misses the nest.
- With the drawer open the forearm hits it when turning the L-handle: do the L-handle first. From straight above the coupler the wrist touches the keyboard (our layout guess): lean the hand ~35 deg back.

### How sure are we of each prop?

| Prop | Sure (from the rules, a link, a standard, or size x material) | Fair (one photo, one catalogue) | Guess |
|---|---|---|---|
| **Cache** | handle size, < 5 kg | outside 230 x 130 x 160, so ~1.3 kg empty | lid, its lock, the foam |
| **Tube** | 16 x 100 mm, so ~24 g with soil | | cap, rack |
| **Coupler, plug** | all mating sizes (type C, 1-1/2 in), 0.23 kg | halved gasket | friction 0.35, so **the push-on force: could be off by half either way** |
| **Hose** | 25 ft, 63 mm flat, 1.24 kg | | bending stiffness, so how hard it pulls on the coupler |
| **Drawer** | | 427 x 245 mm, 0.39 m travel; 6 kg of sheet metal less the nest | slide friction 3 N, hold-in 15 N (no source found), the nest and its 3 mm gap |
| **Panel** | | 385 x 287 mm, so ~1 kg of 3 mm aluminium | how the latch moves and how stiff it is |
| **Buttons** | | 22 mm industrial: 3.5-3.8 N, acts at 1.5-2.6 of 4.3 mm (Schneider XB4); ours 4.1 N at 2.5 of 4 | |
| **Toggles** | | 6 N at the tip (one catalogue part: 700 +- 250 gf; was 1.6 N) | covers |
| **Valve** | that it is a quarter turn | 1.5 N m, 2.5 to break loose; catalogues say 2.8 (Valogin) to 6 (GEMU B52, with margin) for DN15 | its size |
| **Lock, key** | pins and sizes (`props.md`) | | turning torque |
| **Selector, knob, L-handle** | | size, place | torques |
| **Where things are** | 0-1.5 m up | drawer, door, buttons (photos) | keyboard, locks, valve, inlet |

In short: **sizes and weights are good to ~10 %, the hardware from the rules' links better; friction and spring forces are the weak part.** A luggage scale on any 1-1/2 in type C coupler with a halved gasket
would settle the most important one.
- **What it found in older props** (fixed): see `props.md`, "Sleeping parts"; the valve and knobs let pads sink through them
  (`maxDepenetrationVelocity` 0.1 m/s), and their friction crept.

## How it is built and checked

- **Builder:** `Editor/UrcSiteBuilderServicing.cs` (partial `UrcSiteBuilder`). It is part of the full site build and of the in-place
  task update: `-executeMethod SimFlake.EditorTools.UrcSiteBuilder.UpdateTasksFromCommandLine [-screenshots dir]`. That command
  rebuilds all three tasks, writes `astrobiology.csv` and `servicing.csv`, and the screenshots include `svc_*.jpg` (map, start,
  station, lander front / low, inlet + tank, lander to C2).
  - The log has the lander snap, the hose length and the lane check.
  - It warns if the lane is over 100 m or 8°, or if the lander is out of radio view.
- **Task switching:** `TaskSite`, third entry (`id = "servicing"`, no origin: same frame). `TaskSite.Catalog` label SERVICING.
  Multiplayer protocol v8: a v7 client wouldn't know the task.
- **Measured 2026-12-07** (player, `--world UrcAutonomySite --task servicing`):
  - `--play-shots --play-shots-drive 1.0`: `[TaskSite] task servicing: scene shifted by (0.0, 0.0, 0.0), rover start 38.4232295,
    -110.7839533, 1375.5 m`. The rover starts at (-8, -10) heading 179° and makes 0.95 m/s for 1.0 commanded toward the lander.
  - `--rover chassis2026 --rover-config arm --servicing-photo-shots <dir>`: stages the photo at the course lander. It warns "no
    hammer in the scene": the hammer is autonomy-only, so the photo has none.

## Not done (wanted)

- **The arm on the rover at the lander:** the arm does every job from a stiff carriage; parked on the rover (soft suspension, its reach) it isn't tested.
- **The astronaut carrying** the tube, the cache and the hose (E); sounds for the drawer, latches and coupler.
- **The hose on soft ground:** it lies on PhysX terrain, doesn't sink in or leave a print (the cache and tube do, 2026-12-14). Dragged, each link is a synced body in multiplayer.
- **Cam arms** are shown hanging loose and don't collide.
- **Questions for the team** (who has been to URC?): does the door's latch swing out, slide or turn; is the cache still the black box, and what are its lid and
  lock; where do the keyboard, locks, valve and hose inlet go; does the hose end carry the type C coupler, and are its arms on; is the whole
  25 ft used; what the tank is; where the tube and cache start. One tape-measured length of the lander would fix the scale.
- **Looks:** the buttons don't light up; the door's and drawer's edges are hard to see in flat light.
- **Scoring helper:** which tasks are done, time on course (30 min), the 10-minute switch from Autonomy.
- **Staged lander by the autonomy C2:** it was there for pictures before this task existed. It could go now that the course has a
  lander, but `--servicing-photo` without `--task servicing` still uses it, so it stays for now.
