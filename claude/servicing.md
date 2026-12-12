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
- **Not given anywhere:** the lander's look or size, where the tube and the cache start, the drawer, panel, latch, tank and hose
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

- **Mock lander:** `LanderBuilder`, the same PLACEHOLDER as in the Warehouse and by the autonomy C2, on a steel plinth, its front
  toward the start. These work: the K552 keyboard + e-paper display (`/sim/keyboard/*`), both tubular locks and the key, the ¼-turn
  valve, buttons, switches and knobs (`/sim/lander/*`). See `props.md`.
- **Working props** (2026-12-12; they replaced the static stand-ins). What each is, where its numbers come from and how it works:
  "The props" below.
  - On every lander (`LanderBuilder`, so also in the Warehouse and by the autonomy C2): the **drawer** (E4) under the keyboard, the
    **latched hinged panel** (E5) lower right, the **fuel inlet** (E9) on the left side, 0.55 m up, its plug 0.16 m out.
  - On the course and in the Warehouse (`ServicingBuilder`): the **fuel tank** (a 55 gal drum, PLACEHOLDER) 2.6 m left of the lander with
    the 25 ft **hose** laid out toward the rover's side and back, its coupler ~1.4 m from the inlet; the **sample tube** in a rack and the
    open **cache** 3.2 m ahead of the rover start. The rover would case the sample there and carry the cache 81 m to the drawer. Our
    reading of "transport it to the lander".

## The props (drawer, panel, cache, tube, hose)

**The real lander** (found 2026-12-12): a photo from URC 2025 in Utah State's news story
(<https://engineering.usu.edu/news/main-feed/2025/usu-mars-rover-team-places-among-top-teams-in-international-rover-challenge>, picture
`mars-rover-2-web.jpg`) shows it: a white **hexagonal** sheet-metal body (marked PROTOCASE) with blue corner strips, a pyramid top and
three blue legs. Scaled from the rover's wheels (~15 %): sides ~0.45 m, body from ~0.5 to ~1.3 m, 1.7 m to the tip. On it: the
**open drawer** (below), black **L-handles on round red bases** on a front panel, an orange lamp, a red tray, a round orange
button. Ours is still the flat placeholder frame; rebuilding it to the photo is in "Not done". It is the 2025 lander: 2027's may differ.

| Prop | From a source | Estimates |
|---|---|---|
| **Drawer** `LanderDrawer` | the photo: ~0.36 x 0.20 m, ~0.35 m travel, ball-bearing side slides, dark bar pull between two red brackets, orange nest | friction 3 N, hold-in detent 15 N over 10 mm, 3 mm gap round the cache ("tight-fitting"), nest shape |
| **Panel** `LatchedPanel` | the photo: L-handle quarter-turn latch (which panel it opens isn't certain) | 0.30 m door, latch 0.25 N m, hinge 0.08 N m |
| **Cache** `CacheContainer` | rules: handle >= 10 cm long, <= 5 cm across (ours 120 x 25 mm); < 5 kg | everything else (PLACEHOLDER): 140 x 100 x 115 mm box, 0.72 kg, foam insert, lid, quarter-turn wing lock |
| **Tube** `SampleTube` | "test tube sized": a 16 x 100 mm culture tube (a standard size) | 19 mm cap, 4 cm of soil, 24 g |
| **Hose** `FuelHose` | the rules' link is the **DEWALT DXWP69646** kit: 1-1/2 in x 25 ft, white woven polyester over PVC, lay-flat, 4.2 lb with fittings; flat width 63-66 mm (other 1-1/2 in lay-flats) | 4 mm thick empty, 0.165 kg/m (kit less fittings), bending limits |
| **Coupler** `CamLock` | the kit's photo: black polypropylene **type C** with steel arms and pull rings (+ type E and F adapters); 109 mm long, 86 across the lugs (camlockfittings.com.au table), 0.23 kg (Eriks), bore 2-1/8 in, plug 53.4 mm; gasket 41.3 x 55.5 x 6.35 mm (Dixon), halved = 3.2 | 36 mm to the gasket, 3 mm chamfers, friction 0.35 |
| **Tank** | nothing | 55 gal drum |

The photo and the Lowe's, Amazon, Waterloo (a public wiki page "URC Lander Research") and Utah State thesis ("Training Lander for Rover Arm
Testing") pages: the last four refuse automated reads. **Someone should open the Waterloo page and the thesis in a browser**: they may
have real sizes.

**How they work** (`Scripts/Props/Servicing/`, built in code at run time; helpers `PropPart`, `PropHinge`):
- **Nothing snaps together.** The tube in its hole, the cache in its nest and the coupler on its plug are held by contact and friction
  alone. The coupler is a ring of 16 staves round a real bore; the plug is a solid cylinder; contact offset 1 mm on both.
- **Friction is the joint's drive** (no spring, stiff damper, force capped at the friction), so PhysX solves it with the contacts and
  parts sleep by themselves. Friction added as a force each step can't see a gripper's push, and creeps.
- **Latches** (`CamLatch`): turned with the door / lid shut it holds; turned while open, the cam sticks out and it won't shut. An
  unlocked cache lifted by its handle just opens its lid.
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
- **Results 2026-12-12, PASS in both worlds** (peak load at the wrist, what an arm has to give; Warehouse numbers):

  | Job | Force, torque | |
  |---|---|---|
  | Drawer open / shut | 20 N / 12 N | bar slips 0.0 mm |
  | Tube out of the rack, into the cache | 4 N | 3 mm off the hole |
  | Lid shut by its handle | 4 N | |
  | Lock wing a quarter turn | 12 N, 5 N m | torque mostly from the wrist not turning exactly about the wing |
  | Cache into the nest | 60-75 N | set down 5.7 mm off |
  | Cache at the rules' limit (4.9 kg) | 55 N | held 1 s, slip 0.1 mm |
  | Panel latch / door | 4 N, 0.5 N m / 7 N | latched, it holds 35 N |
  | Hose pushed on / pulled off | 50-65 N, 5 N m at 2 mm off; 6.5 N straight / 5 N (25 N on the site, dragging the hose) | stays on when let go, droops 1-3 deg |
  | Valve lever | 15 N, 4.3 N m | |
  | Selector, button, toggle | 13 N / 9 N / 2 N | |
- **How far off the coupler still goes on** (`--servicing-only sweep`, this wrist, giving up at 70 N): up to **2 mm** off the axis or **6 deg**
  tilted, not both (2 mm + 2 deg jams, 3 mm jams). A softer wrist would take more: lateral stiffness is what wedges it.
- `--servicing-only drawer,cache,panel,hose,lift,controls`, `--servicing-trace` (insertions step by step).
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

- **The lander's real shape** (white hexagon on blue legs, the photo above) instead of the flat frame, and the controls on its faces.
- **The real arm model on these props** (`arm_test`): the test uses a stand-in gripper, so reach and wrist angles aren't covered.
- **The astronaut carrying** the tube, the cache and the hose (E); sounds for the drawer, latches and coupler.
- **The hose on soft ground:** it lies on PhysX terrain, doesn't sink in or leave a print. Dragged, each link is a synced body in multiplayer.
- **Cam arms** are shown hanging loose and don't collide.
- **Questions for the team** (as in `props.md`): photos of past landers (who has been to URC?); which latch; the cache's shape; does the hose end carry the
  type C coupler, and are its arms on; is the whole 25 ft used; what the tank is; where the tube and cache start (by the C2? on the course? on the rover?).
- **Scoring helper:** which tasks are done, time on course (30 min), the 10-minute switch from Autonomy.
- **Staged lander by the autonomy C2:** it was there for pictures before this task existed. It could go now that the course has a
  lander, but `--servicing-photo` without `--task servicing` still uses it, so it stays for now.
