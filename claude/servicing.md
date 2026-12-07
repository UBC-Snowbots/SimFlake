# Equipment Servicing task (URC 2027 rules 1.d)

The SERVICING task on the URC site (`TaskWorlds/UrcAutonomySite`, picked on the title's TASK row, in Esc > ROVER AND WORLD, or with
`--task servicing`). This note covers what URC asks for, where the sim puts the course, what works and what is a static stand-in.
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
- **Static stand-ins** (`UrcSiteBuilderServicing.cs`). They have colliders but nothing moves; sizes are guesses unless a rule
  gives them:
  - **Drawer (E4):** on the lander's front under the keyboard, 0.40 x 0.18 m front, 0.40 m deep, a 160 mm bar pull; closed.
    Sized for the cache lying on its side.
  - **Latched hinged panel (E5):** front right, under the control plate: a 0.30 x 0.30 m door over a compartment, piano hinge on
    the left, a draw latch on the right; latched.
  - **Fuel inlet (E9):** a plate on the lander's left side with a 1.5" pipe stub and a 1.5" male cam-lock adapter (49 mm lip,
    groove), 0.55 m up, pointing out.
  - **Fuel tank + hose (E9):**
    - the tank is a 55 gal steel drum (584 x 880 mm, red), 2.6 m left of the lander;
    - 1.9 m of 50 mm hose runs from a bottom outlet, lying on the ground in a curve toward the lander's front;
    - a type C cam-lock coupler (arms open) is on the free end, 1.0 m from the inlet.
  - **Sample tube + cache (E2, E3):** on the ground 3.2 m ahead of the rover start, 1.3 m to its left:
    - a 16 x 150 mm capped test tube with soil in the bottom, standing in a wooden rack;
    - beside it, the cache container: a 110 x 180 mm aluminium can, lid hinged open 110°, a quarter-turn wing lock on the front, and
      a 120 x 25 mm handle on the lid (the rules' handle limits).

    The rover would case the sample here and carry the cache 81 m to the drawer. Our reading of "transport it to the lander".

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

- **Working props** for the stand-ins, one at a time, like the locks:
  - the drawer on a slide (and its tight-fit slot);
  - the panel on a hinge with a working latch;
  - the cache (lid hinge, turning lock, handle, mass) and the tube as free bodies;
  - the push-on cam-lock (the half gasket makes it push-on: a snap-fit force to estimate);
  - a hose that bends (a chain of bodies or a rope solver).
  - Then `/sim/lander/*` entries for them. Rules-first, not gated on the arm (`props.md`).
- **Questions for the team** (as in `props.md`): photos of past landers; where the drawer, panel and inlet sit; the tank and hose (DEWALT
  link in the PDF, blocked to fetches); where the tube and cache start (by the C2? on the course? on the rover?).
- **Scoring helper:** which tasks are done, time on course (30 min), the 10-minute switch from Autonomy.
- **Staged lander by the autonomy C2:** it was there for pictures before this task existed. It could go now that the course has a
  lander, but `--servicing-photo` without `--task servicing` still uses it, so it stays for now.
