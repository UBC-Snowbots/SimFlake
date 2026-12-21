# Plan: the arm moves sand and soil

Written 2026-12-13. **Status: phases 0-5 done (2026-12-20) except phase 5's speed budget, which needs a decision (below).** Tick the phases off here as they are done; when all are, fold what is still
useful into `arm.md` / `soil.md` and delete this file.

**Goal:** when the gripper goes into the ground to pick something up, the sand moves: prints, furrows, heaps pushed ahead of the
fingers, a dent where the object lay. The sand pushes back on the fingers, and the object lies in it and not on an invisible floor.

**How to use this plan.** The hard choices are made and were tried out (below), so don't reopen them unless a check fails. Do one
phase per session, in order; each ends with something that works, its checks, a commit and a rebuilt personal player. Phases 1 and 3 are the
tricky ones (worth a higher effort level), 2, 4 and 5 are mostly wiring. If a "done when" number is missed, find out why before going on.

**Test rover (user, 2026-12-13): chassis_2026 with the stepper arm** (`--rover chassis2026 --rover-config arm`). The arm rig on its carriage (`--servicing-rig arm`, the
same Arm.prefab) is for clean numbers; each phase from 2 on must also be shown working with the arm on that rover.

Read first: `soil.md` ("Working on the soil model"), `arm.md` (gripper, "In soft ground", breakage), the class comments of
`SoilField.cs`, `ArmInSoil.cs`, `ArmBreakage.cs`, and `StoneField.UpdateGround` (a small heightfield of the visible surface that only some bodies touch).

## Where things stand

- `SoilField` is a height grid (1 cm cells at High) with deformation, carried pressure and a "disturbed" mark. Wheels, boots and stones already
  change it through `Fetch` / `Store`; drawing and multiplayer follow from `TileChanged` by themselves.
- The gripper goes into the soil, moves it and is held by it (`SoilPush`, phase 3). The hidden hard box is only for rock and a safety net.
- Props lie on the plain terrain collider, not on the ground you see. The relief drawn on top differs from it by up to several cm, so an object can
  look buried or floating. Nothing sinks in or leaves a dent.

## Decisions (settled)

| Question | Choice | Why |
|---|---|---|
| How is soil stored? | The existing height grid, no new one | Wheels, drawing and multiplayer already use it. Limit: no tunnels or overhangs; soil over a slanted finger is pushed aside |
| Real particles? | Only a few loose grains for looks (phase 5) | Digging simulators pair a height field with particles in the same way ([Holz 2009](https://diglib.eg.org/items/af385bbf-0595-45cb-b286-44a7dd72903a), [Servin 2021](https://link.springer.com/doi/10.1186/s40323-021-00196-3)); a full particle bed is too slow for a laptop |
| How does a finger know which cells it is in? | A lattice of points (3.5 mm at High) near each part's surface, made once at start | No raycasts per step, works for thin fingers at any angle, runs without PhysX |
| How does soil push back? | A joint with a force cap per axis, its anchor dragged along when the cap is reached | The finger weighs 76 g: explicit forces are unstable on it at 5 ms. Tried in Unity: steady, see below |
| What do objects lie on? | Each gets a small hidden heightfield of the visible, deformed ground | Tried: 33 x 33 samples cost 0.05 ms to update, the body rests, follows and sleeps |
| Wheel model | Not touched | Its benches stay valid |

### What was tried (2026-12-13)

**Moving soil:** `python3 tools/soil/arm_soil_proto.py [--pics <dir>]`, the reference to port from. One closed finger (14.5 x 55 mm) dragged 20 cm:

| Case | Push to get there, N | Drag, N | Biggest jump per step, N | Heap ahead, mm | Dent left, mm |
|---|---|---|---|---|---|
| Sand, 5 cm deep, 1 cm cells (High) | 46 | 68 | 1.1 | 38 | 28 |
| 5 mm cells (Ultra) | 46 | 74 | 1.5 | 41 | 28 |
| 1.5 cm cells (Medium) | 46 | 64 | 1.6 | 35 | 29 |
| 2.5 cm cells (Low) | 35 | 44 | 1.5 | 20 | 24 |
| 0.3 m/s instead of 0.05 | 46 | 70 | 1.0 | 40 | 29 |
| 2 cm deep | 16 | 23 | 0.7 | 29 | 18 |
| Leaning 25 deg | 67 | 80 | 1.4 | 44 | 31 |
| Bentonite, 2.5 cm deep | 43 | 43 | 0.9 | 35 | 23 |
| Hardpack, 8 mm deep | 222 | 15 | 0.6 | 19 | 6 |
| Sand, both fingers closed | 87 | 75 | 1.3 | 42 | - |

(Table redone in phase 1, after corrections to the rules, marked * below.) Volume is kept to 0.001 cm³ in all of them. Closing on a 17 mm bar and lifting it leaves a dent 17 mm deep
with a 10 mm rim.

**Pushing back:** a throwaway Unity project (a 76 g finger on springs as soft as the arm) with the joint below. In sand at 200 Hz it went 51.7 mm deep at
50 N. The soil force worked out from the joint matched the arm's side of the balance within 1 % (down) and 3 % (sideways). Held for 1 s it didn't
move (0.01 mm). It also took hits at 0.5 m/s and hardpack (7.6 mm at 214 N). At 100 Hz on hardpack the velocity PhysX reports was rough (75-126 mm/s
while held); whether the finger really moved wasn't checked.

## The rules for moving soil (per step, per tool)

A *tool* is a group of rigid parts: a finger with its pad, the hand, an object on the ground. All tools near each other are stepped together on one patch.

1. **Coverage.** Drop the tool's points into the cells, each cell split 2 x 2 (3 x 3 at Medium, 4 x 4 at Low): coverage `c` = share of sub-cells hit, `y` = mean of
   their lowest points. Coverage is what makes it smooth: with whole cells a finger moved 5 cm³ at once every centimetre.
2. **Cut.** `H` = mean level of the two rings of free cells round the tool. A cell may hold at most `cap = c y + (1 - c) L`, `L` = the highest free cell next to it*
   (none: `y`, a gap between tools smaller than a cell holds nothing); what is above is cut out. Never cut rock cells (`SoilField.IsRock`). With `H` for `L` the same sand fell in and was dug out again every step.
3. **Compact.** Only soil pressed *down* to a depth it has never had before loses volume (`GroundSpec.compaction` x the downward share of the motion). Needs a new
   per-cell **`floor`**: the lowest level reached so far. Without it, sand pushed back and forth slowly vanishes.
4. **Hand on.** The rest goes to the free ring cells, weighted by `(max(0, cos)² + 0.02) / distance²`, where cos is against the tool's motion (outward from its middle when it goes straight down).
5. **Slump.** Slopes over the angle of repose flow (40 % of what is too steep per pass*), up to 12 passes, stopping once the largest move is < 0.3 mm. Soil may flow into a tool's cell only up to its `cap`, so
   walls lean on the finger and the hole fills when it leaves. Two angles: soil above `floor` is loose **spoil** (new `GroundSpec.spoilAngle`: sand 33, the rest 37-38), soil below it is intact
   (`reposeAngle`). With one angle, bentonite (62 deg) piled up 12 cm high in front of a finger.
   Ground that always was steeper than that stays, or one touch would set a whole hillside going.
6. Slumping goes on where soil still moves after the tools have left, then stops by itself.

## The forces

`z` = level round the tool minus the cell's underside. `b` = the footprint's smaller side.

- **Down (bearing):** footprint area x the mean over its cells of `p = (kc/b + kphi) (z + crust and loose layer as depth)ⁿ`.
  - Area from the points' true extents*: covered sub-cells overstate a thin finger by up to 40 %.
  - `z` from the level the soil had before this tool raised a rim round itself* (the rim made sand 20 % too stiff); that memory fades over 3 cm of sideways motion.
  - The crust counts (as the depth that presses as hard, like under the wheels) only while the soil is unbroken. Soil above `floor` is spoil: loose sand's numbers.
- **Sideways (drag):** `w (½ γ z² Kp + 2 c z √Kp) (1 + min(z/w, 2))`, `w` = width across the motion, `z` from the level *ahead* (ring cells weighted by cos²), low-passed over 40 ms (raw, it jumps by 28 N
  from cell to cell). Spoil has loose sand's cohesion at most. A tool in another one's shadow (closed fingers) only counts the part of its front that is free. Plus `tan(⅔ φ)` x the down force. The last bracket (a narrow blade moves a wedge wider than itself, up to 3x, as for piles) is from memory of the
  textbooks, not looked up: ESTIMATE.
- **Up (pulling out):** small: 0.5 N + side area x 0.2 cohesion + side friction.
- **Acts at** the footprint's middle, `z/3` above the lowest point.

One `ConfigurableJoint` per tool, on a kinematic anchor body, with `connectedArticulationBody` = the finger (all motions free). Each `FixedUpdate`:

```csharp
// e = how far the soil is strained (m): anchor - point. p = the point in the world now, pPrev = where that same point of the finger was last step
e -= p - pPrev;
Vector3 F = ke * e;                                            // ke 5e4 N/m, ce = 0.6 sqrt(ke * 0.5 kg)
float capY = F.y > 0 ? bearing : pullOut;                      // which way the soil pushes decides the cap: no guessing from velocities
F.y = Mathf.Clamp(F.y, -capY, capY);
var l = Vector2.ClampMagnitude(new Vector2(F.x, F.z), drag);   // one limit for both sideways directions
e = new Vector3(l.x, F.y, l.y) / ke;                           // over the cap the soil yields: the anchor comes along
anchorBody.transform.position = p + e;                         // teleport, not MovePosition
joint.yDrive = Drive(capY); joint.xDrive = joint.zDrive = Drive(drag);   // positionSpring ke, positionDamper ce, maximumForce = cap
```

- Tried with a fixed point on the finger. Moving the point as the contact shifts is new: keep `e` and recompute `p` (as above), don't keep the anchor, or the force jumps.
- **`joint.currentForce` is always 0 for drives** (measured). Work the force out: `clamp(ke e - ce v, caps)` after the step, with `v` from **position differences** (PhysX reported up to 27 mm/s for a finger that stood still).
- **`ArmBreakage` must be told**, or it misses the load: add `ArmLinkContacts.AddForce(point, force)` and call it for the finger's link after the step, before `ArmBreakage` runs (order 50).

## Phases

Build and run (editor closed; check the log for `error CS`):
```bash
U=~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity; P=~/.local/share/simflake/rover_sim.x86_64
$U -batchmode -nographics -projectPath rover_sim -executeMethod SimFlake.EditorTools.SimFlakeTools.BuildLinux -out $P -logFile build.log
$P -batchmode --world UrcAutonomySite --task servicing --rosbridge-url ws://192.0.2.1:9 --servicing-test <dir> --servicing-rig arm --servicing-only soil -logFile player.log
tools/arm_test.sh        # arm alone, no soil: must stay as it is
```

### [x] 0. Before starting (done 2026-12-13)
- **Baselines** (later phases compare with these): `tools/arm_test.sh` 54/54. `--servicing-only soil`, tips under the surface you see: hardpack -0.3 mm, wash sand 47.8,
  bentonite 24.4, gravel 2.1, talus 9.2, sandstone -3.4; the wrist peaks at 100-125 N. The test stops moving at 60 N but overshoots to twice that on the hard box,
  so for phase 3's "60 N" figures read depth and force at the same moment, not the peak.
- At the test spots the surface you see lies 2-26 mm *below* the terrain's collider.
- **Fixed in `ArmInSoil`:**
  - soil quality Off: the arm fell through the ground (67 mm down, 8 N). It stands on the terrain now; the `soil` test checks it when run with `--soil-quality off`.
  - on a busy machine the first arm in a world stood on the terrain instead of going into the soil (5 of 6 runs with the CPU loaded, 0 of 6 now): its terrain was marked one physics step too late.
  - dropped contacts can report leftover impulses (up to 137 N), which `ArmBreakage` counted as load: `ArmInSoil.Drops` skips them.

### [x] 1. The soil-moving core, without the arm (done 2026-12-13)
- **`Soil/ToolSoil.cs`:** `SoilTool` (shape as points, `SetPose`, its `Soil` result) and `ToolSoil.Step(field, tools, dt)`. `SoilTool.FromColliders` makes the shape from a body's colliders.
  `SoilField.Tile.floor`, `GroundSpec.spoilAngle` as planned.
- **`Editor/ToolRig.cs`** (~20 s): `-executeMethod SimFlake.EditorTools.ToolRig.RunFromCommandLine -releaseCodeOptimization`, exit code 1 if something is off. **Run it after any change to `ToolSoil`**; rules changed there
  must be changed in `arm_soil_proto.py` too, and its table copied into `ToolRig.Cases`.
- **Results:** all 11 cases of the reference within a few %, volume within 0.001 cm³ (0.000 also 37 m up, 64 m out), no garbage, at rest after the tools leave. Wheel rigs byte for byte as before, chassis_2026 bench
  as before (sand identical, hardpack within its run-to-run scatter).
- **The stepper arm's closed fingers** (its own hulls, 2 x 16 x 55 mm at the pads):

  | Soil | 60 N pushes them in | 5 cm deep takes | Dragged there the way they close |
  |---|---|---|---|
  | Wash sand | 35 mm | 104 N | 67 N |
  | Bentonite | 21 mm | 172 N | 84 N |
  | Gravel | 6.5 mm | (1060 N) | (60 N) |
  | Hardpack | 2.2 mm | (2760 N) | |

- **Speed:** two fingers ~105 µs per soil step at High. **Step the soil every 2nd physics step** (dt 10 ms): same results, half the cost. With the arm's fingers that is ~35 µs per physics step going in and
  115-140 while dragging 5 cm deep (the heap reaches the fingers' rack then: the worst case). Ultra costs ~4x as much: not for this laptop.

### [x] 2. The gripper leaves its marks (done 2026-12-13; it still stands on the hard box)
- **`Soil/SoilTools.cs`** (on the `SoilWorld` object, order 40) steps `ToolSoil` every 2nd physics step for every `SoilTools.Part` (colliders rigid in one frame) that is `active`. Off without ruts or soil,
  and on multiplayer clients. `--no-soil-tools` = off, to compare. **Objects (phase 4) only have to add a `Part` here.**
- **`ArmInSoil`** makes four parts: each finger with its pad, the hand (`link_6`, `ee_base_link`, `link_tt`), the wrist (`link_5`). Only those have their terrain contacts dropped; the rest of the arm stands on the
  terrain. The hard box lies under the ground *as it was*, not as dug up, or the gripper would stand deeper each time the box moves.
- `SoilTool.FromColliders` now finds the shape by rays: 20 ms for all four parts (was ~70 ms a finger), made one per soil step so no frame hitches; again when the cell size changes.
- **Tests:** `--arm-soil <dir>` (`Tools/ArmSoilRun.cs`, `MountedRig.cs`: the arm mounted on the rover, its own motors; `testing.md`) and `--servicing-only soildrag` (arm rig on its carriage).
- **Results** (chassis_2026 + stepper arm, closed fingers pushed in, then dragged 20 cm, High):

  | Ground | Print | Furrow / heap at its end | Tips were |
  |---|---|---|---|
  | Wash sand, URC site | 22 mm | 20 / 23 mm | 33 mm deep |
  | Loose sand, soil yard | 24 mm | 21 / 24 mm | 33 mm |
  | Bentonite | 24 mm | 20 / 25 mm | 27 mm |
  | Hardpack | 4-5 mm | 2-4 / 9-12 mm (pressed on the hard layer) | 3-6 mm |
  | Gravel | 0.3-3 mm | - | 3 mm |

  No soil gained or lost (0.00 cm³ of up to 5200 moved). Cost: 0.12 ms per physics step while dragging in sand (wheels: 0.53, unchanged), ~5 µs while hovering near the ground, nothing further up.
  Low / Medium / High, FIX ARM and a broken-off finger work. `arm_test.sh` 54/54, all servicing jobs with the arm pass, `--servicing-only soil` depths as before.

### [x] 3. The soil pushes back (done 2026-12-14)
- **The bent arm** no longer falls apart when a part breaks (`Robot/ArticulationMemory.cs`, `gotchas.md`; test `bent`). On the way: rovers with a mounted arm ran at 6 / 1 solver iterations, now 30 / 20 (+0.22 ms per
  physics step). It matters here: at 6 / 1 the fingers shook sideways in the sand at ~45 Hz.
- **`Soil/SoilPush.cs`**, one per part in the soil, driven by `SoilTools` every physics step: the joint of "The forces", as planned, plus what the tries showed:
  - **No `swapBodies`.** Without it the drives act along the anchor's axes (world), also on a tilted, rolling finger; with it the force had the wrong sign.
  - Each axis has its own limit, so the anchor is turned to have x along the sideways force, z gets 0.3 of the limit. Else a diagonal drag gets up to 41 % too much.
  - **Limits change over distance, not time** (`Renew`, 3 mm; down at once). They come from the way the finger is moving right now, at rest that is rounding noise: they jumped between 10 and 45 N and the finger stuck and slipped.
  - What the soil held at the lowest point it still holds when the finger springs back (0.1 mm up and `ToolSoil` sees no contact any more); forgotten over 1 cm sideways.
  - More than 5 cm in one step is a teleport: let go, start anew.
- **`ToolSoil`:** where two soils meet under a tool each carries its share (by the one under its middle, the force jumped from sand's to hardpack's and back: 0 to 126 N). Uniform ground: as before, `ToolRig` passes.
- **`ArmInSoil`:** the hard box lies 0.30 m down where every part of the gripper is over soil, at the surface on rock and at the world's edge, and never over the gripper's lowest point. `--no-soil-push` (or ruts off) = as in phase 2.
- **Checks:** `Tools/SoilPushChecks.cs`, used by `--servicing-only soil,soildrag,soilgrip` (arm rig) and `--arm-soil` (rover); `testing.md`. `--soil-csv <file>` = every physics step as a table: start there when something looks odd.
- **Results:**

  | | Wash sand | Bentonite | Hardpack | Gravel |
  |---|---|---|---|---|
  | 60 N push the tips in, rig | 34 mm | 21 | 3.9 (under the ground round them) | 7.0 |
  | the same, the arm's own motors | 34 | 21 | 3.2 | 7.9 |
  | chassis_2026 | 36 | 23 | 4.4 (one finger first) | - |
  | held 2 s, the tips move | 0.12 mm | 0.16 | 0.09 | 0.05 |
  | pulled out, held back by | 5 N | 6 | 1 | 1 |

  Dragged 20 cm, 5 cm deep in wash sand: 59 N at the wrist, 69 pressed down (rig); 61 (chassis_2026). Out of the furrow: 9-10 N. Breakage sees the same load within 0.2 N. A finger broken off while the bent arm pushes into
  the soil: one part off, the hand moves 1 mm. The rover lifted 6 cm and dropped with the gripper in the soil: nothing breaks (518 N for a moment on hardpack).
- **For phase 4:** closing in wash sand, tips 21 mm deep, the fingers meet and squeeze as in the air (the soil holds them back by 5-7 N each; bentonite 13-17). With the tips 40 mm deep they stall 35-40 mm apart
  (30-40 N each): about three quarters of that (worked out) is the sand's cohesion of 1.04 kPa, a fit for wheels; real dry sand has next to none. If picking up needs it deeper, look there first.
- **Cost:** 0.18 ms per physics step while dragging in sand (0.11 without the push back; chassis_2026, High, idle machine), ~5 us hovering: a little over phase 5's budget of 0.15.
- **Known, left:** the soil's drag is about a fifth under phase 1's 67 N. The rover itself creeps 0.5-1 mm in 2 s with the arm in the air (wheels on soil, not new). F9 to soil quality Off with the gripper deep in the soil: the terrain's
  collider is back at once, round the gripper. Pushed against hardpack by position, the arm's motors stall and lose thousands of steps: right for steppers, but where the arm is isn't known afterwards.

### [x] 4. Objects lie in the soil (the pickup itself) (2026-12-14)
- **`Soil/SoilProp.cs`** on the hammer, cache, sample tube and lock key (each adds itself in `Start`; nothing happens in a world without soil). Near the ground the object stands on a hidden 33 x 33 `TerrainCollider` of its own
  that follows the soil grid (spacing `max(cell, 1.3 x length / 32)`), on layer 16 `PropGround`, which only layer 15 `SoilProp` touches; it ignores the terrain's collider. `--no-soil-props` = as before.
  - **How the ground gives way:** heights are the soil's, but never over the object's underside (its hulls as planes, plus points along their edges), and only lowered by what is really over it. Under load the ground goes down
    **at the contact points PhysX reports**, at most 0.1 mm per soil step under its own weight, 2 mm when pushed hard, until the soil (`ToolSoil`'s bearing) carries the load. It stays awake until then.
  - The object is also a tool in `SoilTools`: no sand inside it, it leaves a dent.
  - **A box** (the cache) is bedded in when it is put down: along the ground's plane, at its mean height, the bumps make room. Standing on the highest three it was 7 deg off and tipped when its lid was pushed.
  - What stands on the ground (a rack, a lander's foot) carries what stands on it: there the soil is left out.
  - Soil switched off (F9): it is lifted onto the terrain's collider, which is up to a few cm higher.
- **Found on the way, fixed:**
  - **The hammer's `ContinuousDynamic` collision made energy:** dropped from 1 m it gained up to 70 J and landed 2-6 m away (3.6 m on the old ground, hardpack). Now `ContinuousSpeculative`: it stays within 10 cm.
  - **The soil forgot what it held by trembling** (phase 3, `SoilPush`): it added up the solver's jitter as if it were travel, so pressed fingers crept 0.5 mm in 2 s and the force sagged. Now only net movement counts (`Travel`, 0.2 mm).
    Phase 3's tests never showed it because their soil steps always started in the same phase as the arm.
  - In the servicing test the arm pushed the cache's lid with 80-130 N, gripped the cache and let the tube down by the world's vertical. Now round the hinge (22-30 N) and along the cache's own axis.
- **Tests** (`testing.md`): `soilrest`, `soilpick` (arm rig), and the rover's own arm picks the hammer up in `--arm-soil`.

  | Hammer picked up by the shank | Wash / loose sand | Bentonite | Hardpack | Gravel | URC site |
  |---|---|---|---|---|---|
  | Arm rig: tips in / slip | 19 / 0.2 mm | 15 / 2.5 | 5 / 0.8 | - | (the same spots) |
  | chassis_2026: tips in / slip | 17 / 0.1 mm | 4 / 0.0 | 0-1 / 0.0 | -1 / 0.0 | 16 / 0.0 |

  At rest: hammer, tube and key 0-4 mm into the ground you see, asleep after 0.5-1.2 s, the hammer's 8.7 N carried. A dent of 13 mm where it was picked out of wash sand. `/sim/hammer/lifted` right, `--hammer-test` passes in both
  worlds, all servicing jobs (95 + 48 checks), lander, arm (77), multiplayer pass.
- **Cost:** 0.4-0.5 ms per physics step per object *while it moves on the ground*; next to nothing asleep or carried more than 3 cm clear of it.
- **Known, left:** the tube rattles in the cache's foam and keeps the cache awake (older: also with `--no-soil-props`). The hose still lies on the terrain's collider. Dragged over soil the hammer takes 0.1 more friction than it should
  (the edge of its own dent in front of it). Rolling resistance is an estimate.

### [x] 5. Finishing (2026-12-20; speed budget not met, see Speed)
- **Grains** (`Soil/SoilGrains.cs`, on the `SoilWorld` object, order 41, hooked at the end of `SoilTools.Move`): loose grains when a gripper part or an object comes out of the soil (10 % of a monolayer of its wetted
  skin, at most 40, falling off over ~1 s), when a dragged part's heap spills over (0.5 % of the soil it moves, ESTIMATE), or when something hits the soil faster than 0.3 m/s (up to 30).
  - Taken only from the loose layer round the part (h above `floor`; never undug ground or rock), one small patch per part that throws. Each flight is a parabola solved in closed form against `PeekHeight`
    under it, then again where it lands (2-4 reads, no PhysX); each soil step's landings go back in one patch as loose spoil. No soil there / part destroyed: straight back where it came from.
  - At most 300; one grain, or a 2 mm clump for sand; a lit octahedron mesh particle, colour = the terrain layer's texture (averaged once per ground on the GPU) darkened as dug-up soil. No particles without graphics, same volume transport.
  - Host only (clients get the tiles, no protocol change); off with `--no-soil-tools`, `--no-soil-grains` or the menu switch. The `[grains]` log line at the end: thrown / taken / put back / in the air / ms.
  - `--arm-soil` sand: ~4300 grains, 21.6 cm³ thrown and put back exactly (+0.00 cm³ of 4765 moved), 46-67 ms over the whole run; +0.014 to 0.039 ms per physics step while dragging (vs `--no-soil-grains`, loaded machine), idle 0.
  - Looks: all grains in the air share the colour of the ground last thrown from; the URC site's own colour map isn't used, only the layer textures.
- **Sound** (`SoilScrapeSound` in `Audio/ArmSound.cs`): `sound-model.md` 4.3. `SoilPush.ShearPower` / `PressPower` (W) = the force at its limit x how far the soil's point is carried along; the springing below the limit is silent.
- **Multiplayer:** a client sees the print, furrow and the hammer's dent within 0.05 mm of the host (the 0.1 mm step tiles travel in), props within 0.2 mm, and runs none of the soil's work. Soil tiles: 15-18 kB on joining,
  1.7-2.6 KB/s idle, 3.6-4.7 KB/s while dragging (`multiplayer.md`, `--arm-soil-net` / `--net-test-soil`).
- **Menu:** Esc > SOIL "ARM AND PROPS MOVE SOIL" (`SoilTools.ArmAndProps` = tools, push and props together, at run time); ADVANCED > SOIL "ARM AND PROPS IN THE SOIL": bearing and drag scale 0.25-4 (`ToolSoil.BearingScale` / `DragScale`,
  in `Hold`, so the gripper's push back and the props' sinking follow; wheels not). Switched with the gripper 41 mm into sand at 80 N the hand moves 0.1 mm going off, 0.8 coming back (gravel 0.2 / 1.3); `--arm-soil-toggle`.
  For that, `ArmInSoil`: when the soil lets go of the gripper, the hard layer is put 0.2 mm under it and stays until the gripper is lifted 1 cm (ESTIMATE); before, the hand fell 6-16 mm in sand, or was thrown up 5.6 mm with 800 N in gravel.
  It goes down to 0.30 m only once every part has a soil result (`Part.Ready`), and "lowest" is measured against the layer's sloped plane (also a small change on slopes outside the switch).
- **Speed: over budget.** Gripper dragging in sand, chassis_2026: 0.22-0.33 ms per physics step (budget 0.15; phase 3 measured 0.18 on an idle machine, all 2026-12-20 numbers on a loaded one), hovering ~15-20 us per soil step.
  ToolRig profile of one soil step with the two fingers (~300 us): **slump 160** (half), push 45 (Hold 20, hand-on 15, Ring 4, cut 2), dip 33, cover 27, fetch 19, store 9; no allocations. While dragging, slump always runs all
  12 passes (~1600 cell pairs move soil per step), so the pass count is the lever, not the cost per pair; inlining `Flow` / `Spoil` and skipping unchanged rows gained nothing measurable (not kept).
  **Options, user's call:** (a) a results-changing slump (fewer passes, a coarser settle threshold, or slump every 2nd soil step), checked against ToolRig and `arm_soil_proto.py`; (b) Burst / IL2CPP for `ToolSoil` (Burst is a new package);
  (c) `SoilPush`: skip setting the drives when the caps haven't changed. `--perf-bench` not run.
  **(b) done (user, 2026-12-21): Burst** (`com.unity.burst` 1.8.21 + `com.unity.mathematics` 1.2.6, Player setting "Allow unsafe code" on) compiles `ToolSoil`'s hot loops
  (slump, dip, cover's binning: `ToolSoil.Kernels`, called directly on pinned arrays, `FloatMode.Strict`). **Results identical to the bit**: ToolRig unchanged in every column (sums that Mono works out in double are written in double
  in the kernels, `gotchas.md`). ToolRig soil step dragging in wash sand 360-400 -> 180-225 us; `--arm-soil` sand dragging 0.23-0.34 -> 0.14-0.21 ms per physics step (side by side, loaded machine), so near the budget, not
  reliably under it. ToolRig's own timing check passes again. `--no-burst` (or Unity's `--burst-disable-compilation`) runs the same code as plain C#; the log line `[soil] tools: hot loops Burst|plain C#` says which.
  Builds for Linux (`lib_burst_generated.so`), Windows and macOS from Linux (players not run on those). Still Mono: Hold (~20 us), the push hand-on loop (15), Fetch/Store (28).
- **Found on the way:** the gravel hammer pick in `--arm-soil` fails often when the run is recorded (`--audio-record`), with or without the new sound; without recording it passes. A run-time hammer (`HammerItem.Make`, as `--arm-soil` makes) is invisible to multiplayer clients (unknown ids).
  `--servicing-only soilrest` run on its own fails "Mdrs_Talus, tube: ... AWAKE after 6 s" every time, also on the build before phase 5 (with `soil,soildrag,soilgrip,soilrest,soilpick` together it passes): older, not looked into.

## Traps
- **PhysX and heightfields changed at run time:** a pair that hasn't moved keeps its old contacts (so the heightfield is nudged 5 mm up and down, with its heights the other way); a hull makes no contact before it is *in* the heightfield,
  whatever the contact offset (so a fast object is put back up before the next step, or a thin one falls through).
- **Each object's hidden ground must touch only that object** (`SoilProp.Apart`, again each time a collider is switched on): the tube's, under the cache, threw the cache up with 580 N. It looked like bad luck in one run of five.
- Changing the layer matrix wakes every body in the world: do it before the scene loads.
- Anything slower than 10 cm/s falls asleep after 0.4 s, also while it is sinking.
- A light part must never get a large explicit force. If the joint misbehaves, look at the caps first, don't switch to `AddForce`.
- A new hidden ground collider is seen by every ray with mask `~0`: lidar, astronaut feet, mouse pointer. Check each. (Wheels skip `TerrainCollider`s already.)
- `SoilWorld.FixedUpdate` returns early when there are no wheels: the test rig has none, so don't hang the tool step on it.
- Changing an object's layer or ignoring a collider pair at run time re-filters its whole body: fine for a prop with a few hulls, ~10 s for the arm. The arm uses contact modification instead.
- `Tile.d` is relative to relief + terrain, `Patch.h` is world height. `floor` is relative, like `d`.
- `ToolSoil` takes heights relative to its patch (`Patch.y0`) and gives world heights back. Its tools' poses are read once per step: set them all before `Step`.
- Timing faults only show under load: run new contact tests several at a time with the CPU busy as well.
- Use `SoilField.PeekHeight` where a read shouldn't create tiles.
- The user often has uncommitted work: commit only your own files.

## Estimates, and what would settle them
- All soil numbers are literature values for similar soils. Best single check: push a 15 x 55 mm block into dry sand with a luggage scale and note the N it takes to get 2 and 5 cm in; then drag it 5 cm deep, wide side first (the sim says 16, 46 and 68 N).
- Spoil angles, the wedge factor of up to 3, and no grit between pad and object (it would grip less) are guesses.

## Not in this plan
- **Sampling from ≥ 10 cm** (`astrobiology.md`): soil layers, scoop or drill, what a sample contains. It waits for the team's rover lab CAD. `floor` is the piece of this plan it will build on.
- Carrying a heap of sand in the gripper, burying an object completely, wet soil, the fuel hose in the sand (63 links).
