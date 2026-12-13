# Plan: the arm moves sand and soil

Written 2026-12-13. **Status: phase 0 done, next is phase 1.** Tick the phases off here as they are done; when all are, fold what is still
useful into `arm.md` / `soil.md` and delete this file.

**Goal:** when the gripper goes into the ground to pick something up, the sand moves: prints, furrows, heaps pushed ahead of the
fingers, a dent where the object lay. The sand pushes back on the fingers, and the object lies in it and not on an invisible floor.

**How to use this plan.** The hard choices are made and were tried out (below), so don't reopen them unless a check fails. Do one
phase per session, in order; each ends with something that works, its checks, a commit and a rebuilt personal player. Phases 1 and 3 are the
tricky ones (worth a higher effort level), 2, 4 and 5 are mostly wiring. If a "done when" number is missed, find out why before going on.

Read first: `soil.md` ("Working on the soil model"), `arm.md` (gripper, "In soft ground", breakage), the class comments of
`SoilField.cs`, `ArmInSoil.cs`, `ArmBreakage.cs`, and `StoneField.UpdateGround` (a small heightfield of the visible surface that only some bodies touch).

## Where things stand

- `SoilField` is a height grid (1 cm cells at High) with deformation, carried pressure and a "disturbed" mark. Wheels, boots and stones already
  change it through `Fetch` / `Store`; drawing and multiplayer follow from `TileChanged` by themselves.
- `ArmInSoil` is a placeholder: the arm's contacts with the terrain are dropped and a hidden hard box stops the fingertips at the depth 60 N would
  reach. The soil doesn't move or resist on the way.
- Props lie on the plain terrain collider, not on the ground you see. The relief drawn on top differs from it by up to several cm, so an object can
  look buried or floating. Nothing sinks in or leaves a dent.

## Decisions (settled)

| Question | Choice | Why |
|---|---|---|
| How is soil stored? | The existing height grid, no new one | Wheels, drawing and multiplayer already use it. Limit: no tunnels or overhangs; soil over a slanted finger is pushed aside |
| Real particles? | Only a few loose grains for looks (phase 5) | Digging simulators pair a height field with particles in the same way ([Holz 2009](https://diglib.eg.org/items/af385bbf-0595-45cb-b286-44a7dd72903a), [Servin 2021](https://link.springer.com/doi/10.1186/s40323-021-00196-3)); a full particle bed is too slow for a laptop |
| How does a finger know which cells it is in? | A 3 mm lattice of points through each part, made once at start | No raycasts per step, works for thin fingers at any angle, runs without PhysX |
| How does soil push back? | A joint with a force cap per axis, its anchor dragged along when the cap is reached | The finger weighs 76 g: explicit forces are unstable on it at 5 ms. Tried in Unity: steady, see below |
| What do objects lie on? | Each gets a small hidden heightfield of the visible, deformed ground | Tried: 33 x 33 samples cost 0.05 ms to update, the body rests, follows and sleeps |
| Wheel model | Not touched | Its benches stay valid |

### What was tried (2026-12-13)

**Moving soil:** `python3 tools/soil/arm_soil_proto.py [--pics <dir>]`, the reference to port from. One closed finger (14.5 x 55 mm) dragged 20 cm:

| Case | Drag, N | Biggest jump per step, N | Heap ahead, mm | Dent left, mm | Slump passes |
|---|---|---|---|---|---|
| Sand, 5 cm deep, 1 cm cells (High) | 69 | 1.1 | 39 | 28 | 2.9 |
| 5 mm cells (Ultra) | 78 | 2.1 | 44 | 28 | 7.1 |
| 1.5 cm cells (Medium) | 69 | 2.0 | 38 | 33 | 1.8 |
| 2.5 cm cells (Low) | 51 | 2.2 | 26 | 23 | 1.1 |
| 0.3 m/s instead of 0.05 | 74 | 1.4 | 42 | 30 | 3.2 |
| 2 cm deep | 24 | 0.7 | 30 | 18 | 1.6 |
| Leaning 25 deg | 83 | 1.9 | 46 | 32 | 6.2 |
| Bentonite, 2.5 cm deep | 68 | 1.8 | 36 | 23 | 1.8 |

Volume is kept to 0.0001 cm³ in all of them. Closing on a 17 mm bar and lifting it leaves a dent 18 mm deep with an 11 mm rim.

**Pushing back:** a throwaway Unity project (a 76 g finger on springs as soft as the arm) with the joint below. In sand at 200 Hz it went 51.7 mm deep at
50 N. The soil force worked out from the joint matched the arm's side of the balance within 1 % (down) and 3 % (sideways). Held for 1 s it didn't
move (0.01 mm). It also took hits at 0.5 m/s and hardpack (7.6 mm at 214 N). At 100 Hz on hardpack the velocity PhysX reports was rough (75-126 mm/s
while held); whether the finger really moved wasn't checked.

## The rules for moving soil (per step, per tool)

A *tool* is a group of rigid parts: a finger with its pad, the hand, an object on the ground. All tools near each other are stepped together on one patch.

1. **Coverage.** Drop the tool's points into the cells, each cell split 2 x 2 (3 x 3 at Medium, 4 x 4 at Low): coverage `c` = share of sub-cells hit, `y` = mean of
   their lowest points. Coverage is what makes it smooth: with whole cells a finger moved 5 cm³ at once every centimetre.
2. **Cut.** `H` = mean level of the two rings of free cells round the tool. A cell may hold at most `cap = c y + (1 - c) max(H, y)`; what is above is cut out. Never cut rock cells (`SoilField.IsRock`).
3. **Compact.** Only soil pressed *down* to a depth it has never had before loses volume (`GroundSpec.compaction` x the downward share of the motion). Needs a new
   per-cell **`floor`**: the lowest level reached so far. Without it, sand pushed back and forth slowly vanishes.
4. **Hand on.** The rest goes to the free ring cells, weighted by `(max(0, cos)² + 0.02) / distance²`, where cos is against the tool's motion (outward from its middle when it goes straight down).
5. **Slump.** Slopes over the angle of repose flow, up to 12 passes, stopping once the largest move is < 0.3 mm. Soil may flow into a tool's cell only up to its `cap`, so
   walls lean on the finger and the hole fills when it leaves. Two angles: soil above `floor` is loose **spoil** (new `GroundSpec.spoilAngle`: sand 33, the rest 37-38), soil below it is intact
   (`reposeAngle`). With one angle, bentonite (62 deg) piled up 12 cm high in front of a finger.
6. Keep slumping the patch for ~0.5 s after the last tool left it, then stop.

## The forces

`z` = level round the tool minus the cell's underside. `b` = the footprint's smaller side.

- **Down (bearing):** sum over covered cells of `c x cell² x p`, `p = max(crust, (kc/b + kphi) zⁿ)`; crust only where the soil is unbroken. Soil above `floor` is spoil: use loose sand's numbers for that part of the depth.
- **Sideways (drag):** `w (½ γ z² Kp + 2 c z √Kp) (1 + min(z/w, 2))`, `w` = width across the motion, `z` from the level *ahead* (ring cells weighted by cos²), low-passed over 40 ms (raw, it jumps by 28 N
  from cell to cell). Plus `tan(⅔ φ)` x the down force. The last bracket (a narrow blade moves a wedge wider than itself, up to 3x, as for piles) is from memory of the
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

### [ ] 1. The soil-moving core, without the arm
- `Soil/ToolSoil.cs`, plain C#: points -> coverage, cut, hand on, slump, levels, the three caps. Port `arm_soil_proto.py` step by step.
- `SoilField.Tile.floor` (`float[]`, made only when a tool touches the tile; none = `min(0, d)`), carried through `Patch` / `Fetch` / `Store`. Read it as `min(floor, d)`, so wheels and boots needn't know about it.
- `GroundSpec.spoilAngle`, set in the assets themselves (`Utah_*`, `Mdrs_*`) and in `SoilSetup`: a new code default doesn't reach existing assets.
- `ToolRig` beside `WheelRig` (editor, no PhysX): the same cases as the table, on `FlatSoil`, plus µs per step.
- **Done when:** drag, heap and dent within 10 % of the table, volume error < 0.01 cm³, < 100 µs per step for two fingers at High.

### [ ] 2. The gripper leaves its marks (it still stands on the hard box)
- `ArmInSoil` makes tools of: each finger with its pad, the hand (`link_6`, `ee_base_link`, `link_tt`), the wrist (`link_5`). Lattice from `Collider.ClosestPoint(p) == p`, 3 mm for fingers, 4.5 mm for the rest, only points within one
  spacing of the surface; keep it per body name (FIX ARM makes a new arm).
- Limit the dropped contacts to those links; the upper arm keeps its ordinary contact with the terrain.
- A stepper on the `SoilWorld` object, order 40 (after the wheels at -200, before `ArmBreakage` at 50). It does nothing while the gripper is > 0.45 m up, soil or ruts are off, or on a multiplayer client (`NetSession.IsClient`).
- **Done when:** `--servicing-only soil` still passes, its pictures show a print, and a new `soildrag` part (5 cm deep in sand, 20 cm along) shows a furrow with a heap. Set `SoilRenderer.target` to the gripper in the
  test: the drawn window follows the rover, which is elsewhere.

### [ ] 3. The soil pushes back
- The joint above, one per tool that is in the soil; caps from `ToolSoil`; forces to `ArmBreakage`.
- The hard box stays for rock, and as a safety net 0.30 m down under soil that gives way.
- **Done when** (arm rig, `--arm-strength 1` too):
  - pushed with 60 N the tips go 51 ± 5 mm into wash sand, 26 ± 5 into bentonite, < 3 mm into hardpack;
  - dragged 5 cm deep in sand: 55-85 N at the wrist, nothing breaks (the real motors may stall: 70 N is ~14 N m at the wrist, which has 18);
  - held still for 2 s: < 0.2 mm of drift; pulled out: < 10 N;
  - `tools/arm_test.sh` as in phase 0; breakage sees the load (its gripper mount force ≈ the soil force).

### [ ] 4. Objects lie in the soil (the pickup itself)
- `Soil/SoilProp.cs` on the rock pick hammer, cache, sample tube and lock key, added when they wake over a `SoilTerrain`:
  - a 33 x 33 `TerrainCollider` under it, spacing `max(cell, 1.3 x length / 32)`, on a new layer that only a new `SoilProp` layer touches, with the terrain's PhysicMaterial (the hammer's sound reads its name); the prop ignores the terrain's collider, as `StoneField` does for loose stones;
  - heights = the grid, but within 1.5 cells of the prop no higher than its underside + 3 mm, or PhysX throws it out when sand heaps against it;
  - updated only when its tiles changed or it moved, with `WakeUp()`; asleep it costs nothing;
  - first contact: lift it onto the visible surface, as `StoneField.FixedUpdate` does;
  - sinks by Bekker under its weight and whatever presses on it (contact impulse, low-passed over 50 ms), at most 2 mm per step.
- Each `SoilProp` is also a tool in phase 1's step, so sand isn't put inside it and its dent appears when it is lifted.
- Test `soilpick`: the arm rig takes the hammer by the shank (180-200 mm up) off wash sand, bentonite and hardpack, tips 15-25 mm in the sand.
- **Done when:** lifted 20 cm with < 8 mm of slip on all three; at rest it lies within 5 mm of the ground you see, asleep; a dent stays; `/sim/hammer/lifted` is still right; `--hammer-test` passes in both worlds. Picture for the user with chassis_2026 + arm and the astronaut.

### [ ] 5. Finishing
- **Grains:** a small `ParticleSystem` (~300) when a tool or prop leaves the soil. Take their volume from the ring and put it back where they land, so volume still adds up. No colliders.
- **Sound:** drag force x speed through the ground's `slipNoise`, in the arm's emitter (`sound-model.md`).
- **Multiplayer:** tiles already travel. Check with `--net-test` that a client sees the furrow, and measure KB/s. Grains stay local: no protocol bump.
- **Speed:** `--perf-bench` before and after. Budget 0.15 ms per step with the gripper in the soil, 0 otherwise.
- **Menu:** Esc > SOIL "ARM AND PROPS MOVE SOIL" on/off (for A/B); drag and bearing scale on ADVANCED.
- **Notes:** `arm.md`, `soil.md`, `props.md`, `testing.md`, `TODO.md`, the `CLAUDE.md` line.

## Traps
- A light part must never get a large explicit force. If the joint misbehaves, look at the caps first, don't switch to `AddForce`.
- A new hidden ground collider is seen by every ray with mask `~0`: lidar, astronaut feet, mouse pointer. Check each. (Wheels skip `TerrainCollider`s already.)
- `SoilWorld.FixedUpdate` returns early when there are no wheels: the test rig has none, so don't hang the tool step on it.
- Changing an object's layer or ignoring a collider pair at run time re-filters its whole body: fine for a prop with a few hulls, ~10 s for the arm. The arm uses contact modification instead.
- `Tile.d` is relative to relief + terrain, `Patch.h` is world height. `floor` is relative, like `d`.
- Timing faults only show under load: run new contact tests several at a time with the CPU busy as well.
- Use `SoilField.PeekHeight` where a read shouldn't create tiles.
- The user often has uncommitted work: commit only your own files.

## Estimates, and what would settle them
- All soil numbers are literature values for similar soils. Best single check: push a 15 x 55 mm block into dry sand with a luggage scale and note mm at 20, 40 and 60 N; then drag it 5 cm deep and read the scale (the sim will say ~51 mm at 60 N, and ~70 N).
- Spoil angles, the wedge factor of up to 3, and no grit between pad and object (it would grip less) are guesses.

## Not in this plan
- **Sampling from ≥ 10 cm** (`astrobiology.md`): soil layers, scoop or drill, what a sample contains. It waits for the team's rover lab CAD. `floor` is the piece of this plan it will build on.
- Carrying a heap of sand in the gripper, burying an object completely, wet soil, the fuel hose in the sand (63 links).
