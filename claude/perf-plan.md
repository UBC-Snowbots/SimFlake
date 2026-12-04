# Performance plan (2026-11-29)

URC site, RTX 3060, 2560x1440, player build: main thread ~84 %, render thread 28 %, GPU 38 % at 1.16 GHz. **CPU (main thread) bound.**
Frame time with graphics per subsystem was never measured: use the F7 HUD / `--perf-log` first, then A/B (soil Off/Low/High,
terrain detail presets, cameras subscribed or not, arm on/off, `--no-stones`, iGPU vs RTX) and put the table below.

## Findings
1. ~98k shrubs (terrain trees) drawn as full meshes to 450 m: no billboards (their shader isn't Nature/Soft Occlusion; the log warns
   14x per load), no LODGroup anywhere in the project.
2. 5,000 boulders (320 tris), static-batched, no LOD or cull distance: culled per camera every frame out to 2 km. **Done:** runtime LODGroups (`RenderDetail`).
3. Soil turns Draw Instanced off on all four 1 km terrains and puts the tessellation shader (and its shadow pass) on the whole 2x2 km,
   though ruts are only in a ~20 m window and tessellation only acts within 22 m. Non-instanced terrain = CPU patch LOD + more draw calls per camera.
4. Sensor cameras rendered whenever rosbridge was connected, even with no subscriber. **Done:** `RosTopicWatch`.
5. Arm.prefab has 720 MeshColliders (link_6 466); mounted, they join the rover articulation at 200 Hz. chassis_2026 got `CapHulls` (527 -> 85, PhysX 2x).
6. Loose stones' ground heightfield: ~7 ms main-thread hitch every 2.5 m even with no stone awake. **Done:** lazy.
7. Mono scripting backend; the soil model, tyre rays and synth are plain C#. IL2CPP module is installed on this laptop.
8. Tyre rays: serial `Collider.Raycast` on the main thread (rows x nY: 8 at High, 32 at Ultra).
9. Synth ran when muted (**done**); frame timing stats were off (**done**); max allowed timestep 0.333 s at 5 ms = up to 66 steps in one frame.

## Native 2560x1440 bench (2026-11-30, URC site, chassis_2026, fullscreen, AC, platform profile performance, quality Medium)
`--perf-bench` now also logs p99, max frame, frames > 50 ms, worst main-thread frame and most physics steps in one frame.
| run | baseline fps (mean ms) | soil off / low / high | shadows off | frames > 50 ms | steps per frame |
|---|---|---|---|---|---|
| RTX 3060 (PRIME offload), no arm | 141 (7.1) | 167 / 172 / 145 | 173 | 0 (max 15 ms) | 1.4 (max 3) |
| RTX 3060, arm mounted | 129 (7.7) | 149 / 141 / 130 | 152 | 0 (max 22 ms) | 1.55 (max 4) |
| Radeon iGPU (no offload) | 30 (33) | 64 / 55 / 31 | 40 | 0 (max 42 ms) | 6.6 (max 9) |
- On AC with the dGPU nothing reproduces the 2 fps: the dGPU runs at ~77 W, ~1.95 GHz, ~88 % SM uncapped (the 38 % at 1.16 GHz of the
  first report looks power-limited). Boulder cull, camera gating and tree distance make no difference above noise at 1440p.
- iGPU: GPU-bound; the tessellated soil terrain is half the frame (high 31 fps vs low 55), shadows the next biggest (40).
- **Leading hypothesis for 2 fps: physics catch-up spiral.** At 30 fps the iGPU run already does 6.6 physics steps per frame
  (~1.6 ms each incl. soil). If a step costs more than 5 ms (CPU clocked down on battery), the sim can't keep real time, frames grow,
  each frame runs more steps, until Maximum Allowed Timestep (0.333 s = 66 steps) caps it: 66 x 5-7 ms = 0.33-0.46 s per frame = 2-3 fps,
  sustained. Check on battery (steps per frame column near 66 confirms it). Fix: a lower `Time.maximumDeltaTime` (MAX CATCH-UP STEPS,
  e.g. 10 steps = 0.05 s): the sim then runs slower than real time instead of freezing.

**On battery (same day, 75 -> 58 %, profile still performance; the laptop draws 75-95 W from the battery):** 2 fps sustained still not
reproduced, but the dGPU power policy makes it hitch. `nvidia-smi` reasons: SW power cap (40 W instead of ~77 W, ~1.05 GHz instead of
1.95) + "SW thermal slowdown" at 63 C (platform battery policy, not heat). About every 10-15 s the GPU drops to **P8 (210 MHz) for 2-3 s**:
frames sit at a flat 57 ms (main thread only ~14 ms), and the switch itself stalls one frame 0.4-0.9 s, after which the sim runs the full
66 catch-up steps (main thread 80-195 ms, soil 2-6 ms per step). Every freeze in the run lined up with a P8 transition; configs that
missed one ran 100-135 fps uncapped, so per-config differences on battery are noise.
- Uncapped: 46-135 fps per config, up to 37 frames > 50 ms per 5 s, worst 0.87 s, max 67 steps in one frame.
- **Capped at 60 fps (`--perf-bench-fps 60`): 60 fps in 10 of 11 configs, no frame > 17.4 ms; one P8 drop still happened (42 fps, worst 62 ms,
  13 steps) but without the long stall.** GPU still ~37 W (low clocks), battery ~74 W.
- Sim-side fixes: cap the frame rate on battery (SimMenu's FRAME CAP 60 exists; could be picked automatically when AC0 is offline), and
  limit the catch-up steps so a driver stall doesn't double itself. The P8 drops themselves are the platform's (EC / driver), not ours.

## 2026-12-03: regression on the URC site (user: "Ultra unplayable, High has bad drops" at 2560x1440)
Same bench (URC site, chassis_2026 + arm, RTX 3060, AC, 1440p fullscreen). The site had become **catch-up-spiral bound**: since 12-01 the
keyboard panel and the mock lander are staged by the C2, where the rover starts, and none of their 97 jointed parts ever slept.
Development-build breakdown per 5 ms step: PhysX simulate ~1.7 ms (arm hulls ~1.0 of it), contact reports ~0.7 (keys' OnCollisionStay),
scripts ~1.2 (soil 0.9), plus ~12 ms main-thread rendering per frame: marginal, so any hitch ran away to 66 steps per frame (134 at Ultra's 400 Hz).
| soil | before: fps, max frame, frames > 50 ms, max steps | after |
|---|---|---|
| high | 13.9, 395 ms, 49, 67 | 69-78, 20-23 ms, 0, 4-5 |
| medium | 21.3, 395 ms, 24, 67 | 85, 24 ms, 0, 5 |
| off | 101, 55 ms, 3, 11 | 98, 18 ms, 0, 4 |
| ultra | 1.2, 870 ms, all, 134 | 15.4, 78 ms, all, 20 (capped): runs at ~0.8x real time |
Fixes: (1) idle props sleep (`PropJoints.Rest`, `claude/props.md`): 97 -> 5 awake bodies, contact reports 0.7 -> 0.05 ms/step;
(2) arm hulls 720 -> 132 (`claude/arm.md`): PhysX ~1.7 -> ~1.2 ms/step; (3) **Maximum Allowed Timestep 0.333 -> 0.05 s**
(ProjectSettings/TimeManager): at most 10 catch-up steps per frame at 200 Hz (20 at 400 Hz); under overload the sim runs slower than real time
instead of freezing (ROS stamps are wall clock). Drive/arm test runners set their own 1 s.
**Ultra can't keep real time on this laptop with the arm**: a 2.5 ms step costs ~2.8 ms (soil ~1.6 + other scripts ~0.3 + PhysX ~0.9).
Needs a cheaper soil step (Burst / IL2CPP, below) or 200 Hz for Ultra.
**Done (same day): the rate is its own setting** (PHYSICS RATE, `--physics-hz`; Ultra now defaults to 200 Hz). Bench configs
`rate_50` ... `rate_500`. 1440p, arm, fps (sim/real time): High 50 Hz 118, 100 Hz 111, 200 Hz 78, 300 Hz 51, 400 Hz 32 (all real time),
500 Hz 18 (0.9x, capped); Ultra 118 / 96 / 47 (real time, p95 38 ms) / 21 (0.96x) / 16 (0.8x) / 13 (0.75x). Biggest remaining main-thread item at High: Camera.Render ~7-9 ms.

## Left to do (rough order; let measurements reorder it)
- **FIRST: sustained drops to ~2 fps average at native 2560x1440** (not reproduced on AC or battery; battery = GPU power-policy stalls amplified by physics catch-up, see above) (user report 2026-11-29; possibly on battery / a low-power charger:
  recheck on the full-power charger and note the power state, e.g. `cat /sys/class/power_supply/*/online`). The 720p bench missed it: run
  `--perf-bench` at native res, plugged in vs on battery. GPU-side suspects at 1440p: tessellated soil terrain over the whole 2x2 km (+ its
  shadow pass), shadows, ~98k shrubs. Also check worst frames: log per-frame worst cases with `--perf-log` / the F7 HUD max at native res, URC site, arm mounted. Suspects:
  `DriveWheel.GatherRayColliders` calling `Physics.IgnoreCollision` for each new collider near a wheel (`claude/arm.md`: each call
  re-filters the whole body, ~10 s for the arm's 466-hull link; the mounted arm joins the rover's articulation, so capping the arm
  hulls may fix this too); a physics catch-up spiral after one slow frame (max allowed timestep 0.333 s = up to 66 steps of 5 ms);
  StoneField scans (250 stones per 0.2 s + `Physics.SyncTransforms`); GC spikes; fill rate at 1440p with tessellation + shadows.
- Shrubs: runtime LOD culling is done (players only). Still possible: a cheap far LOD (2-quad cross) baked into the prototypes by the builder.
- Arm hulls: `MiniRoverBuilder.CapHulls` in `ArmSetup` (<= 16 per link), then `tools/arm_test.sh` (finger hulls may need more).
- IL2CPP for release players only (`BuildLinux` flag); compare soil ms/step. May need Unity's Linux toolchain package.
- Soil terrain kept instanced: instancing-capable shading-only soil shader on the terrain + a separate tessellated patch round the
  camera (~50 m) that the terrain clips under. Biggest rendering job; do it if the A/B shows terrain near the top.
- More sliders: split soil QUALITY into SOIL PHYSICS (cells, elements, Hz) and RUT RENDERING (window size; detail + distance done);
  TYRE RAY DETAIL; STONES physics radius (rovers) vs visual radius (camera); SHRUB DISTANCE; RENDER SCALE; SENSOR LOOK
  (FULL / NO SHADOWS / SHORTER DISTANCE, default FULL: changes what perception sees); MAX CATCH-UP STEPS (sim slows instead of
  hitching, but ROS stamps are wall clock); a SIM PRESET on top that sets them all; maybe persist via a `LocalSaves` "settings" kind.
- Bigger: tyre rays as `RaycastCommand` jobs; Burst port of `WheelSoilModel.Compute`; distant stones as instanced draws (GameObjects
  and colliders only within wheel / lidar range).

Realism checks after each: `drive_bench.sh` soil tables, `PlayShots` ride roughness (within run scatter), `WheelRig`, `sim_check.py`,
`arm_test.sh`, screenshot + ROS frame comparison for rendering changes.

## Tools and measurements (was the "Performance" section of CLAUDE.md)
Measured 2026-11-29 on the URC site (RTX 3060, 2560x1440): **main-thread bound** (main ~84 %, render thread 28 %, GPU 38 %), so
CPU-side work per frame matters more than GPU settings. Plan and open items: `claude/perf-plan.md`.
- **F7 = performance HUD** (`Tools/PerfHud.cs`, creates itself): fps, frame ms p50/p95/max, `FrameTimingManager` main / render / GPU
  (Player Settings > Frame Timing Stats is on for this), physics steps per frame, soil ms per step. `--perf-log <file.csv>`: one row per second.
- **Sensor cameras render only while a ROS node subscribes** to their image topic (`Ros/RosTopicWatch.cs`: asks `/rosapi/subscribers`
  every ~2 s; `rosapi_node` is started next to rosbridge; no answer = render as before). Esc > CAMERA > RENDER WHEN = ALWAYS for the old way.
- **ROCK DETAIL** (Esc > CAMERA, `Environment/RenderDetail.cs`): runtime LODGroups on the URC boulders, culled below a share of the
  screen height (default 0.4 %, FULL = never). Drawing only: colliders and lidar unchanged.
- **RUT DETAIL / RUT DISTANCE** (Esc > SOIL, `SoilRenderer.TessellationScale`, `TessellationDistanceOverride`): tessellation triangle size
  and distance, live, no physics effect.
- Loose stones' visible-ground heightfield (`StoneField.UpdateGround`, ~7 ms to apply) is only built and moved while a loose stone is awake.
- **SHRUB DETAIL** (Esc > CAMERA, `RenderDetail.ShrubCullScreenSize`, default 1 %): player builds give the terrain tree prototypes runtime
  copies with an LODGroup (the TerrainData asset is never touched; the editor keeps the scene's look). Colliders are the prototypes' own.
- **TYRE RAYS** (Esc > SOIL, `SoilWorld.RayRowsAcross`, 0 = all): tread rows across the tyre that ray-cast against colliders; skipped rows
  copy the nearest cast row. **STONES AROUND CAMERA** (`StoneField.CameraRadiusScale`): rovers always keep full stone radii.
- **`--perf-bench <out.csv>`** (`Tools/PerfBench.cs`, windowed, with graphics; add `--no-audio --rosbridge-url ws://192.0.2.1:9` so it stays off
  your ROS graph): drives 1 m/s and runs configs (soil off/low/high, rock cull, camera gating, shadows off, trees 150 m) for 8 s each,
  vsync off, one CSV row + `[PerfBench]` line each. GPU time is n/a on OpenGL. Restore `~/.config/unity3d/.../prefs` after windowed runs.
- First bench (URC site, 1280x720, vsync on so frames sat at 165 Hz; main-thread ms per frame): soil Off 2.3 / Low 3.2 / High 5.3;
  boulder culling off 6.1 vs on 5.1. Uncapped rerun (same build, ms per frame, ~5.1-5.7 at baseline: run-to-run noise ~0.5 ms, so
  only trust differences above ~1 ms): soil Off 4.9 (205 fps) / Low 5.2 / High 6.7; shadows off 4.8 (208 fps); boulder cull 0 vs 0.4 %
  no clear difference in this view. Soil and shadows are the two knobs worth ~1-2 ms; the sim runs 150-200 fps at 1280x720 on the RTX 3060.
- The sound synth is skipped for muted / zero-volume sources (the offline recorder still renders everything).
