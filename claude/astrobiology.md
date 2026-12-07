# Astrobiology task (URC 2027 rules 1.b)

The ASTROBIOLOGY task on the URC site (`TaskWorlds/UrcAutonomySite`, picked on the title's TASK row, in Esc > ROVER AND WORLD,
or with `--task astrobiology`). What URC asks for, what we know about the ground, what the sim has, and what is still to come.
Built 2026-12-06. A "see X" refers to the note on X in `claude/` (index: `claude/README.md`).

## What the rules ask (1.b, PDF sha256 `356549…678d`, the 2026-11-27 copy; see `urc-rules.md` for where it is)

- **Goal:** collect samples chosen by the team at sites selected in the field, run basic science on them with onboard instruments,
  and keep at least one sample as a cache. Judge each site's likelihood of supporting microbial life with at least one life
  detection method. Evaluate **at least two sites**; the cache comes from one of them.
- **Science plan** due May 21, 2027 (expands the SAR one; part of the score). Field briefing by the judges before the run (1.b.ii).
- **The course:** sites of potential biological interest within a **0.5 km radius of the C2 station**, chosen by the team from what
  the rover relays. **20-30 minutes** on the course; as many sites as time allows (1.b.ii).
- **Document each site** (1.b.iii): a wide-angle **panorama** of the site with **cardinal directions** and **an indication of scale**; a
  close-up, well focused, high-resolution picture **with scale** at the sampling spot; **GNSS** coordinates with **elevation and
  accuracy**. Most important for the site the cached sample comes from.
- **Analysis on board only** (1.b.iv): cameras and other sensors; regolith/soil analysed by instruments on the rover, never brought back
  to the team for lab work.
- **Instruments** (1.b.v): **two life detection capabilities**, at least one a **bioassay**. Anything else is up to the team.
- **The sample** (1.b.vi): after at least two sites, a **sub-surface sample from ≥ 10 cm** at one of them, **≥ 5 g** (a rock, loose soil or
  anything in between). It may include the topsoil, but the team must be able to tell the depth; only the part from below 10 cm counts
  for the mass.
- **The cache** (1.b.vii-viii): sealed on the rover, doesn't spill on its side or upside down, removable within 5 minutes after the run,
  openable by the judges; returned to the C2. Only one sample needs caching; it may have had tests done on it (water, chemicals).
- **No spills** (1.b.ix): chemicals and water stay on the rover; hazardous chemicals need a pre-approved plan.
- **Debrief** with the judges (1.b.x): results, how the ≥ 10 cm depth and no contamination were ensured, why those sites, what the data
  mean for life / habitability, how it applies to Mars. **Score** (1.b.xi): thoroughness of the site investigation (panoramas, site
  choice), quality of the onboard analysis, quality of the returned sample (mass, depth, contamination), astrobiology knowledge.
- **Radio:** there should be line of sight from the C2 to the rover in this mission (3.d.ii). Courses are "significantly closer" than
  the autonomy / delivery ones (Q&A Rover Q13). Daylight, up to 38 °C, dust (3.d.i, iii).

**Q&A, Astrobiology section** (read 2026-12-06 via a fetch; last page entry 2026-11-12; answers count as rules):
- Q1: two plans: SAR (~1 page + video) and May (~5 pages with background science; scored).
- Q2: life detection = searching for evidence of life, i.e. biomolecules. Q3: an instrument can cost ~US$100 to a few thousand.
- Q4: URC approves chemical safety plans, not chemicals; nothing above US DOT limits.
- **Q5: the overall site is marked; individual sample sites are not (the team chooses). Soil is in situ, no trays.**
- **Q6: soil and subsurface samples; terrain from reasonably easy to very hard to excavate; no caliche surface at the science site; the
  NRCS soil profile for the MDRS area may help** (that is the data below).
- Q7: minimise cross-contamination, and justify the level of cleanliness. Q8: the science briefing is for members who stayed in the C2.
- Q9 (2026-10-03): the bioassay must detect a molecule formed only by or in the presence of biology (proteins, sugars, chlorophyll,
  ATP, ...); amino acids alone aren't enough; "life detection capability is required, not habitability".
- Q10 (2026-10-03): several depths may be sampled and compared; the one tested for life must be from ≥ 10 cm; a specific sample is
  preferred to bulk; where (and how deep) life is detected is part of the mission. Q10 again (2026-11-03): only one cache sample.
- Rover/Drone Q9: **no drones** in Astrobiology. Rover Q16 (2026-11-02): **vacuum dirt collection allowed in 2027 with no weight penalty**.

## Where URC holds it, and where the sim puts it

URC hasn't published the astrobiology course. Its logistics map (KML id in `urc-rules.md`) has two staging pins: **URC North Site**
(38.42273, -110.78479), 100 m from our autonomy C2 on the real staging area, and **URC South Site** (38.39803, -110.79244), 1.5 km south
of the MDRS hab and outside our lidar tile. The user's call (2026-12-06): don't recreate more of the desert, use other places in the
square mile we have. So the astrobiology C2 is **our choice**, picked from the data:
- Scored every 25 m on flat ground for: all three NRCS map units within 300 m, soil-class variety, radio view from a 3 m mast. Then
  looked at the photo and lidar by hand: the bland plain in the middle of the mile was moved west so the interesting geology fits.
- **C2 at site (-325, -105)** (38.41706, -110.78073, 1382 m; snapped from (-345, -125) by `SnapAstro`: flattest 6 m within 20 m, no shrub within
  7 m, no boulder within 10 m, not wash sand). 830 m south-east of the autonomy C2. On the hardpack plain 60 m east of the main wash;
  a pale vehicle-track-like line runs east-west 70 m north of it.
- Inside 0.5 km: the main N-S wash and its tributaries, red/purple mudstone banks, a white-capped ridge, red knobs with sandstone rims,
  a white sandstone ledge, the banded Brushy Basin badlands (475 m), a sandstone-capped butte (411 m), red knobs to the north and the
  sandy fans to the east. Soils by area (the sim's soil map): hardpack 75 %, wash sand 8 %, bentonite clay 9 %, gravel 3 %, talus 4 %,
  sandstone 1 %.
- **Radio view: only ~30 %** of the 0.5 km disc is visible from the 3 m mast at 1 m above the ground (`VerifyAstro`, 10 m grid): the
  wash, the gullies and the far side of the spur ridge are hidden. Seen: the wash, the red bank, the white ledge, the butte, the fan.
  Real URC promises line of sight (3.d.ii), so they would place the course where it holds; teams practising here should expect
  dropouts behind ridges (a repeater, or stay on the visible side). A known difference from the real event.

**Places worth a look** (`Worlds/UrcSite/astrobiology.csv`, with GNSS, elevation, soil class, slope, distance and bearing from the C2,
radio view; NOT marked in the world). Picked on the 0.5 m photo and the lidar, then moved to the nearest cell of the soil class each
is about. NRCS unit from the survey outlines:

| Place | From C2 | Soil class | Radio | NRCS unit | Why |
|---|---|---|---|---|---|
| Main wash | 86 m WSW | wash sand | yes | Chipeta-Badland | moisture lasts longest after rain; transported sediment |
| Red mudstone bank | 125 m SW | bentonite clay | yes | Chipeta-Badland | Brushy Basin mudstone in the wash bank: clay, gypsum, saline |
| Sandy fan | 175 m E | hardpack | yes | Sheppard-Leebench | loamy fine sand, or a sodic clay-loam subsoil (Leebench) |
| Shrub plain | 206 m WSW | hardpack | no | Chipeta-Badland | shadscale: organic matter concentrates under shrubs ("fertile islands") |
| North knobs | 289 m NNE | bentonite clay | no | Chipeta-Badland | red mudstone knobs |
| White-capped ridge | 294 m SSW | sandstone | no | Badland-Rock outcrop | sandstone cap over red mudstone, talus |
| Red knobs | 388 m SW | bentonite clay | no | Badland-Rock outcrop | red-brown mudstone knobs with sandstone rims |
| White ledge | 401 m SW | sandstone | yes | Badland-Rock outcrop | contact between units, rock samples |
| South butte | 411 m S | sandstone | yes | Badland-Rock outcrop | sandstone-capped butte |
| Dark red slope | 451 m W | hardpack | no | Badland-Rock outcrop | dark red-brown mudstone slope |
| Banded badlands | 475 m WSW | bentonite clay | no | Badland-Rock outcrop | banded grey/purple/red bentonitic mudstone, popcorn crust: the classic MDRS Mars analogue |

## The ground: NRCS soil survey (what Q6 points to)

`tools/urc_site/fetch_nrcs.py` (USDA NRCS Soil Data Access, public SQL service) writes `Worlds/UrcSite/Source/nrcs_soils.json`: the
map units in the 2 km tile, their components, every horizon (texture, sand/silt/clay, organic matter, bulk density, water at 1/3 and
15 bar, CaCO3, gypsum, EC, SAR, pH, CEC, rock fragments) and the outlines in site metres. Nothing reads it yet; it is the ground truth for
a sample model later. Survey scale ~1:24,000: outlines are good to tens of metres. Representative values (`*_r`):

| Unit (share of the 2 km tile) | Component | Horizon, cm | Texture | Clay % | OM % | Gypsum % | EC dS/m | pH |
|---|---|---|---|---|---|---|---|---|
| **101 Sheppard-Leebench** (fans, ~50 % of the tile) | Sheppard 60 % (Typic Torripsamment) | A 0-8, C 8-152 | loamy fine sand | 3.5 | 0.25 | 0 | 0-1 | 8.2 |
| | Leebench 30 % (Typic Natrargid) | E 0-5 / Btn 5-28 / C 28-152 | fine sandy loam / clay loam / extremely gravelly sandy loam | 16 / 31 / 14 | 0.25 | 0 / 4 / 8 | 3 / 10 / 10 | 8.5 / 8.8 / 10.1 |
| **25 Chipeta-Badland** (~26 %) | Chipeta 60 % (shallow Typic Torriorthent) | A 0-8 / C 8-30 / **Cr 30-41 (soft bedrock)** | gravelly silty clay / silty clay loam | 44 / 38 | 1.25 / 0.25 | 6 | 12 | 8.2 |
| | Badland 35 % | C 0-5 / **Cr 5-30** | silty clay | 50 | 0 | 2 | 24 | 8.5 |
| **3 Badland-Rock outcrop** (~24 %) | Badland 70 %, Rock outcrop 15 % | as above | | | | | | |

What follows for the task (our reading):
- **A 10 cm sample means different work per site.** On the fans it is loose loamy fine sand all the way down. In the badlands the soil is
  5 cm thick over soft mudstone (Cr, paralithic): below 5 cm you cut weathered rock. Chipeta has 30 cm of clay before it. This matches
  Q6's "reasonably easy to very hard to excavate". No caliche at the surface (Q6), but CaCO3 is 3-25 % in every horizon.
- **Chemistry for instruments:** alkaline everywhere (pH 8.2-10.1); saline-sodic clays (EC 10-24 dS/m, SAR 10-23); gypsum 2-8 % in the
  clays and the Leebench subsoil; very little organic matter (0-1.25 %, highest in the Chipeta A horizon). Expect weak biological signals
  and salts that can interfere with assays.
- **Where life is likelier** (literature, not modelled): biological soil crusts (cyanobacteria, chlorophyll) in the top cm of stable
  sandy/silty ground; organic matter under shrubs; the wash bed after rain; gypsum and salt crusts can host endoliths/halophiles. A study of
  subsurface cores from four units around MDRS (Brushy Basin and the Summerville Formation, with gypsum-filled cracks) found microbial
  communities as phyllosilicate and sulfate Mars analogues (Mineralogical, chemical, organic and microbial properties of subsurface soil
  cores from MDRS; ResearchGate 231828962). The upper Brushy Basin is studied as a Gale crater analogue (AGU 2013 P21D-03).

## How the sim does it

- **Task switching:** `Scripts/Environment/TaskSite.cs` (on `Generated World/Tasks (TaskSite: ...)`, execution order -10000). In Awake,
  before anything else in the world starts: switches each task's own objects (`Task.only`; autonomy: AR posts, start gate, drone pad,
  flags, the fetch hammer, the staged servicing props; astrobiology: its site group), moves the rovers (same pose relative to the start
  marker), the astronaut and the spectator camera to the task's markers, gives the rovers' GNSS the true coordinates of the task's start,
  then **moves every root object so the task's C2 is at the Unity origin** (and the StoneField's clear zones with it), syncs transforms
  and teleports articulation roots. The default (first) task doesn't move anything: the autonomy layout and every coordinate in
  `urc-site.md` / `waypoints.csv` are unchanged. With `--task astrobiology` the scene is shifted by (275, 0, -695): Unity = site - C2
  (the `unity_x`/`unity_z` of `astrobiology.csv`; `--play-shots-at` uses these too).
- **Choosing:** `TaskSite.Pending` (set from `--task` at start-up, the title's TASK row, Esc > ROVER AND WORLD's per-task rows, or the
  multiplayer host's Welcome; kept, so reloading the world keeps its task); `TaskSite.Current` = the loaded one. The menus read the static
  `TaskSite.Catalog` (labels and blurbs per scene), the scene's `TaskSite.tasks` hold the positions (marker transforms, so they move with
  any shift). Multiplayer: protocol v7, Welcome carries the task; a client shifts the same way, so snapshot positions match.
- **What is in the world:** a second C2 (canopy, tables, 3 m mast, "C2 / ASTROBIOLOGY" sign) facing the badlands; the rover start 9 m in
  front of it; the astronaut beside it; the site boundary staked with 126 wooden survey lath (1.2 m, orange flagging) every 25 m on the
  0.5 km circle (Q5 says the overall site is marked; how isn't published, lath is the usual way). Nothing marks sample sites.
- **Built by** `Editor/UrcSiteBuilderTasks.cs` (partial `UrcSiteBuilder`): part of the full site build, or in place without rebuilding
  the world: `-executeMethod SimFlake.EditorTools.UrcSiteBuilder.UpdateTasksFromCommandLine [-screenshots dir]` (menu `SimFlake > World
  Generation > Update URC Site Tasks (in place)`, ~1 min; pictures: map, C2, views of each place). It logs the C2 snap, the radio-view
  share, the soils, and warns if a place is outside 0.5 km or not on its soil class. Shrubs aren't removed in place: the C2 snap avoids them.
- **Measured 2026-12-06** (player, `--world UrcAutonomySite --task astrobiology --play-shots`): rover starts at (-8, -4), /gps/fix origin
  38.4170226, -110.7808197, 1381.7 m (= `astrobiology.csv` ROVER START), drives 0.78 m/s for 0.8 commanded over stones and soil; default
  task unchanged (start (7, -2), 38.4233078, -110.7837731). Multiplayer host on astrobiology + `--net-test` client: both log the same
  shift, PASS, rover error mean 0.2 mm / max 2 mm.

## RoverFlake2's science contract (for later)

Checked 2026-12-06 (RoverFlake2 88c3d31): `/science/command` (`rover_msgs/ScienceModule`, command only, no feedback: valves sv1-4, pump
p1, large/small, carousel index 0-2 (3 vials), dirt-drop servo, agitator, spectro, two lights, drill spin dir, drill stepper raise/lower,
vacuum) from `rover_hmi`'s science HMI; `/science/sensor_data` (`ScienceSensorData`, ~10 Hz: ultrasonic drill depth 0-12 in, NPK
mg/kg, fluorometer, gas ppm, absorbance of 6 vials, spectro ready). Panoramas: `cameras/panorama_node.py` (services `snap` /
`stitch` / `reset` on `/ip_camera/camera/image_raw`, cv2.Stitcher, latched `panorama`), PTZ via `/ptz/control` (Vector3 pan/tilt speed).

## Not done (wanted)

- **ROVER LAB** (the science payload): to be built from the team's CAD as a URDF in a later session (the user's call, 2026-12-06: no
  placeholder hardware). Then: the sim standing in for the science hardware on the topics above.
- **Sub-surface / sample model:** digging or drilling into the soil grid with layers from `nrcs_soils.json` (horizon depths, the
  bedrock contact, hardness), and per-place biology ground truth for the sensors to read. The soil model has no layers or digging yet
  (`soil.md`).
- **PTZ / panorama camera** on `/ip_camera/...` + `/ptz/control`; a cardinal-direction / scale overlay is the team's job.
- **Scoring helper** (sites visited, documentation, sample depth and mass, cache back at the C2), like the autonomy notes suggest.
- Radio line of sight is only checked by the builder; the sim has no radio model (dropouts behind ridges don't happen).
