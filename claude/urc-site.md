# URC Autonomy Site (the real place): data, soils, stones, tyre model against stones, measurements

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

`TaskWorlds/UrcAutonomySite` is the real place: the Utah state-owned square mile north of MDRS that the URC 2027 rules
(1.e.xiii) name for the Autonomy Mission's route-finding sub-mission (38.411N -110.786E to 38.425N -110.768E), built from
public data by `Editor/UrcSiteBuilder.cs` (menu `SimFlake > World Generation > Build URC Autonomy Site`, or `-executeMethod
SimFlake.EditorTools.UrcSiteBuilder.BuildFromCommandLine [-screenshots <dir>]`, ~6 s + import; it logs its checks).
- **Frame:** x = east, z = north, metres from the centre of the square mile (38.418, -110.777 = UTM 12N 519467 E 4252218 N;
  grid north, 0.14 deg off true north). y = elevation - 1375 m. `UrcSiteBuilder.LatLon(x, z)` gives the real coordinates.
- **Real:** ground shape = USGS 3DEP 1 m lidar, unchanged (2048 m square, 2 x 2 terrains of 1025 samples; checked against the
  file to 1.5 mm). Ground colour = NAIP aerial photo with sun shading, shadows and shrubs removed, drawn by
  `Shaders/SiteTerrain` (terrain layers are grey detail textures, `albedo = layers * 2 * ground colour`; in Play
  `SoilRenderer` passes the same map to the soil shaders). ~98,000 shrubs and ~5,000 boulders stand where the photo shows
  them (shrubs wider than ~1 m have colliders). Backdrop = 16 km of 16 m DEM + Sentinel-2 colour, no collider.
- **Our own assets (no ThirdParty packs in this world):** `python3 -s tools/urc_site/make_assets.py [shrubs]` draws the
  textures into `Source/Layers` and `Source/Props` (~1.5 min; `shrubs` alone 4 s): a seamless detail + normal texture per soil
  (crusted silt, rippled sand, popcorn bentonite, lag gravel, angular talus, bedded sandstone), the boulder rock texture and
  the shrub card atlas. `Environment/UrcSiteProps.cs` (runtime code: the title screen uses it too) makes the meshes at build time: seven shrub kinds (shadscale x 3, mat
  saltbush, Mormon tea, bunch grass, dead shrub; ~25 triangles of cut-out cards each, shader `SimFlake/DesertShrub`) and 14
  sandstone blocks (bedding-parallel slabs with fracture faces, convex colliders). Real in them: the colours of ground and
  rock (measured in the photo, `site.json` / `Props/palette.csv`; each boulder takes the measured colour nearest to the ground
  under it) and where each shrub and boulder stands. Not real: the close-up patterns (a 0.6 m photo can't show them; they are
  modelled on how these surfaces look) and which species a shrub is (chosen by soil and size: mat saltbush on clay, grass and
  small plants where the photo's blob is small). Pictures: `tools/urc_site/previews/assets_*.jpg`.
- **Interpreted, not measured:** the soil map (`Source/soil_classes.png`, one of six per 1 m cell; rules in
  `tools/urc_site/process_data.py`: sandstone = slope > 38 deg, talus = 24-38 deg or below a ledge, wash sand = drainage lines
  from flow accumulation, bentonite = shrub-free coloured or sloping ground, gravel = convex crests and gully beds, hardpack =
  the rest). Layer names pick the `GroundSpec` (`SoilSetup.ForLayer`). Picture: `tools/urc_site/previews/preview_soil.jpg`.
- **Ground under 1 m (judgment, the lidar can't show it):** table `UrcSiteBuilder.GroundTable`, one row per soil class.
  - *Relief:* the site has its own `GroundSpec`s (`Grounds/Mdrs_*.asset`, copies of the Utah ones; an existing asset is kept,
    so tune in the inspector or delete it to get the table's values back) with `roughnessCoarse` 40-160 mm peak = 1-4 cm RMS
    (the relief map's RMS is a quarter of its peak; the old 10-15 mm did nothing measurable). Anchor: profile roughness of
    desert surfaces (Greeley et al., Death Valley: 0.5-1.5 cm RMS at particle scale, 4-6 cm on bouldery fans).
  - *Stones:* `Scripts/Environment/StoneField.cs` (object `Stones` under `Generated World`). Stones exist only within 9 m
    (5-15 cm) / 25 m (bigger) of the rovers and the main camera, are worked out from position + seed (same every run, nothing
    in the scene file), and pushed loose stones stay where they ended up. Numbers and sizes follow the Mars rock
    size-frequency law (Golombek & Rapp 1997: area covered by rocks >= D is `k exp(-q D)`, `q = 1.79 + 0.152 / k`) with the
    rock abundance `k` and the largest stone per soil: hardpack 2 % / 12 cm (1.4 stones per m2), wash 3 % / 20 cm, clay 1 % /
    12 cm, lag gravel 10 % / 15 cm, talus 20 % / 50 cm (7 per m2 + 1.6 bigger), sandstone 8 % / 40 cm. 30-60 % lie loose
    (`LooseStone`: kinematic until touched, then a Rigidbody, 2300 kg/m3); the rest are embedded (fixed, 30-65 % buried).
    No stones in the start lane and at task points (`clearZones`). Player flags: `--no-stones`, `--stone-abundance 2`,
    `--stone-loose-scale 0` (no loose stones; 2 = twice the loose share), `--stones-physx` (all stones PhysX, as before any of
    the below), `--no-rock-rays` (taller stones and boulders PhysX), `--no-stone-sinking` (stones never pressed into the soil).
  - *Tyre model against stones* (on soil; `StoneField.stampInSoil`, `rockRays`): wheels meet every stone and boulder through the
    tyre model (rubber, tread, patch) instead of the rigid PhysX sphere. Such colliders go on layer `SoilStone`, which the wheels'
    layer `RoverWheel` ignores (layer matrix; `DriveWheel.Awake` puts its colliders there); chassis, lidar, cameras, the astronaut
    and loose stones still collide with them. Soil Off = every stone and boulder back on Default (PhysX). Two ways in:
    - *Stamped into the grid:* stones up to `stampMaxHeight` (5 cm out of the ground) and at least 3 soil cells across. The cells
      under it take the height of its own collider (one ray straight down per cell, `SoilField.StampRock`: wheels meet exactly the
      shape the lidar and cameras see), with yield pressure `SoilField.RockYield` (5 MPa: not pressed, dug, slumped or covered
      with spoil by the tyre) and a rock id (`Tile.rid`). Soil is banked round it over 2 cm (`RockRimWidth`, at least 2 cells). How
      it fits: `SoilField.IRockSource` (StoneField answers `Overlapping` when a tile is created) + `SoilField.AddRock` for tiles
      that already exist; `SoilWorld.Rocks` keeps the source across quality changes, `StoneField.Restamp` decides again when the
      grid is rebuilt. The renderer draws soil under a stamped stone at its own level, not raised (the collider is a convex hull
      and would poke through a concave mesh). Tile creation and `SoilBegin` run on the main thread (only `Compute` is parallel),
      so the raycasts are safe there. An element on a rock cell reads the rock's top as it is now (not its remembered soil level).
    - *Rays* (`WheelSoilModel.CastRays`): every static (or kinematic) collider near a tyre that is not a terrain, a robot or a
      moving body: taller stones, stones under 3 cells, boulders, steps, ramps, props, shrubs, in any scene, with or without
      soil (see Drive physics). `DriveWheel.GatherRayColliders` finds them (OverlapSphere each step, main thread) and has the
      wheel's colliders ignore each one once (`Physics.IgnoreCollision`; layer `SoilStone` and, on soil, `LooseStone` are
      ignored by the layer matrix). Per tread element one ray from the axle along its radius (only rows that can reach the
      collider: for convex ones a cone round its closest point, else its bounds), at any angle, so a face in front of the
      wheel pushes back too (the grid only feels steps up to ~0.8 x wheel radius); plus 2 x 8 rays along the axle for the
      tyre's flat sides (a spring with damping and rubber friction). An element takes whichever of soil and rock presses
      harder. Grip on a collider = its PhysicMaterial's static friction x the tyre's `gripScale` (no material: 0.8, rubber on dry
      sandstone; the wheel's own PhysicMaterial is a PhysX setting and not used, as on soil); shear give 2 mm (the rubber's).
      Stones in the grid grip 0.8 too. The URC stones and boulders use `Materials/Rock.physicMaterial` (0.8 / 0.7; they had
      CustomDirt) with GroundSpec `Rock`. Flags: `--no-tyre-rays` (PhysX for every collider, as before),
      `--tyre-collider-grip 1.3` (scale the grip on colliders, experiments).
    - *Pressed into the soil* (`SoilField.SettleRocks`, after all wheels each step): a stone the wheels push down sinks as a
      rigid footing by Bekker's law for its footprint (`p = (kc/b + kphi) z^n`, b = its width, p = push + weight over its
      footprint), once p passes what its soil has carried (crust, earlier pushes). The push eases off as the stone gives way
      (tyre + series spring stiffness), so it sinks to where the two balance, not to what the peak force would need (sinking to
      the full peak made the wheel hop). Stamped stones take their cells down and heap the displaced soil round them
      (1 - compaction); the stone object moves down (`IRockSource.Sunk`); StoneField remembers depth and carried pressure when the
      patch is dropped. Rig, 80 mm stone 35 mm out, chassis_2024 wheel at 57 N: wash sand 10-17 mm in (all presets), bentonite
      3-11, gravel lag 0.4-3, hardpack 0 (its 60 kPa crust carries it).
    - *Loose stones* at rest (kinematic) are in the tyre model too (stamped or rays) and get pressed in the same way. When a wheel
      pushes one sideways harder than it is held (friction tan phi x (push down + weight) + passive soil pressure on its buried
      depth), it comes free (`IRockSource.Freed`): taken out of the grid leaving its dent (`SoilField.Unstamp`: cells back to
      what they were, minus how far it was pressed in), a Rigidbody on `LooseStone`. On soil the wheels' colliders ignore loose
      stones too (`StoneField.WheelsMeetLooseStones` sets the layer matrix at runtime): the tread shoves it through the rays as
      a velocity change (`WheelSoilModel.ShoveLooseRocks`: at most the tread's closing speed + 0.1 m/s, never more than the
      force over the step: an explicit force from a contact tuned for a 0.9 kg wheel would fling a 0.1 kg stone). Once asleep
      and no wheel is next to it, it goes back into the soil (`StoneField.FixedUpdate`, "back at rest" in the log).
      Something else touching it (chassis, another stone) wakes it as before (`LooseStone`, it leaves the grid).
  - *Loose stones on the visible ground:* a free loose stone is a Rigidbody. The terrain collider is the plain terrain,
    up to ~10 cm off the relief you see, so a woken stone used to pop out of the ground right under the wheel (that, not the
    rigid hit itself, was most of the 30-90 m/s2 peaks) or sink into it. On soil, loose stones (layer `LooseStone`) now rest
    on a 10 x 10 m heightfield of the visible surface (terrain + relief, 4 cm samples, `StoneField.UpdateGround`). It is on layer
    `StoneGround`, which collides with loose stones only (layer matrix), is computed on a worker thread, and is moved when the
    rover is 2.5 m from its centre (applying it costs ~7 ms on the main thread). A woken stone inside it ignores the terrain
    colliders; outside it (kicked far, left behind) it goes back to them. Either way it is lifted onto the new ground if it
    would start under it, and one that falls > 1 m under the ground is put back (logs a warning). Ruts and stamped stones are
    not in that heightfield: a loose stone rests on the undisturbed relief (up to ~2 cm off a rut floor). Soil Off = the terrain
    collider as before. Kicked stones sit within 1 mm of the visible surface (`PlayShots` logs `stones: ... lowest point vs soil
    surface`, for stones not in the tyre model).
  - *Measured* (chassis_24, 1 m/s for 20 s, `PlayShots`, flats = default start `--play-shots-heading 135`, ridge =
    `--play-shots-at 299,-332 --play-shots-heading 45`, site (-301, 258); vertical acceleration RMS / peak in m/s2, body rocking RMS in deg/s).
    Peaks scatter between runs (same build, same flags): compare several runs, not one. The ridge run ends heading either
    ~30 or ~52 deg (stalls on the talus toe; both happen in every configuration): compare like with like. `PlayShots` logs
    where the biggest jolt was and what each wheel touched (`biggest jolt at ...`), and the soil model's cost per step.
    | run | flats | ridge |
    |---|---|---|
    | smooth (`--no-stones --soil-relief 0`) | 0.73 / 4.5, 4.6, 0.97 m/s | 1.06 / 5.3, 3.6, 0.87 m/s |
    | relief, no stones (`--no-stones`) | 1.01 / 6.1, 10.7, 0.95 m/s | |
    | before (all stones PhysX, loose ones popping out of the collider; 3 runs) | 1.76-2.74 / 29-86, 12 | 2.07 / 24.7, 17.6, 0.78 m/s |
    | stamped + loose stones on the visible ground (3 runs) | 1.21-1.50 / 10.6-11.3, 12, 0.95 m/s | 1.69 / 7-8, 17.4, 0.84 m/s |
    | + rays, sinking, loose stones in the tyre model (rock grip = soil's) | 1.27 / 8.7, 12, 0.95 m/s | 1.58 / 8.9, 17.0, 0.82 m/s (52 deg); 2.55 / 28.8 (30 deg path: the jolt is on soil at the talus toe, no stone near) |
    | **now** (+ rock grip 0.8, every collider by rays) | 1.51 / 16.0 (`--tyre-collider-grip 0.65`: 1.26 / 14.0) | 1.64 / 7.4, 0.84 m/s |
    | stamped, loose stones still on the terrain collider (intermediate) | 1.56 / 28.6, 12.4 | 1.66 / 15.0, 17.1 |
    | no loose stones, stamped (`--stone-loose-scale 0`) | 1.23 / 6.8 | |
    Wash sand, 3x stones (`--play-shots-at -22,-2 --play-shots-heading 180 --stone-abundance 3`, 2 runs each, peaks are one
    10 cm loose stone near the start): now 2.46-3.70 / 33 (one run stuck in a grass clump); `--no-stone-sinking` 3.05-3.17 / 32-34;
    `--no-rock-rays` 2.65-2.70 / 24-28. ~10-14 stones pressed in per run (10-13 mm each), 6-11 loose ones pushed out.
    Soil model cost 0.50 ms per physics step for 6 wheels at High (rays included; ~0.03 ms more than without the rock lookup).
    Earlier, 12 s drives: smooth -> PhysX stones = 0.7 -> 1.8 RMS, 4.5 -> 13 deg/s; straight at the T1 ridge from the
    south-west it stalls on the talus toe after ~19 m either way (0.48 -> 0.41 m/s, climbs 1.5 -> 0.7 m).
    Tried and dropped: capping the impulse of wheel-stone PhysX contacts at a tyre spring (k x depth, contact modification,
    `Physics.ContactModifyEvent`): no better over 3 runs (peaks 11-21 vs 11). Also tried: moving
    stone-terrain contacts onto the relief by contact modification (shifting the separation): PhysX makes no contacts within
    the contact offset against a heightfield and does not push a stone out of a shifted deep penetration, and where the relief
    is below the collider stones fell through. Hence the separate heightfield. Freed loose stones first kept the PhysX contact
    with the wheels (a 508 N single-step hit), then got a push of up to 1 m/s when freed (the wheel on it dropped: 15 m/s2):
    both gone.
  - *Wheel rig* (`WheelRig ... -stone 0.1 [-stone-height 0.04] [-stone-shape sphere|box] [-speeds 0.3,1] [-wheel-mass 0.9]
    [-stone-mode ray] [-stone-fixed] [-stone-trace x.csv]`, one stone 1 m ahead, stamped or met by rays, pressed into the soil
    unless `-stone-fixed`; the wheel is held at constant forward speed, free up and down; it logs how far the stone was pressed in).
    Fixed stone: at 0.3 m/s the hub rises the stone's height + the sinkage it had, no hop, peak force 2.5-3.5 x load; at 1 m/s
    it flies (sand: hub 106 mm up for a 35 mm stone, airborne 260 ms). That is the geometry: held at speed, a rigid wheel meeting
    a 4 cm step at 67 deg would leave at 2.4 m/s and fly ~28 cm. Pressed into sand: 34 mm, 75 ms, peak 4.5 x load instead of 6.3.
    Rays and stamping agree within ~10 % on the same stone; on a 90 mm stone (too tall to stamp) rays give 2.4 x load peak and
    5 ms airborne vs the grid's 4.2 x and 45 ms. Low, High and Ultra agree (10-17 mm pressed in, hub rise 28-41 mm).
    Use `-wheel-mass` = the real wheel (0.9 for chassis_2024): the rig's default 0.3 kg makes chassis_2024 bounce ~1 cm on flat sand.
  - *Limits:* stones are rigid footings: they sink straight down (no tilting, no rolling under the wheel while in the soil), a
    stone met by rays leaves no imprint round it, and a freed one leaves its dent but the soil it pushes along is not moved.
    Rills and vehicle ruts are not modelled as channels
    (they'd need a direction field in the relief shader): clay slopes only get high roughness. Shrubs and boulders stand on
    the plain terrain, so they can sit a few cm off the displaced surface. Shrubs (and grass clumps with colliders) are still PhysX: they stop the rover's frame (not its wheels); what that does to driving: `drive-physics.md`, "The frame on soil".
- **Shifted scene (since 2026-12-01):** the saved scene puts the C2 area at the Unity origin: Unity = site - (-600, 0, 590)
  (`UrcSiteBuilder.SiteShift`). "Site" coordinates (the builder's, these notes', `waypoints.csv` site_x / site_z) are metres from
  the centre of the square mile; `waypoints.csv` unity_x / unity_z and `--play-shots-at` are the scene's. **Why:** 850 m out,
  floats resolve ~0.06 mm: sub-mm-apart faces z-fought (the chassis_2026 fans and the top panel's seam flickered from frame to
  frame), keyboard keys jumped under a slow push (`claude/props.md`). Measured after: steady fans in 12-frame bursts, the J sweep
  clicks at 57.5 gf (was 36.9). The builder works in site coordinates with every root object moved back while it runs
  (`ToSiteFrame` / `ToUnityFrame`; also the in-place updaters); the StoneField's clear zones are the only stored world positions.
  GNSS is unchanged (relative to the rover start). Old scenes: `UrcSiteBuilder.ShiftSceneFromCommandLine` (in place, done once).
- **Made up:** the task layout (URC publishes targets at the competition), following the rules (which rule each item is for:
  `claude/urc-rules.md`): C2 + start gate on the real URC staging area (vehicle tracks in the photo), mission start on flat
  ground, static astronaut figure, rock pick hammer (the KEILEOHO prop, `claude/props.md`), drone pad, T1 on a clay ridge 420 m away (+16 m; 26-30 deg from most sides, 22 deg straight in from the
  south-west, 17 deg by the easiest winding route), T2 behind it without radio line of sight to the C2 mast. Equipment
  servicing props staged next to the C2 (the mock lander, a second hammer, AR post id 3; `claude/urc-rules.md`
  table; in-place update `UrcSiteBuilder.UpdateServicingFromCommandLine`, which also turns the C2 sign round on older scenes:
  it read mirrored from the front before 2026-12-01). Also rocks
  under ~1 m (see above). Change the constants at the top of the builder and rebuild.
  Points are in `Worlds/UrcSite/waypoints.csv` (sim GNSS and true coordinates).
- **Tasks (since 2026-12-06):** the scene holds AUTONOMY (default: everything above, nothing moved), ASTROBIOLOGY (own C2 at site
  (-325, -105), 0.5 km boundary staked) and, since 2026-12-07, SERVICING (the autonomy C2, nothing shifted; the lander at site (-610, 498):
  `claude/servicing.md`). `TaskSite` picks one at load, switches each task's objects, moves the rovers / astronaut /
  camera to its start, and re-centres the world on its C2 (same float-precision reason as the saved shift). `claude/astrobiology.md`.
- **Rovers:** `chassis_24` (active) and a mini_rover (inactive: same topics) start behind the gate. Their `LocationStuff`
  origin is the real position of that spot, so `/gps/fix` reports real URC coordinates (flat-earth from the start: < 1.5 m off
  the true grid inside the task area). The rovers, camera and anything else outside `Generated World` survive a rebuild.
- **Data pipeline** (only to change the area or the rules; outputs are committed): `python3 -s tools/urc_site/fetch_data.py
  <raw dir>` downloads the DEM (USGS ImageServer) and imagery (Planetary Computer; the USGS NAIP server timed out), then
  `python3 -s tools/urc_site/process_data.py <raw dir>` (~30 s) writes `Worlds/UrcSite/Source`. `-s` because a pip numpy 2 in
  `~/.local` breaks the system OpenCV. Then rebuild the world.
- **Sizes:** generated assets 31 MB, scene 17 MB (5,000 boulder instances), source 24 MB. Splat maps are 2 m per texel because
  terrain assets are stored as text. A rebuild changes GUIDs: commit rebuilds sparingly.
- **Not done:** cliffs are as smooth as a 1 m DEM makes them (no overhangs); soil has not been checked against the ground.
  Rules-related gaps (astronaut doesn't move or take commands, no LED, other missions' scenes): `claude/urc-rules.md`.
