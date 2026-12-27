# Title screen

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

`Scenes/TitleScreen` is build index 0 (Build Settings: the title, then UrcAutonomySite, ChassisPlayground, BadlandsTraversal,
WaypointTask, SoilYard, Warehouse, ArmScene, SampleScene; `TitleScreenBuilder.Worlds`; world builders call `ApplyBuildSettings`). The rover waits in the bed of a pickup at a desert
staging area at sunset, tailgate down (waiting for task setup), with a pop-up canopy, table, laptop, cones, cooler.
- `Editor/TitleScreenBuilder.cs` (`SimFlake > World Generation > Build Title Screen`, or `-executeMethod
  SimFlake.EditorTools.TitleScreenBuilder.BuildFromCommandLine`, ~10 s): scene (ground with the URC hardpack texture, desert mesa
  sky via `SkyBuilder.Desert`, camera framing), materials as assets in `Worlds/TitleScreen/Materials` (rewritten from
  `TitleScreen.Specs` on every build), and the project's Build Settings. Framing constants at the bottom of the builder.
- `Tools/TitleScreen.cs` (in the scene) builds the truck (`Environment/PickupTruck.cs`: the team's deep blue Chevy Colorado,
  crew cab short box, from its size and shape with no badges and a made-up BC plate "SNOWBOT": extruded side profile with wheel
  arches, open bed with wheel wells, tailgate down on cables, chrome step bumper, hitch receiver, third brake light; visual only, no colliders) and props at run time,
  including the team's comms station ("death ray", from a field camp photo: white 620 mm dish on an aluminium speaker-stand
  tripod with the grey radio enclosure on its pole, a black antenna stand with an omni, battery case, orange extension cord;
  `TitleScreen.CommsSpot` / `MastSpot`, between the menu panel and the cab) and scenery (`BuildScenery`: `UrcSiteProps` shrubs out to
  150 m, pebbles in three colours over the ground in view (only those >= ~4 px), cobbles, a few boulders; seeded, merged into one mesh
  per material, ~730k vertices; materials `Shrub`, `Stone_*` made by the builder),
  on ground shaped by `TitleScreen.GroundHeight` (truck space): flat in the camp ellipse, gently rolling outside it, a terraced, gullied
  badlands mound ~90 m behind the truck (like the one behind the team's camp) and further ridges (`Mound`). The scene file keeps a flat
  plane; `BuildGround` swaps its mesh at run time (800 m grid, 0.4 m spacing in the middle, ~7 m at the fogged edge),
  and shows a still copy of the chosen catalog rover in the bed (its meshes only: no physics, scripts or ROS; renderers on
  cameras and text are left out), facing out over the tailgate. The camera sways a few degrees, leans after the mouse, and settles in from further back at start-up. Clicking the rover takes
it in on an arc (bearing, height angle and distance eased; can be turned back half way). A rover picked there is set down in the bed from 14 cm, one end first, and
the truck gives on its springs (1.4 Hz, damping 0.28, ESTIMATES); at rest everything stands where the builder put it. TIME OF DAY changes over 1.5 s
(`SkyEnvironment.Blend`: sun sets, moon rises) and the lamps come on one after the other. `TitleScreen.Settle()` ends all of it at once (tests).
- **UPDATE** (top of the page, only when GitHub has a newer release; `Tools/Updater.cs`, `claude/players.md`): UPDATE AND
  RESTART, WHAT'S NEW.
- The menu is SimMenu's title page (`Tools/SimMenuTitle.cs`, same look as the Esc menu; Esc menu, keyboard drive and camera
  keys are off there). Decluttered 2026-12-05 (the user's call): the main page has one WORLD row (the chosen world; a click opens
  the SELECT WORLD window beside the panel: every scene in the build but the title, with blurbs; default UrcAutonomySite, shown as URC SITE (MDRS)), a
  TASK row under it for a world with several tasks (`TaskSite.Catalog`: AUTONOMY / ASTROBIOLOGY / SERVICING on the URC site, with the task's blurb;
  START sets `TaskSite.Pending`, `claude/astrobiology.md`, `claude/servicing.md`), one
  ROVER row (kind and what it carries), TIME OF DAY, and MULTIPLAYER folded away (the button under START opens it; open while
  in a session). **Click the rover in the truck** (a "CONFIGURE ROVER" tip by the mouse while it is on the rover's box,
  `TitleScreen.MouseOverRover`) or the ROVER row: the panel becomes the rover page (BACK or Esc returns) and the camera moves in
  close (`TitleScreen.FocusRover`): ROVER (catalog with blurbs; **default CHASSIS 2026**, `TitleScreen.DefaultRover`),
  CONFIGURATION (NONE / ARM / ROVER LAB, like the Esc menu's: what the rover can't carry is greyed out, the rover lab isn't
  modelled yet; the arm shows on the rover in the truck). TIME OF DAY (random at start-up or
  `--time-of-day`, then kept for the session; `TitleScreen.ChosenTime`, live on the title; START hands it to the world through
  `SkyEnvironment.Pending`, which the world's sky takes in Awake; WaypointTask and SampleScene have no sky), MULTIPLAYER (host, LAN host list, join by address:
  `claude/multiplayer.md`; while hosting START says START FOR EVERYONE, a client waits for the host instead), START (or Enter), QUIT.
  At night the truck's headlights, taillights, cab cargo lamp and bed-rail LED strips, a work light on a stand behind the tailgate
  (aimed at the rover) and a lantern under the canopy come on (`BuildNightLights`; lamp materials are runtime copies).
  START loads the world in the follow camera and `PendingRoverSwap` swaps the world's rover for the chosen kind a frame after it
  loads (so its GPS frame carries over: real URC coordinates on the site), then mounts the configuration (`RoverPayload.Apply`). Worlds opened directly in the editor keep their own rover.
- Skipped in automated runs: `-batchmode` or any test flag (`--play-shots`, `--audio-record`, `--sim-menu-shots`, ...) loads the
  first world (or `--audio-scene`), `--world <Scene> [--rover chassis2026|chassis2024|mini]` loads that world. Tools that start
  themselves on the first scene (PlayShots, AudioRecorder, ArmTestRunner) wait for the world (`TitleScreen.DeferIfTitle`) and
  for the rover swap. The Esc menu's world list includes TitleScreen (back to the title).
- Pictures + a start test: `<player> -screen-fullscreen 0 -screen-width 1600 -screen-height 900 --title-shots <dir>` (windowed;
  in a nested X server (`Xephyr`, see `claude/multiplayer.md`) it runs at a few fps but the pictures come): the title, the world
  window (`title_worlds`), the multiplayer section, the tip over the rover and its page after a click (`title_rover_hover`,
  `title_rover_page`; log `[TitleShots] mouse on the rover: True, page after the click: Rover`), each rover in the truck, each time of day (`title_time_*.png`), then START into the first world at night (log
  `[TitleShots] started ..., rover ..., time of day Night (picked Night)`).
