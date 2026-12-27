# Checking your work: full command reference

Moved out of `CLAUDE.md` (2026-11-30); `CLAUDE.md` keeps the short version. Feature-specific test flags are in each note.

Other `-executeMethod` entry points in `SimFlakeTools`: `CheckMissingRefs` (opens every scene, logs missing scripts/prefabs
and broken references, exit 1 if any; run it after moving or deleting assets), `UpgradeScenes [-dryrun]` (scene migration), `ReportUnusedAssets` (see Housekeeping), and
`TestUrdfImport -urdf Assets/<copy>/x.urdf -prefab Assets/<copy>/x.prefab` (run it on a throwaway copy of a description
package without .meta files, then delete the copy).
```bash
U=~/Unity/Hub/Editor/2022.3.62f3/Editor/Unity     # the editor GUI must be closed (project lock)
$U -batchmode -nographics -projectPath rover_sim -executeMethod SimFlake.EditorTools.SimFlakeTools.SelfTest -logFile -   # compile + JSON/frames self-test
$U -batchmode -nographics -projectPath rover_sim -executeMethod SimFlake.EditorTools.SimFlakeTools.BuildLinux \
   -scenes Assets/Scenes/TaskWorlds/WaypointTask.unity -out /tmp/simbuild/rover_sim.x86_64 -logFile build.log
/tmp/simbuild/rover_sim.x86_64 -batchmode -nographics --rosbridge-url ws://127.0.0.1:9090 -logFile player.log &   # physics/sensors without a GPU window
python3 tools/sim_check.py --drive          # topic rates + drives the rover (cmd_vel at 20 Hz) and checks odom/GPS/IMU agree
                                             # (player needs --drive-input cmdvel, or --ros-run "ros2 run drive_control wheel_speed_node")
tools/drive_bench.sh                         # drivetrain test bench (no ROS), see Drive physics and Soil model
/tmp/simbuild/rover_sim.x86_64 -batchmode -nographics --audio-record <dir>   # sound model: wavs + dB per part (see Sound model)
/tmp/simbuild/rover_sim.x86_64 -batchmode --play-shots <dir> [--play-shots-drive 1.0] [--play-shots-seconds 12] \
   [--play-shots-at x,z] [--play-shots-heading 135] [--play-shots-trace x.csv --play-shots-trace-dt 0.005]   # any scene in Play (needs graphics): the rover drives straight, the log
                                             # gets speed made good + ride roughness, <dir> gets pictures (Tools/PlayShots.cs):
                                             # 0a-0c = close-ups of the rover before it drives, then the drive and terrain views
                                             # --play-shots-manoeuvres: drive as with the arrow keys instead (ahead, point turns, arcs, back, Shift, stop;
                                             #   34 s), each piece logged with what the rover made of it ("STUCK" under 40 %); the trace then also has every
                                             #   PhysX contact of the rover's links (Tools/ContactLog.cs: other collider, force, height of terrain and soil there)
                                             # --play-shots-no-tree-colliders: the terrains' shrubs without colliders (A/B)
```
Any player run takes `--world <Scene>` and, for a world with several tasks, `--task <id>` (URC site: `autonomy` (default),
`astrobiology` or `servicing`; the scene is re-centred on that task's C2, so `--play-shots-at` is in its frame: `claude/astrobiology.md`;
servicing shares the autonomy C2, so its frame is the autonomy one: `claude/servicing.md`).
SimMenu picture tests (`--shotgun-shots`, `--gun-anim-shots`, `--actor-shots`, ...) in `-batchmode` with graphics (no `-nographics`) save camera-only
pictures (no menus or HUD: IMGUI needs a window), 640x480, on the GPU at full speed; windowed runs keep the menus. A nested X server
(Xephyr, software GL, ~1 fps) is too slow for tests with timing checks (the Konami code's 1.5 s key gap fails there).
For automated tests, use an isolated ROS graph so you don't publish onto the team's domain:
`ROS_DOMAIN_ID=199 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, start rosbridge yourself on a spare port, and pass `--rosbridge-url`.

Staged photo of the servicing props (rover + arm holding the hammer, astronaut with the command device; `claude/props.md`):
`<player> --world UrcAutonomySite --rover chassis2026 --rover-config arm --servicing-photo` (interactive) or `-batchmode ... --servicing-photo-shots <dir>`
(pictures + 30-frame bursts to spot flicker; montage them with ImageMagick).

Soil moved by tools (gripper fingers), no PhysX, ~20 s: `$U -batchmode -nographics -releaseCodeOptimization -projectPath rover_sim -executeMethod SimFlake.EditorTools.ToolRig.RunFromCommandLine -logFile rig.log`
(table + PASS/FAIL in the log, exit code; `claude/arm-soil-plan.md`).

The rover's own arm in the soil, with pictures (~90 s; print, furrow, pick-up, soil quality, the hammer picked up, FIX ARM, broken finger; PASS/FAIL, exit code; works in any world with soil, `-nographics` = numbers only):
`rover_sim.x86_64 -batchmode --world SoilYard --rover chassis2026 --rover-config arm --rosbridge-url ws://192.0.2.1:9 --arm-soil <dir> --arm-soil-at -24,-26` (x = -24 sand, -12 hardpack, 0 bentonite, 12 gravel;
`--world UrcAutonomySite` without `--arm-soil-at`; `--arm-soil-film 10` = that many pictures a second of all of it). `Tools/MountedRig.cs` moves a mounted arm by pad position for other tests; ask its `Plan` first what is in reach
(pads straight down: ~0.55-0.75 m ahead of the arm's base).
How the soil pushes back on the gripper (`Tools/SoilPushChecks.cs`: depth at 60 N, held, pulled out, dragged, closed in it, breakage) is checked there and, with cleaner numbers, on the arm rig (~2 min):
`rover_sim.x86_64 -batchmode -nographics --world UrcAutonomySite --task servicing --rosbridge-url ws://192.0.2.1:9 --servicing-test <dir> --servicing-rig arm --servicing-only soil,soildrag,soilgrip [--arm-strength 1]`
(`--arm-strength 1` = the real motors). Both take `--soil-csv <file>` (forces, limits and depth of every part, every physics step) and `--no-soil-push` (to compare).
**Objects in the soil** (`Tools/SoilPropChecks.cs`), the same command with `--servicing-only soilrest` (hammer, tube, key and cache set down and dropped on every soil, close together, soil quality switched under them; ~1.5 min)
or `soilpick` (the arm rig picks the hammer up off wash sand, bentonite and hardpack; with graphics, pictures of each step). The rover's own arm picks it up at the end of `--arm-soil`, the astronaut watching (`*_hammer_all*.jpg`).
`--no-soil-props` = on the terrain's collider as before. `--no-soil-grains` = no loose grains (the `[grains]` log line: thrown / taken / put back / ms). `--arm-soil-toggle` switches Esc > SOIL "ARM AND PROPS MOVE SOIL" off and on with the gripper pressed in
(fails if the hand moves > 4 mm, or > 1 mm in one physics step). Multiplayer: `--arm-soil-net` (host) with `--net-test-soil <host dir>` (client), `multiplayer.md`. These runs can end in two or three different ways, depending on which physics step they start in: run a new check five times or more at once, not once.

Perf bench breakdown: `--perf-bench-configs baseline,soil_high,soil_ultra` runs only those configs. In a development player
(`BuildLinux -development`) the bench also logs Unity's profiler markers per config (PhysX simulate, FixedBehaviourUpdate, contact
reports, Camera.Render, ...) in ms/frame, and in any player the awake rigidbodies grouped by component (`claude/perf-plan.md`).

Props: `<player> -batchmode --world Warehouse --rosbridge-url ws://192.0.2.1:9 --keyboard-test <dir>` (keyboard physics, typing, force
curve, sound, pictures; PASS/FAIL, see `claude/props.md`). Hammer: same with `--hammer-test <dir>` (mass, hulls, drops, friction,
Lifted, pinch-lift, sound; `--world UrcAutonomySite` tests it on the site's terrain). Servicing props worked by a friction gripper:
`--servicing-test <dir>` (`servicing.md`; with the arm: `--servicing-rig arm [--arm-strength 1]`). Mock lander: same with `--lander-test <dir>`
(locks and key, buttons, toggle switches, selector, knob, valve; pictures `lander_*.jpg` without -nographics).

Multiplayer: a host with `--net-host --net-test-drive 1 [--net-test-swap 8] --net-test-log host.csv --net-quit-when-empty`, a client with
`--net-join <addr> --net-test <dir> [--net-test-walk | --net-test-chase] [--net-test-astronauts N]` (PASS/FAIL, pictures with graphics),
host `--net-test-host-shots <dir>`, `tools/net_compare.py [--own own.csv]`, `--net-discover`; phase 3: client `--net-test-props`,
`--net-test-client-drive`, host `--net-test-break`, `--net-test-kick`, `--net-allow-drive`, both `--net-test-mute`; phase 4: `--net-test-chat`,
`--net-test-expect-chat`, host `--net-test-kick-player name:s`, client `--net-test-expect-kick`, both `--net-test-traffic <s>` (bandwidth by message), `--net-sim-loss <pct>`, `--net-sim-outage <s>:<s>`, windowed `--net-menu-shot <dir>` (link diagnostics); phase 5: client `--net-test-gun`,
`--net-test-expect-death`: `claude/multiplayer.md`. Real key presses (chat, menus) in a nested X server: `tools/xkeys.py`, Xephyr
(`claude/multiplayer.md`, Testing). Updater: `--update-url`, `--update-now` (`claude/players.md`).

Driving on the URC site (2026-12-21, `drive-physics.md` "The frame on soil"): `--play-shots-manoeuvres` at 18 spots up to 150 m round the C2 (`--play-shots-at x,z
--play-shots-heading h`), with and without `--no-rover-ground`; count "STUCK" pieces and the trace's contacts by height over the terrain (under 15 cm = ground, over = a shrub).
`--arm-start-pose a,b,c,d,e,f` (deg) starts a mounted arm elsewhere. `--no-burst` = the soil tools' loops as plain C#.

## Pictures and numbers of how things move (2026-12-27)

- `--motion-test <dir> [--motion-only a,b]`: how things move, frame by frame at a fixed 1/60 s, numbers in the log (`[motion]`), pictures and CSV in the dir. `follow`, `switch`
  work with `-batchmode` (graphics needed); `menu`, `title` (title scene), `fx` (sparks, dust, smoke, fire), `dust` (wheels), `load` need a window; `net` = what a client shows of a known motion.
- Windowed runs without a window on the desktop: Xephyr with `-parent <id of a window never mapped>`, the player with `-force-vulkan`,
  `VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/radeon_icd.json MESA_VK_WSI_DEBUG=sw` (GPU speed; Xephyr's own GL is software) and its own `XDG_CONFIG_HOME` (the real prefs stay untouched).
- `--loco-shots` (the gait), `--hands-anim` (items, poses, hands), `--gun-motion` (guns): contact sheets, a CSV and numbers per movement; `claude/actors.md`. Run them for both bodies
  (`--loco-body`, `--hands-anim-body`, `--gun-motion-body` with `Feminine`).
- `--astro-audio`, `--astro-live` / `tools/audio/live.sh`, `--audio-record`, the rig: `claude/sound-model.md`, section 6. **`PULSE_SINK` doesn't keep a test quiet.**
- **`--world` and `--rover` are read by the title screen only.** In a player built without TitleScreen as its first scene they are silently ignored and the first scene of `-scenes` runs
  (chassis tests "passed on three rovers" that were all chassis_2024).
- `--parkour-shots` runs at a fixed 60 fps frame time (at the real one it failed on a loaded machine).
