# Notes

Topic notes (rules, references) and one file per investigated issue (what happened, the cause, how it was measured, what was
fixed, and what is still open). `CLAUDE.md` keeps a short overview and a pointer to each. Add new ones here rather than growing `CLAUDE.md`.
`cake/` is not indexed here: only open it when the user explicitly asks for it.

| File | Topic |
|---|---|
| [rosbridge-camera-starvation.md](rosbridge-camera-starvation.md) | Turning over `/cmd_vel` did nothing: fast commands starved by the camera stream in a shared rosbridge (fixed 2026-11-23); also joystick-rate floods causing "phantom" driving (2026-11-25) |
| [sound-model.md](sound-model.md) | The sound model in detail: signal path and limiter, synth engine, every source's physics and constants, spec values, tools and metrics, three rounds of team feedback (deep fried, fizz, crackle, glorpy arm, loud turns) and what fixed them, open issues (hardpack crackle, mini rover pitch) |
| [TODO.md](TODO.md) | Wanted next, with what exists to build on: character creation scene (with saving), sound (tyres, motors, footsteps), astronaut lie-down pose, more task worlds |
| [urc-rules.md](urc-rules.md) | URC 2027 rules: where the PDF is, summary of all missions, the astronaut sub-mission (Follow/Stay/Fetch/Come/Give, the four command methods and their points), what UrcAutonomySite models, notes for a playable astronaut |
| [urc-interactables.md](urc-interactables.md) | To-do list of every URC 2027 course object the rover interacts with (lander, delivery objects, AR posts, hammer, ...), per mission: what the rules, figures and Q&A say, how much detail, what the sim has |
| [props.md](props.md) | Interactable props: the Redragon K552 keyboard (switch physics, Outemu Blue force curve, sound, legends, LMB press, `--keyboard-test`), the KEILEOHO rock pick hammer (mass from shape, hulls, impacts and modes, `/sim/hammer/*`, `--hammer-test`), ArUco tags, the tubular locks and key (`--lander-test`), the placeholder mock lander with its valve, buttons, switches and knobs (`/sim/lander/*`), the Warehouse world |
| [perf-plan.md](perf-plan.md) | Performance: the URC site is main-thread bound; findings (shrubs/boulders without LOD, non-instanced soil terrain, cameras, arm hulls), what is done, what is left |
| [ros.md](ros.md) | The ROS link in full: rosbridge launch and environment, why rosbridge, bandwidth, every topic's exact contract |
| [robots.md](robots.md) | Scenes list, rover prefabs (chassis_2024, mini_rover and chassis_2026 builders: zero pose, rocker differential, looks, hulls, estimates), adding a robot, importing URDFs |
| [worlds.md](worlds.md) | ChassisPlayground features, procedural sky / time of day / weather (`SkyEnvironment`), BadlandsTraversal builder |
| [astrobiology.md](astrobiology.md) | The ASTROBIOLOGY task (rules 1.b, Q&A, where URC holds it, our C2 and why, places worth a look, the NRCS soil survey of the site, TaskSite task switching, RoverFlake2's science contract, what's still to come) |
| [servicing.md](servicing.md) | The SERVICING task (rules 1.d, Q&A, the course we picked south of the autonomy C2, the lander, the working props with their sources, the friction gripper test) |
| [urc-site.md](urc-site.md) | UrcAutonomySite: real data pipeline, frame, soil map, ground relief, stones (size-frequency law, stamped into the soil, tyre rays, sinking, loose stones), ride measurements, limits |
| [title-screen.md](title-screen.md) | Title screen: scene builder, truck and props, menu, night lights, how START hands over to the world, test flags |
| [sim-menu.md](sim-menu.md) | Esc menu tabs, rover swap, ADVANCED tuning page, keyboard drive, cameras, `--sim-menu-shots`, local saves |
| [actors.md](actors.md) | Playable astronaut: Quaternius models and body types, CharacterLook, creator, controller and IK, suit camera, hotbar items, footprints, tests |
| [drive-physics.md](drive-physics.md) | Drivetrain model (DriveWheel, motor/wheel/ground specs), physics settings, tyre rays vs colliders, bench, masses, results, dead motors, start-up |
| [soil.md](soil.md) | Soil model (WheelSoilModel, SoilField, GroundSpecs, quality presets, rendering, numerics), results, and how it was built (iteration loop, mistakes not to repeat) |
| [arm.md](arm.md) | Arm: stepper model, gripper, collisions, breakage strengths, mounting on the rover, arm camera, tests |
| [arm-soil-plan.md](arm-soil-plan.md) | PLAN, phases 0 and 1 done: the arm and the objects it picks up move the soil (furrows, heaps, dents) and the soil pushes back; decisions, rules, forces, phases with checks; prototype `tools/soil/arm_soil_proto.py` |
| [chassis-breakage.md](chassis-breakage.md) | Wheels / bogies / rockers / mast coming off: load model, strengths, repair, measured peaks |
| [players.md](players.md) | Windows and macOS player builds from Linux; releases, the launcher, updates |
| [multiplayer.md](multiplayer.md) | Multiplayer: decisions (downloaded players, one host, own sync on LiteNetLib), where the host can run (gerald bench), how to host / join, protocol and sync, `--net-test`, results, phases 2-4 |
| [gotchas.md](gotchas.md) | Non-obvious traps found during the Jazzy migration and since |
| [testing.md](testing.md) | Full headless command reference: SimFlakeTools entry points, build, player, sim_check, bench, play-shots flags |
