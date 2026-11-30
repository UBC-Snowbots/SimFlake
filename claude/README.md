# Notes

Topic notes (rules, references) and one file per investigated issue (what happened, the cause, how it was measured, what was
fixed, and what is still open). `CLAUDE.md` keeps a one-line pointer to each. Add new ones here rather than growing `CLAUDE.md`.
`cake/` is not indexed here: only open it when the user explicitly asks for it.

| File | Topic |
|---|---|
| [rosbridge-camera-starvation.md](rosbridge-camera-starvation.md) | Turning over `/cmd_vel` did nothing: fast commands starved by the camera stream in a shared rosbridge (fixed 2026-11-23); also joystick-rate floods causing "phantom" driving (2026-11-25) |
| [sound-model.md](sound-model.md) | The sound model in detail: signal path and limiter, synth engine, every source's physics and constants, spec values, tools and metrics, three rounds of team feedback (deep fried, fizz, crackle, glorpy arm, loud turns) and what fixed them, open issues (hardpack crackle, mini rover pitch) |
| [TODO.md](TODO.md) | Wanted next, with what exists to build on: character creation scene (with saving), sound (tyres, motors, footsteps), astronaut lie-down pose, more task worlds |
| [urc-rules.md](urc-rules.md) | URC 2027 rules: where the PDF is, summary of all missions, the astronaut sub-mission (Follow/Stay/Fetch/Come/Give, the four command methods and their points), what UrcAutonomySite models, notes for a playable astronaut |
| [perf-plan.md](perf-plan.md) | Performance: the URC site is main-thread bound; findings (shrubs/boulders without LOD, non-instanced soil terrain, cameras, arm hulls), what is done, what is left |
