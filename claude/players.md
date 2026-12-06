# Windows and macOS players

Moved out of `CLAUDE.md` (2026-11-30). A "see X" refers to the note on X in `claude/` (index: `claude/README.md`) or to a section of `CLAUDE.md`.

Built on Linux (cross-compiled, Mono): `tools/build_players.sh [--no-zip] [--out dir]` (all three + zips, ~2-4 min), or
`SimFlakeTools.BuildWindows` / `BuildMac` (same `-scenes` / `-out` as `BuildLinux`), `BuildAll -out-dir <dir>`, menu `SimFlake > Build ... Player`.
Needs the editor modules `windows-mono` and `mac-mono` (installed on this laptop with `unity install-modules --editor-version 2022.3.62f3
-m windows-mono mac-mono --child-modules --accept-eula`). Windows = x64, D3D11. macOS = Universal (Intel + Apple Silicon, set by reflection
in `SetMacUniversal` so the editor compiles without the Mac module), Metal, ad-hoc signed by Unity, not notarized (`xattr -cr`).
- Builds and shaders compile clean (no D3D11 / Metal errors, only third-party shader warnings). **Not run on real hardware yet.**
- ROS processes are Linux only: `RosProcess.Supported` (Linux editor/player). Elsewhere the rosbridge auto-launch logs one warning with
  `RosProcess.UnsupportedHint` (run rosbridge on Linux / WSL2 / Docker, `--rosbridge-url`), the ROS tab's node buttons say so,
  and cameras use the main rosbridge connection (no 9091 streams server). README "Windows and macOS" is the user guide.
- `SimMenu.FixDownscaledFullscreen` is Linux players only.
- Not checked on Windows / macOS: camera readback orientation (see Gotchas), `persistentDataPath` saves (should just work), the
  tessellated soil shader on Metal, performance.
- A multiplayer host hands its own player to newcomers at `http://<host>:9400/` (zipped on demand), and any zips from
  `tools/build_players.sh` put in a `downloads` folder next to the player: see `claude/multiplayer.md` (phase 4).
