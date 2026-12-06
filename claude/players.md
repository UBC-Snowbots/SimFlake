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

## Releases and updates (2026-12-05)

- **Make a release:** `tools/release.sh vX.Y.Z` builds Linux, Windows and macOS into `Builds/Release/vX.Y.Z` with that version
  and zips them as `SimFlake-vX.Y.Z-{linux,windows,macos}.zip`; `tools/release.sh vX.Y.Z --publish` also creates the GitHub
  release (tag on HEAD, needs `gh` logged in, the tree clean and the commit pushed). Versions start with "v" and must grow
  (compared number by number).
- **The version in a build:** `-simflake-version vX.Y.Z` (editor build methods; `build_players.sh --version`) writes
  `StreamingAssets/simflake-version.txt` into the built player after the build (not `-version`: that is the Unity editor's own flag,
  it prints the editor version and quits; and not `PlayerSettings.bundleVersion`: setting it makes Unity re-save
  ProjectSettings.asset). No file = a development build ("dev").
- **In-game updates** (`Tools/Updater.cs`): on the title page a player asks
  `https://api.github.com/repos/UBC-Snowbots/SimFlake/releases/latest` once (the repo is public: no login). A newer release shows
  UPDATE: SimFlake vX is out, UPDATE AND RESTART, WHAT'S NEW. Install: download the release's zip for this platform to the temp
  folder, unpack it (our own zip reader: Unix modes and symlinks kept for the script) into `<install>/.simflake-update`, write a
  script that waits for this player to quit, deletes the player's own files (executable, `_Data`, Unity runtime files; the
  `.app` on macOS; nothing else in the folder), copies the new ones in, restores x bits and symlinks, deletes the download and
  itself and starts the new player with the same arguments (log: `<temp>/update.log`). Development builds only show the
  release (no button); a folder we can't write (e.g. installed as root) says so and links the release page.
  Flags: `--no-update-check`, `--update-url <json>` (another releases/latest answer: tests), `--update-now` (check and install
  at start, no title page).
- **Tested 2026-12-05 (Linux):** a v0.0.1 release build with `--update-url` pointing at a local `latest.json` + a v0.0.2 zip:
  it downloaded 398 MB, swapped itself and came back as v0.0.2 (same arguments), staging folder and zip gone. The title's UPDATE
  box checked in a picture. Windows (`.cmd` with robocopy) and macOS (`.app` swap, `xattr -cr`, `open`) scripts: written, not run.
