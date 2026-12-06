#!/usr/bin/env bash
# Builds the SimFlake launcher (launcher/: its own small Unity project; see claude/players.md "Launcher") for Linux, Windows and
# macOS and zips each as SimFlake-Launcher-<os>.zip (one top folder, SimFlake/), plus launcher-version.txt (Launcher.Version):
#   tools/build_launcher.sh [--out <dir>]     (default Builds/Launcher)
# tools/release.sh runs this and uploads the zips with every release, so
# https://github.com/UBC-Snowbots/SimFlake/releases/latest/download/SimFlake-Launcher-<os>.zip always works.
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=Builds/Launcher
[ "${1:-}" = --out ] && OUT=$2
U=${UNITY:-$HOME/Unity/Hub/Editor/$(sed -n 's/m_EditorVersion: //p' launcher/ProjectSettings/ProjectVersion.txt)/Editor/Unity}
OUT=$(realpath -m "$OUT"); mkdir -p "$OUT"
cmp -s launcher/Assets/Scripts/ZipReader.cs rover_sim/Assets/Scripts/Tools/ZipReader.cs \
  || { echo "launcher/Assets/Scripts/ZipReader.cs and rover_sim/Assets/Scripts/Tools/ZipReader.cs differ: keep them identical" >&2; exit 1; }
LOG="$OUT/build.log"
echo "building the launcher -> $OUT (log: $LOG)"
if ! "$U" -batchmode -nographics -projectPath launcher -executeMethod LauncherBuild.BuildAll -out-dir "$OUT/build" -logFile "$LOG" >/dev/null 2>&1; then
  grep -E 'error CS|\[Launcher\]' "$LOG" | tail -20 >&2; echo "launcher build failed, see $LOG" >&2; exit 1
fi
grep -E '\[Launcher\] Build ' "$LOG"
sed -n 's/.*public const int Version = \([0-9]*\);.*/\1/p' launcher/Assets/Scripts/Launcher.cs > "$OUT/launcher-version.txt"
for p in Linux:linux Windows:windows macOS:macos; do
  dir=${p%%:*}; name=SimFlake-Launcher-${p##*:}.zip
  stage="$OUT/stage/$dir/SimFlake"; rm -rf "$OUT/stage/$dir"; mkdir -p "$stage"
  cp -a "$OUT/build/$dir/." "$stage/"
  rm -rf "$stage"/*_BurstDebugInformation_DoNotShip "$stage"/*_BackUpThisFolder_ButDontShipItWithYourGame
  cp launcher/README.txt "$stage/README.txt"
  rm -f "$OUT/$name"
  (cd "$OUT/stage/$dir" && zip -qry "$OUT/$name" SimFlake)
  echo "$OUT/$name  $(du -h "$OUT/$name" | cut -f1)"
done
rm -rf "$OUT/stage"
