#!/usr/bin/env bash
# Builds the SimFlake player for Linux, Windows and macOS (scenes from Build Settings: title screen + all worlds) and packs
# each into a zip that can be handed out:
#   tools/build_players.sh [--no-zip] [--out <dir>] [--version vX.Y.Z]   (default dir: Builds/Players)
# --version makes release builds (the in-game updater compares it with GitHub's latest release; zips SimFlake-vX.Y.Z-*.zip):
# use tools/release.sh for a release.
# -> <dir>/Linux/rover_sim.x86_64, <dir>/Windows/SimFlake.exe, <dir>/macOS/SimFlake.app
#    <dir>/SimFlake-<commit or version>-{linux,windows,macos}.zip
# Needs the editor's Windows and Mac Build Support (Mono) modules (Unity Hub > Installs > Add modules, or
# `unity install-modules --editor-version <ver> -m windows-mono mac-mono`). The Unity editor must be closed (project lock).
# ~3-4 min. The macOS app is unsigned (Intel + Apple Silicon): see README "Windows and macOS".
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=Builds/Players; ZIP=1; VERSION=
while [ $# -gt 0 ]; do
  case "$1" in
    --no-zip) ZIP=0 ;;
    --out) OUT="$2"; shift ;;
    --version) VERSION="$2"; shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
U=${UNITY:-$HOME/Unity/Hub/Editor/$(sed -n 's/m_EditorVersion: //p' rover_sim/ProjectSettings/ProjectVersion.txt)/Editor/Unity}
OUT=$(realpath -m "$OUT")
mkdir -p "$OUT"
LOG="$OUT/build.log"
echo "building Linux, Windows, macOS -> $OUT (log: $LOG)"
if ! "$U" -batchmode -nographics -projectPath rover_sim -executeMethod SimFlake.EditorTools.SimFlakeTools.BuildAll \
     -out-dir "$OUT" ${VERSION:+-simflake-version "$VERSION"} -logFile "$LOG" >/dev/null 2>&1; then
  grep -E 'error CS|\[SimFlake\]' "$LOG" | tail -20 >&2
  echo "build failed, see $LOG" >&2; exit 1
fi
grep -E '\[SimFlake\] Build ' "$LOG"
[ "$ZIP" = 1 ] || exit 0

TAG=${VERSION:-$(git rev-parse --short HEAD)$(git diff --quiet HEAD -- rover_sim/Assets rover_sim/ProjectSettings || echo -dirty)}
for p in Linux:linux Windows:windows macOS:macos; do
  dir=${p%%:*}; name=SimFlake-$TAG-${p##*:}.zip
  rm -f "$OUT/$name"
  # zip keeps the Unix permissions (the macOS and Linux executables need their x bit) and -y keeps the app's symlinks
  (cd "$OUT/$dir" && zip -qry "$OUT/$name" . -x '*_BurstDebugInformation_DoNotShip*' '*_BackUpThisFolder_ButDontShipItWithYourGame*')
  echo "$OUT/$name  $(du -h "$OUT/$name" | cut -f1)"
done
