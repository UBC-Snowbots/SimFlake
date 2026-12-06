#!/usr/bin/env bash
# Makes a SimFlake release (see claude/players.md, "Releases, launcher and updates"):
#   tools/release.sh vX.Y.Z            builds the game for Linux, Windows and macOS with that version, and the launcher, into
#                                      Builds/Release/vX.Y.Z
#   tools/release.sh vX.Y.Z --publish  then creates the GitHub release vX.Y.Z (tag on the current commit) with:
#     SimFlake-vX.Y.Z-{linux,windows,macos}.zip   the game (what the launcher and the in-game updater install)
#     SimFlake-Launcher-{linux,windows,macos}.zip what people download once (stable link: releases/latest/download/<name>)
#     launcher-version.txt                         Launcher.Version: older launchers update themselves to this one
# Versions must start with "v" and grow (v0.5.0 < v0.5.1 < v0.6.0): the launcher and the game compare their numbers. The
# working tree must be clean and the commit pushed (the tag points at it). Publishing needs the GitHub CLI logged in.
set -euo pipefail
cd "$(dirname "$0")/.."
V=${1:-}; PUBLISH=${2:-}
[[ "$V" =~ ^v[0-9]+(\.[0-9]+)*$ ]] || { echo "usage: tools/release.sh vX.Y.Z [--publish]" >&2; exit 2; }
git diff --quiet HEAD || { echo "commit your changes first (the release is built from HEAD)" >&2; exit 1; }
OUT=Builds/Release/$V
HEAD=$(git rev-parse HEAD)
ASSETS=("$OUT"/SimFlake-"$V"-{linux,windows,macos}.zip "$OUT"/SimFlake-Launcher-{linux,windows,macos}.zip "$OUT"/launcher-version.txt)
# built already from this commit (e.g. built, then pushed, then --publish): reuse the zips
if [ "$(cat "$OUT/commit.txt" 2>/dev/null)" = "$HEAD" ] && ls "${ASSETS[@]}" >/dev/null 2>&1; then
  echo "reusing the zips built from $HEAD in $OUT"
else
  rm -f "$OUT/commit.txt"
  tools/build_players.sh --out "$OUT" --version "$V"
  tools/build_launcher.sh --out "$OUT/launcher"
  cp "$OUT"/launcher/SimFlake-Launcher-*.zip "$OUT"/launcher/launcher-version.txt "$OUT"/
  echo "$HEAD" > "$OUT/commit.txt"
fi
ls -la "${ASSETS[@]}"
if [ "$PUBLISH" = "--publish" ]; then
  git branch -r --contains "$HEAD" | grep -q . || { echo "push this commit first (the release's tag points at it)" >&2; exit 1; }
  NOTES="**New here?** Download the launcher for your computer once, unzip it and start SimFlake from it; it installs this
version and every later one (UPDATE on the title page hands over to it):
[Linux](https://github.com/UBC-Snowbots/SimFlake/releases/latest/download/SimFlake-Launcher-linux.zip) ·
[Windows](https://github.com/UBC-Snowbots/SimFlake/releases/latest/download/SimFlake-Launcher-windows.zip) ·
[macOS](https://github.com/UBC-Snowbots/SimFlake/releases/latest/download/SimFlake-Launcher-macos.zip)
(README.txt inside says how to start it; macOS: \`xattr -cr SimFlake.app\` once). The \`SimFlake-$V-*.zip\` files are the game
itself, for the launcher."
  gh release create "$V" "${ASSETS[@]}" --target "$HEAD" --title "SimFlake $V" --notes "$NOTES" --generate-notes
else
  echo "built. To publish: tools/release.sh $V --publish"
fi
