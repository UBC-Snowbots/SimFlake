#!/usr/bin/env bash
# Makes a SimFlake release that players' copies update to (title page > UPDATE AND RESTART; see claude/players.md):
#   tools/release.sh vX.Y.Z            builds Linux, Windows and macOS with that version into Builds/Release/vX.Y.Z and zips them
#   tools/release.sh vX.Y.Z --publish  then creates the GitHub release vX.Y.Z (tag on the current commit) with the three zips
# Versions must start with "v" and grow (v0.5.0 < v0.5.1 < v0.6.0): the updater compares their numbers. The working tree must
# be clean and the commit pushed (the tag points at it). Publishing needs the GitHub CLI logged in (gh auth status).
set -euo pipefail
cd "$(dirname "$0")/.."
V=${1:-}; PUBLISH=${2:-}
[[ "$V" =~ ^v[0-9]+(\.[0-9]+)*$ ]] || { echo "usage: tools/release.sh vX.Y.Z [--publish]" >&2; exit 2; }
git diff --quiet HEAD || { echo "commit your changes first (the release is built from HEAD)" >&2; exit 1; }
OUT=Builds/Release/$V
HEAD=$(git rev-parse HEAD)
# built already from this commit (e.g. built, then pushed, then --publish): reuse the zips
if [ "$(cat "$OUT/commit.txt" 2>/dev/null)" = "$HEAD" ] && ls "$OUT"/SimFlake-"$V"-{linux,windows,macos}.zip >/dev/null 2>&1; then
  echo "reusing the zips built from $HEAD in $OUT"
else
  tools/build_players.sh --out "$OUT" --version "$V"
  echo "$HEAD" > "$OUT/commit.txt"
fi
ls -la "$OUT"/SimFlake-"$V"-*.zip
if [ "$PUBLISH" = "--publish" ]; then
  git branch -r --contains "$HEAD" | grep -q . || { echo "push this commit first (the release's tag points at it)" >&2; exit 1; }
  gh release create "$V" "$OUT"/SimFlake-"$V"-linux.zip "$OUT"/SimFlake-"$V"-windows.zip "$OUT"/SimFlake-"$V"-macos.zip \
     --target "$(git rev-parse HEAD)" --title "SimFlake $V" --generate-notes
else
  echo "built. To publish: tools/release.sh $V --publish   (or upload the zips to a new GitHub release named $V)"
fi
