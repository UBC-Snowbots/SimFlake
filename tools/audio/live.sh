#!/bin/bash
# tools/audio/live.sh <player> <out dir> [world]    the sound's live path (Unity's AudioListener), recorded, never on the speakers.
# Three things keep it silent, each enough alone:
#   1. the player has no sound server or card to talk to (no pulse / pipewire socket, ALSA's default is the null device), so there is no stream to leak.
#      (PULSE_SINK is NOT enough: FMOD ignores it.)
#   2. --astro-live zeroes every sample at the listener after recording it (Silence, the last filter): even a device would get digital silence.
#   3. it stays muted until this script has watched it for 3 s and found no stream of it at the sound server (then <out>/go); any stream, any time: stopped.
# The player dies with this script, however that ends. -batchmode with graphics: no window, full frame rate (LIVE_X=1: a window in a
# nested X server, software rendering at ~4 frames a second, for pictures of the menu). Judged by live_check.py.
set -u; P=$(realpath "$1"); mkdir -p "$2"; O=$(realpath "$2"); W=${3:-WaypointTask}; PREFS=~/.config/unity3d/DefaultCompany/rover_sim/prefs; HERE=$(dirname "$(realpath "$0")")
rm -f "$O"/{go,listen.wav,marks.txt,prefs.bak}; G=; X=
[ -f "$PREFS" ] && cp "$PREFS" "$O/prefs.bak"
cleanup() { [ -n "$G" ] && kill -KILL $G 2>/dev/null; [ -n "$X" ] && kill $X 2>/dev/null; [ -f "$O/prefs.bak" ] && cp "$O/prefs.bak" "$PREFS"; }
trap cleanup EXIT; trap 'exit 130' INT TERM HUP
printf 'pcm.!default { type null }\nctl.!default { type null }\n' >"$O/asound.conf"
pactl info >/dev/null 2>&1 || { echo "can't ask the sound server what plays: not running"; exit 1; }
if [ -n "${LIVE_X:-}" ]; then Xephyr :77 -screen 1280x720 -title "SimFlake sound test" >"$O/xephyr.log" 2>&1 & X=$!; sleep 1; kill -0 $X || exit 1; export DISPLAY=:77; V="-screen-fullscreen 0 -screen-width 320 -screen-height 180"
else export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia; V=-batchmode; fi
env PULSE_SERVER=unix:/nonexistent/pulse PIPEWIRE_RUNTIME_DIR=/nonexistent PIPEWIRE_REMOTE=none ALSA_CONFIG_PATH="$O/asound.conf" ROS_DOMAIN_ID=199 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  setpriv --pdeathsig KILL "$P" --rosbridge-url ws://192.0.2.1:9 $V --world "$W" --astro-live "$O" --audio-listen "$O" --character-save "$O/char.json" -logFile "$O/player.log" & G=$!
seen=0
for ((n = 0; n < 1500; n++)); do                       # 5 minutes at most
  kill -0 $G 2>/dev/null || break
  l=$(pactl list sink-inputs) || { echo "sound server gone: stopped"; exit 1; }
  if grep -q "application.process.id = \"$G\"" <<<"$l"; then echo "the player reached the sound server: stopped"; exit 1; fi
  if ls -l /proc/$G/fd 2>/dev/null | grep -q "/dev/snd/\|/pulse/native\|pipewire-0"; then echo "the player opened a sound device: stopped"; exit 1; fi
  [ -f "$O/player.log" ] && grep -q "AstroLive\] silent, waiting" "$O/player.log" && seen=$((seen + 1)); [ $seen = 15 ] && { touch "$O/go"; echo "no stream after $((n / 5)) s: go"; }
  sleep 0.2
done
kill -0 $G 2>/dev/null && echo "too long: stopped"; kill $G 2>/dev/null; wait $G; echo "player exit $?"; G=
grep -E "\[AstroLive\] ([0-9]+ frames|recorded)|LogError|Exception:" "$O/player.log" | grep -v libdl
[ -f "$O/marks.txt" ] && python3 -I "$HERE/live_check.py" "$O"
