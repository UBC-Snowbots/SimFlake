#!/usr/bin/env bash
# Contact sheets of --pistol-anim frames: one PNG per sequence (<dir>/sheet_<seq>.png), one tile per sample (top: first person, right, front left; bottom: on the gun right, left, above),
# labelled with the time in ms. Usage: tools/pistol_anim_sheet.sh <dir> [row width]
set -euo pipefail
dir=$1; w=${2:-900}
for seq in $(ls "$dir" | grep -E '^[a-z]_[a-z_]+_[0-9]{4}\.png$' | sed -E 's/_[0-9]{4}\.png$//' | sort -u); do
  montage "$dir/${seq}"_[0-9][0-9][0-9][0-9].png -tile 2x -geometry "${w}x+2+2" -label '%t' -pointsize 13 "$dir/sheet_${seq}.png"
  echo "$dir/sheet_${seq}.png"
done
