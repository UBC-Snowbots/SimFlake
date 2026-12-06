#!/usr/bin/env bash
# Contact sheets of --gun-anim-shots frames: one PNG per sequence (<dir>/sheet_<seq>.png), frames left to right, top to bottom.
# Usage: tools/gun_anim_sheet.sh <dir> [columns] [tile width]
set -euo pipefail
dir=$1; cols=${2:-6}; w=${3:-320}
for seq in $(ls "$dir" | grep -E '^[a-z]+_[a-z0-9]+_[a-z0-9_]+_[0-9]+\.png$' | sed -E 's/_[0-9]+\.png$//' | sort -u); do
  montage "$dir/${seq}"_[0-9]*.png -tile "${cols}x" -geometry "${w}x+2+2" -label '%t' -pointsize 11 "$dir/sheet_${seq}.png"
  echo "$dir/sheet_${seq}.png"
done
