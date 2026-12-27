#!/usr/bin/env bash
# Contact sheets of --gun-motion pictures: <dir>/sheet_<act>.png, one row per sample (first person | right | front left | left),
# labelled with the time in ms. Usage: tools/gun_motion_sheet.sh <dir> [rows per column] [row width] [act ...]
set -euo pipefail
dir=$1; rows=${2:-8}; w=${3:-960}; shift $(( $# < 3 ? $# : 3 ))
acts=${*:-$(ls "$dir" | grep -E '^[a-z]+_[a-z]+_[0-9]{4}\.png$' | sed -E 's/_[0-9]{4}\.png$//' | sort -u)}
for act in $acts; do
  n=$(ls "$dir/${act}"_[0-9][0-9][0-9][0-9].png | wc -l)
  montage "$dir/${act}"_[0-9][0-9][0-9][0-9].png -tile "$(( (n + rows - 1) / rows ))x" -geometry "${w}x+2+1" -label '%t' -pointsize 11 "$dir/sheet_${act}.png"
  echo "$dir/sheet_${act}.png"
done
