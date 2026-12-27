#!/usr/bin/env bash
# Renders sound recipes to WAV without Unity, in seconds: compiles the engine (Scripts/Audio/Engine/*.cs), any recipe files given and
# a rig program with the Unity editor's own mono, and runs it.
# Usage: tools/audio/rig/run.sh <out dir> <rig.cs> [more .cs ...]     (rig.cs: a class with static void Main(string[] args), args[0] = out dir)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd); root=$(cd "$here/../../.." && pwd)
E=${UNITY_DATA:-$HOME/Unity/Hub/Editor/2022.3.62f3/Editor/Data}
out=$1; shift; mkdir -p "$out"; tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
M=$E/Managed/UnityEngine
"$E/MonoBleedingEdge/bin/mono" "$E/MonoBleedingEdge/lib/mono/4.5/csc.exe" -nologo -optimize+ -unsafe -langversion:9 -nowarn:0649,0169,0414 -out:"$tmp/rig.exe" -r:"$M/UnityEngine.CoreModule.dll" -r:"$E/MonoBleedingEdge/lib/mono/4.8-api/Facades/netstandard.dll" \
  "$root"/rover_sim/Assets/Scripts/Audio/Engine/*.cs "$here/Wav.cs" "$@"
cp "$M/UnityEngine.CoreModule.dll" "$tmp/"
"$E/MonoBleedingEdge/bin/mono" "$tmp/rig.exe" "$out" 2> >(grep -v "custom attr constructor image" >&2)
