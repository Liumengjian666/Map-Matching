#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
upstream=$(echo "$here"/../*t9_coupled*)
runner=$1
output=$2
window=$3
policy=$4
offset=$5
screen=B0
risk=C0
profile=E0
t9=E0
case "$policy" in
 A|B|C6|D0|D2) t9=$policy ;;
 E0) ;;
 E3R) t9=E3 ;;
 B1|B2) screen=$policy ;;
 C1|C2) risk=$policy ;;
 E4|E5) profile=$policy ;;
 T10) screen=B2; risk=C2 ;;
 *) exit 2;;
esac
T10_SCREEN="$screen" T10_RISK="$risk" T10_PROFILE="$profile" T10_LIGHT_DIAGNOSTICS=1 \
  "$upstream/replay.sh" "$runner" "$output" "$window" "$t9" "$offset"
