#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "$0")" && pwd)
runner=$1
out=$2
for arm in A B D0 D1 D2 E0 E1 E2 E3; do
 for delta in 0 1.9 -1.9; do
   if [ "$arm" = E3 ]; then
     T9_E3_DISABLE_FALLBACK=1 "$d/replay.sh" "$runner" "$out/development/$arm/$delta" development "$arm" "$delta"
   else
     "$d/replay.sh" "$runner" "$out/development/$arm/$delta" development "$arm" "$delta"
   fi
 done
done
for region in transfer normal; do
 for arm in A B D0 D2 E3; do
   "$d/replay.sh" "$runner" "$out/$region/$arm/0" "$region" "$arm" 0
 done
done
