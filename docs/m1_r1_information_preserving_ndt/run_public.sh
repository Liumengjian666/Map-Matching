#!/usr/bin/env bash
# Re-run all measured continuous arms, after the fixed-frame gate passes.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=${M1_ASSET_ROOT:-/home/jian}
out=$(realpath -m "${1:?output dir}")
mkdir -p "$out"
t11="$root/p64_r3_q11_r5_t11_ws/run"
t12="$root/p64_r3_q11_r5_t12_ws/run"
t13="$root/p64_r3_q11_r5_t13_ws/run"
fusion="$root/p64_r3_q11_r5_ws/run/t3_strong_fine/window_1347"
for method in M0 M1; do
  launcher="$here/${method,,}.sh"
  "$launcher" "$t12/enwide_full_input_v2" "$t12/enwide_survey_aided/target" "$out/${method}_ENWIDE"
  for area in west east turn; do
    "$launcher" "$t11/assets/$area/full" "$t13/iilabs_map" "$out/${method}_$area"
  done
  "$launcher" "$fusion" "$t13/fusion_map" "$out/${method}_FUSION"
done
M0_RUNNER="${M1_RUNNER:-$here/../../run/m1-build/causal}" "$here/m0.sh" "$t11/assets/turn/full" "$t13/iilabs_map" "$out/OFF_turn"
for method in RANDOM VOXEL; do
  M1_METHOD="$method" "$here/m1.sh" "$t11/assets/west/full" "$t13/iilabs_map" "$out/${method}_west"
done
