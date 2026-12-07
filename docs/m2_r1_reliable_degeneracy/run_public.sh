#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
work=$(realpath "$here/../..")
out=$(realpath -m "${1:?output root}")
mkdir -p "$out"
root=${M2_ASSET_ROOT:-/home/jian}
t11="$root/p64_r3_q11_r5_t11_ws/run"
t12="$root/p64_r3_q11_r5_t12_ws/run"
t13="$root/p64_r3_q11_r5_t13_ws/run"
launcher="$here/../m1_r1_information_preserving_ndt/m1.sh"
export M1_RUNNER="${M2_RUNNER:-$work/run/build/causal}"
export M2_ENABLE=1
m0() {
  M1_METHOD=OFF M2_POST=1 taskset -c 0 "$launcher" "$t12/enwide_full_input_v2" "$t12/enwide_survey_aided/target" "$out/M0_ENWIDE"
}
normal() {
  for area in west east turn; do
    M1_METHOD=OFF M2_POST=1 taskset -c 4 "$launcher" "$t11/assets/$area/full" "$t13/iilabs_map" "$out/M0_$area" || return
  done
  M1_METHOD=OFF M2_POST=1 taskset -c 4 "$launcher" "$root/p64_r3_q11_r5_ws/run/t3_strong_fine/window_1347" "$t13/fusion_map" "$out/M0_FUSION"
}
audit_subset() {
  M1_METHOD="$1" taskset -c "$2" "$launcher" "$t12/enwide_full_input_v2" "$t12/enwide_survey_aided/target" "$out/${1}_ENWIDE" || return
  M1_METHOD="$1" taskset -c "$2" "$launcher" "$t11/assets/turn/full" "$t13/iilabs_map" "$out/${1}_turn"
}
pids=()
m0 & pids+=("$!")
normal & pids+=("$!")
audit_subset M1 2 & pids+=("$!")
audit_subset R2_ADAPT 6 & pids+=("$!")
status=0
for id in "${pids[@]}"; do wait "$id" || status=1; done
exit "$status"
