#!/usr/bin/env bash
# Core replay with frozen sensor packets. Each case executes a single native alignment per scan.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
work=$(realpath "$here/../..")
export M1_RUNNER="${M1_RUNNER:-$work/run/prototype/causal}"
root=${R2_ASSETS:-/home/jian}
t11="$root/p64_r3_q11_r5_t11_ws/run"
t12="$root/p64_r3_q11_r5_t12_ws/run"
t13="$root/p64_r3_q11_r5_t13_ws/run"
out=$(realpath -m "${1:?provide output directory}")
mkdir -p "$out"
launcher="$here/../m1_r1_information_preserving_ndt/m1.sh"
simulate() {
  for dataset in west east turn; do
    M1_METHOD="$1" taskset -c "$2" "$launcher" "$t11/assets/$dataset/full" "$t13/iilabs_map" "$out/${1}_$dataset" || return
  done
  M1_METHOD="$1" taskset -c "$2" "$launcher" "$root/p64_r3_q11_r5_ws/run/t3_strong_fine/window_1347" "$t13/fusion_map" "$out/${1}_FUSION"
}
pids=()
M1_METHOD=R2_FIXED taskset -c 0 "$launcher" "$t12/enwide_full_input_v2" "$t12/enwide_survey_aided/target" "$out/R2_FIXED_ENWIDE" & pids+=("$!")
M1_METHOD=R2_ADAPT taskset -c 4 "$launcher" "$t12/enwide_full_input_v2" "$t12/enwide_survey_aided/target" "$out/R2_ADAPT_ENWIDE" & pids+=("$!")
simulate R2_FIXED 2 & pids+=("$!")
simulate R2_ADAPT 6 & pids+=("$!")
status=0
for id in "${pids[@]}"; do wait "$id" || status=1; done
exit "$status"
