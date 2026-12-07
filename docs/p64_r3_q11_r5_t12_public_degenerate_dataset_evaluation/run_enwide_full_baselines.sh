#!/usr/bin/env bash
set -euo pipefail
target=$(realpath "${1:?map directory}")
input=$(realpath "${2:?input directory}")
output=$(realpath -m "${3:?output directory}")
t11=${T12_T11_WORKSPACE:-/home/jian/p64_r3_q11_r5_t11_ws}
control="$t11/docs/p64_r3_q11_r5_t11_independent_system_evaluation"
methods=(A ICP GICP MRNDT)
read -r -a cores <<< "${T12_CORES:-0 2 4 6}"
[[ ${#cores[@]} -eq ${#methods[@]} ]]
pids=()
for i in "${!methods[@]}"; do
    method=${methods[i]}
    taskset -c "${cores[i]}" "$control/run_case.sh" "$t11/run/build/causal" "$input" \
        "$output/$method" "$target/map.pcd" "$target/normals.pcd" "$method" X 0 &
    pids+=("$!")
done
status=0
for pid in "${pids[@]}"; do
    wait "$pid" || status=1
done
exit "$status"
