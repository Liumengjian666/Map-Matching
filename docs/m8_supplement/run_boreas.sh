#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
t11=/home/jian/p64_r3_q11_r5_t11_ws
input=run/boreas_short
mkdir -p run/boreas_baselines
for arm in A GICP; do
  bash "$t11/docs/p64_r3_q11_r5_t11_independent_system_evaluation/run_case.sh" "$t11/run/build/causal" "$input" "run/boreas_baselines/short_$arm" "$input/map.pcd" "$input/map.pcd" "$arm" X 0
done
