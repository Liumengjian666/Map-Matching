#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
runner=${M3R2_RUNNER:-$root/run/verified/causal}
out=${1:?output directory}
other=${M3R1_ROOT:-/home/jian/m3_r1_ws}
test -s "$root/run/fixed_assets/association.json"
for grid in 0.05 0.10; do
  env LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 LD_LIBRARY_PATH="/opt/ros/noetic/lib:$root/run/ceres_install/lib" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1     taskset -c 4-7 "$runner" m3r2-fixed "$other/run/fixtures/bank.tsv" "$root/run/fixed_assets" "$out/$grid" "$grid"
done
