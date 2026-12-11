#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
export OMP_NUM_THREADS=8
asset=/home/jian/shield1_mechanism_ws/run
out="run/$1"
mkdir -p "$out"
if [[ $1 == iilabs ]]; then
  /usr/bin/time -v -o "$out/resources.txt" run/closure iilabs /home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd /home/jian/m4_surface_ws/run/normal/diff_points.bin /home/jian/p64_r3_q11_r5_t11_ws/run/assets "$out" > "$out/process.log" 2>&1
else
  /usr/bin/time -v -o "$out/resources.txt" run/closure "$asset/shield1_cached.bag" "$asset/fixed/prior_ndt_15cm.pcd" "$asset/fixed/prior_bievr_observed.bin" /home/jian/m4_shield1_ws/run/centroids.bin /home/jian/m4_handoff_ws/run/short/handoff.txt "$out" "${3:-FERS}" "$2" 8 > "$out/process.log" 2>&1
fi
