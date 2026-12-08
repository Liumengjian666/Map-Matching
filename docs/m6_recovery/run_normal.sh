#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
out="run/${1:-normal}"
mkdir -p "$out"
/usr/bin/time -v -o "$out/resources.txt" run/recovery iilabs /home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd /home/jian/m4_surface_ws/run/normal/diff_points.bin /home/jian/p64_r3_q11_r5_t11_ws/run/assets "$out" >"$out/process.log" 2>&1
