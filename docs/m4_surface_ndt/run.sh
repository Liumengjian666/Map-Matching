#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
asset=/home/jian/shield1_mechanism_ws/run
out="run/$1"
mkdir -p "$out"
/usr/bin/time -v -o "$out/resources.txt" run/surface_ndt "$asset/shield1_cached.bag" "$asset/fixed/prior_ndt_15cm.pcd" "$asset/fixed/prior_bievr_observed.bin" /home/jian/m4_shield1_ws/run/centroids.bin /home/jian/m4_handoff_ws/run/short/handoff.txt "$out" "$2" "$3" 8 >"$out/process.log" 2>&1
