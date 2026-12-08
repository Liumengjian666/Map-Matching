#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
variant=$1
case "$variant" in
 J) variant_env=() ;;
 J_fast) test -s "$PWD/run/ndt_fast/libndt_fast.so"; variant_env=("LD_PRELOAD=$PWD/run/ndt_fast/libndt_fast.so") ;;
 *) exit 2 ;;
esac
out="run/$2"
assets=/home/jian/shield1_mechanism_ws/run
mkdir -p "$out"
if [[ $3 == normal ]]; then
  args=(iilabs /home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd /home/jian/m4_surface_ws/run/normal/diff_points.bin /home/jian/p64_r3_q11_r5_t11_ws/run/assets "$out")
  variant_env+=(M7_ONLY_J=1)
else
  args=("$assets/shield1_cached.bag" "$assets/fixed/prior_ndt_15cm.pcd" "$assets/fixed/prior_bievr_observed.bin" /home/jian/m4_shield1_ws/run/centroids.bin /home/jian/m4_handoff_ws/run/short/handoff.txt "$out" J "$3" 8)
fi
/usr/bin/time -v -o "$out/resources.txt" env "${variant_env[@]}" run/lean "${args[@]}" >"$out/process.log" 2>&1
