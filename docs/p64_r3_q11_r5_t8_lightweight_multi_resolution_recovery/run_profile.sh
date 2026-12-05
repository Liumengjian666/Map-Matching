#!/usr/bin/env bash
set -euo pipefail
out=$(realpath "$1")
old=${2:-/home/jian/p64_r3_q11_r5_ws}
for run in ${T8_REPLAYS:-dev_A dev_D deep_D normal_A normal_D}; do
  case "$run" in
    normal*) w=window_normal; tile=tile0; shift=0; warm=0 ;;
    *) w=window_1347; tile=tile1350; shift=1.9; warm=12 ;;
  esac
  tile_path=$old/run/t3_strong_fine/tiles/$tile.pcd
  flags=(env -u T8_DEEP)
  if [[ "$run" == deep_D ]]; then flags+=(T8_DEEP=1); fi
  /usr/bin/time -v -o "$out/$run.resources.txt" "${flags[@]}" \
    T5_WARMUP="$warm" T5_INJECTION=STATE T5_DELTA="$shift" T3_FINE_TILE="$tile_path" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
    LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 \
    "$out/bin/causal" "$old/run/t3_strong_fine/$w" "$old/run/corridor_complete/ndt_map_v015.pcd" "$out/$run" "T5_${run##*_}" -1 8 S3 "$tile_path" >"$out/$run.log" 2>&1
done
