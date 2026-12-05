#!/usr/bin/env bash
set -euo pipefail
runner=$(realpath "${1:?runner}")
destination=$(realpath -m "${2:?output}")
region=${3:?development, transfer or normal}
variant=${4:?arm}
delta=${5:?signed metres}
old=${T9_R5_WORKSPACE:-/home/jian/p64_r3_q11_r5_ws}
case "$region" in
  development) window="$old/run/t3_strong_fine/window_1347"; tile="$old/run/t3_strong_fine/tiles/tile1350.pcd"; warm=12;;
  transfer) window="$old/run/t5_recovery/window_1910"; tile="$old/run/t5_recovery/tiles/tile1910.pcd"; warm=12;;
  normal) window="$old/run/t3_strong_fine/window_normal"; tile="$old/run/t3_strong_fine/tiles/tile0.pcd"; warm=0;;
  *) exit 2;;
esac
mode=T5_D
tweak="$variant"
case "$variant" in A|B|C) mode="T5_$variant"; if [ "$variant" != C ]; then tweak=D0; fi;; esac
if [ "$variant" = C6 ]; then mode=T5_C; fi
mkdir -p "$(dirname "$destination")"
/usr/bin/time -v -o "$destination.time.txt" env T9_VARIANT="$tweak" T5_WARMUP="$warm" T5_INJECTION=STATE T5_DELTA="$delta" T3_FINE_TILE="$tile" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 "$runner" "$window" "$old/run/corridor_complete/ndt_map_v015.pcd" "$destination" "$mode" -1 8 S3 "$tile" >"$destination.stdout.log" 2>"$destination.stderr.log"
