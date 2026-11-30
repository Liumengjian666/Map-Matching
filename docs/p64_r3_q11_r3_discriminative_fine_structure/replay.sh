#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
r=$(realpath "$1")
q=/home/jian/p64_r3_q10_ws
public=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0
for suite in hilti w1; do
 mkdir -p "$r/$suite"
 export R3_SOCKET="$r/$suite/r3.sock"
 [[ ! -e "$R3_SOCKET" ]]
 python3 "$d/worker.py" "$R3_SOCKET" "$r/$suite.npz" >"$r/$suite/worker.log" 2>&1 &
 worker=$!
 trap 'kill "$worker" 2>/dev/null || true; rm -f "$R3_SOCKET"' EXIT
 for _ in $(seq 1 100);do [[ -S "$R3_SOCKET" ]] && break; sleep .1; done
 [[ -S "$R3_SOCKET" ]]
 if [[ $suite == hilti ]]; then
   input=$q/run/r1/qualified/input100
   map=$q/run/r1/full_map/products/map.pcd
   export R2_SEARCH_S=1.5
   force=-1
 else
   input=/home/jian/p64_r3_q3_ws/run/W1
   map=$public/nav_a_diff_prior_voxel0p15.pcd
   export R2_SEARCH_S=3
   force=35
 fi
 for arm in H0 H1 H2 D E F G H;do
   export R3_BANK=1
   mode=R3_$arm
   case "$arm" in
    H0) export R3_BANK=0; mode=R2_NATIVE ;;
    H1) mode=R2_NATIVE ;;
    H2) export R3_BANK=2; mode=R2_NATIVE ;;
   esac
   /usr/bin/time -v "$r/build/causal" "$input" "$map" "$r/$suite/$arm" "$mode" "$force" 6 S3 "$d/worker.py" >"$r/$suite/$arm.log" 2>&1
 done
 kill "$worker"
 wait "$worker" || true
 rm -f "$R3_SOCKET"
 trap - EXIT
done
