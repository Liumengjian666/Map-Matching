#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
r=$(realpath "$1")
q=/home/jian/p64_r3_q10_ws/run/r1
mkdir -p "$r/short"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0
export R3_SOCKET="$r/short/guided.sock" R2_SEARCH_S=1.5 R3_BANK=1
python3 "$d/guided_worker.py" "$R3_SOCKET" "$r/tiles" >"$r/short/worker.log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; rm -f "$R3_SOCKET"' EXIT
for _ in $(seq 1 100); do [[ -S "$R3_SOCKET" ]] && break; sleep .1; done
[[ -S "$R3_SOCKET" ]]
for arm in A B B1 B2 C D E F G; do
 mode=R4_$arm
 export R3_BANK=1
 case $arm in
   A) mode=B; export R3_BANK=0;;
   B) mode=R2_NATIVE; export R3_BANK=0;;
   B1) mode=R2_NATIVE;;
 esac
 "$r/build/causal" "$q/qualified/input100" "$q/full_map/products/map.pcd" "$r/short/$arm" "$mode" -1 6 S3 "$d/guided_worker.py" >"$r/short/$arm.log" 2>&1
done
