#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
r=$(realpath "$1")
q=/home/jian/p64_r3_q10_ws/run/r1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0
export R3_SOCKET="$r/refit/guided.sock" R2_SEARCH_S=1.5 R3_BANK=1
mkdir -p "$r/refit"
python3 "$d/guided_worker.py" "$R3_SOCKET" "$r/tiles_refit" >"$r/refit/worker.log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; rm -f "$R3_SOCKET"' EXIT
for _ in $(seq 1 100); do [[ -S "$R3_SOCKET" ]] && break; sleep .1; done
[[ -S "$R3_SOCKET" ]]
for arm in C F G; do
 "$r/build/causal" "$q/qualified/input100" "$q/full_map/products/map.pcd" "$r/refit/$arm" "R4_$arm" -1 6 S3 "$d/guided_worker.py" >"$r/refit/$arm.log" 2>&1
done
# Reuse the R3 frozen 160-frame sensor prefix, not its trajectory.
input=/home/jian/p64_r3_q11_r3_ws/run/r3/heldout/inputs
for arm in B C; do
 mode=R4_$arm
 [[ "$arm" != B ]] || mode=R2_NATIVE
 [[ "$arm" != B ]] || export R3_BANK=0
 [[ "$arm" != C ]] || export R3_BANK=1
 "$r/build/causal" "$input" "$q/full_map/products/map.pcd" "$r/refit/held_$arm" "$mode" -1 6 S3 "$d/guided_worker.py" >"$r/refit/held_$arm.log" 2>&1
done
