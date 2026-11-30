#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
r=$(realpath "$1")
q=/home/jian/p64_r3_q10_ws/run/r1
mkdir -p "$r/quota"
export R3_SOCKET="$r/quota/guided.sock" R2_SEARCH_S=1.5 R3_BANK=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0
python3 "$d/guided_worker.py" "$R3_SOCKET" "$r/tiles_refit" >"$r/quota/worker.log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; rm -f "$R3_SOCKET"' EXIT
for _ in $(seq 1 100);do [[ -S "$R3_SOCKET" ]] && break; sleep .1; done
[[ -S "$R3_SOCKET" ]]
for arm in F G; do
 "$r/build/causal" "$q/qualified/input100" "$q/full_map/products/map.pcd" "$r/quota/$arm" "R4_$arm" -1 6 S3 "$d/guided_worker.py" >"$r/quota/$arm.log" 2>&1
done
