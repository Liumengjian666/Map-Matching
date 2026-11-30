#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
r=$(realpath "$1")
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0
export R3_BANK=1 R2_SEARCH_S=3
export R3_SOCKET="$r/fallback.sock"
mkdir -p "$r/w1_fallback"
python3 "$d/worker.py" "$R3_SOCKET" "$r/w1.npz" --broad-fallback >"$r/w1_fallback/worker.log" 2>&1 &
worker=$!
trap 'kill "$worker" 2>/dev/null || true; rm -f "$R3_SOCKET"' EXIT
for _ in $(seq 1 100); do [[ -S "$R3_SOCKET" ]] && break; sleep .1; done
[[ -S "$R3_SOCKET" ]]
input=/home/jian/p64_r3_q3_ws/run/W1
map=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01/nav_a_diff_prior_voxel0p15.pcd
for arm in D E F G H; do
  "$r/build/causal" "$input" "$map" "$r/w1_fallback/$arm" "R3_$arm" 35 6 S3 "$d/worker.py" >"$r/w1_fallback/$arm.log" 2>&1
done
