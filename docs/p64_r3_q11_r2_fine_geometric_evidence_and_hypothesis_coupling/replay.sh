#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
out=$(realpath "$1")
q=/home/jian/p64_r3_q10_ws
m=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0
for bench in causal W1; do
 if [[ $bench == causal ]]; then
  input=$q/run/r1/qualified/input100
  target=$q/run/r1/full_map/products/map.pcd
  export R2_FINE_MAP=$q/run/r1/full_map/products/geometry_map.pcd
  export R2_SEARCH_S=1.5
  force=-1
  deadline=16
 else
  input=/home/jian/p64_r3_q3_ws/run/W1
  target=$m/nav_a_diff_prior_voxel0p15.pcd
  export R2_FINE_MAP=/home/jian/p64_r3_q9_ws/run/pairs/W1/dense_target.pcd
  export R2_SEARCH_S=3
  force=35
  deadline=26
 fi
 for arm in B R2_NATIVE R2_FINE; do
  job="$out/${bench}_$arm"
  [[ ! -e "$job" && ! -e "$job.log" ]]
  /usr/bin/time -v "$out/build/causal" "$input" "$target" "$job" "$arm" "$force" "$deadline" S3 "$d/fine.py" >"$job.log" 2>&1
 done
done
