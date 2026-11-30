#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
r=$(realpath "$1")
q=/home/jian/p64_r3_q10_ws
p=/home/jian/p64_r3_q11_r2_ws/run/r2/build/causal
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0
export R2_FINE_MAP="$q/run/r1/full_map/products/geometry_map.pcd"
mkdir -p "$r/reproduce"
cd "$q"
for arm in B R2_NATIVE R2_FINE Q10B_ICP_CONTROL; do
 script="$d/../p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling/fine.py"
 [[ "$arm" != Q10B_ICP_CONTROL ]] || script="$q/docs/p64_r3_q10_b_real_failure_fine_geometry/continuous_geometry.py"
 "$p" "$q/run/r1/qualified/input100" "$q/run/r1/full_map/products/map.pcd" "$r/reproduce/$arm" "$arm" -1 16 S3 "$script" >"$r/reproduce/$arm.log" 2>&1
done
printf 'f55 DUMP %s/run/r1/qualified/input100/scan_0055.pcd %s/h3_0055.pcd\nf84 DUMP %s/run/r1/qualified/input100/scan_0084.pcd %s/h3_0084.pcd\n' "$q" "$r" "$q" "$r" >"$r/h3_export.jobs"
"$q/run/q10b/native_trials" "$q/run/r1/full_map/products/map.pcd" "$r/h3_export.jobs" "$r/h3_export.csv"
python3 "$d/budget.py" "$r" "$r/h3.csv"
