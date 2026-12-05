#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
runner=$1
assets=$(realpath "$2")
out=$(realpath -m "$3")
window=$4
map=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01/nav_a_diff_prior_voxel0p15.pcd
tile="$assets/iilabs_normals.pcd"
group=${5:-all}
shiftset=$(python3 - "$here/protocol.json" <<'PY'
import json,sys
cfg=json.load(open(sys.argv[1]))
for axis,delta in cfg["controlled"]:
 print(axis,str(delta))
PY
)
for arm in ${T11_ARMS:-A ICP GICP MRNDT D0 E0 T10}; do
  if [ "$group" != control ]; then
    "$here/run_case.sh" "$runner" "$assets/$window/full" "$out/$window/normal/$arm" "$map" "$tile" "$arm" X 0
  fi
  if [ "$group" != normal ]; then
    while read -r axis offset; do
      "$here/run_case.sh" "$runner" "$assets/$window/controlled" "$out/$window/$axis$offset/$arm" "$map" "$tile" "$arm" "$axis" "$offset"
    done <<< "$shiftset"
  fi
done
