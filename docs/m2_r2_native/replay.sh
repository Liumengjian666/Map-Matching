#!/usr/bin/env bash
set -euo pipefail
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OMP_NUM_THREADS=8
unset M2_NATIVE_ON M2_SUPPORT_AUDIT M2_REFERENCE_FIXTURE
data=/home/jian/shield1_mechanism_ws/run
exe=run/native_probe
replay() {
  local pass=$1 mode=$2 dataset=$3
  local dest="run/$pass/$mode/$dataset"
  mkdir -p "$dest"
  local -a mode_env=()
  if [[ $mode == on ]]; then mode_env+=(M2_NATIVE_ON=1); fi
  if [[ $pass == audit ]]; then mode_env+=(M2_SUPPORT_AUDIT=1 M2_REFERENCE_FIXTURE="$PWD/run/reference.tsv"); fi
  if [[ $dataset == shield ]]; then
    /usr/bin/time -v -o "$dest/resource.txt" env "${mode_env[@]}" "$exe" "$data/shield1_cached.bag" "$data/fixed/prior_ndt_15cm.pcd" "$data/fixed/prior_bievr_observed.bin" /home/jian/m4_shield1_ws/run/centroids.bin /home/jian/m4_handoff_ws/run/short/handoff.txt "$dest" F 2624 8 > "$dest/run.log" 2>&1
  else
    /usr/bin/time -v -o "$dest/resource.txt" env "${mode_env[@]}" "$exe" iilabs /home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd /home/jian/m4_surface_ws/run/normal/diff_points.bin /home/jian/p64_r3_q11_r5_t11_ws/run/assets "$dest" > "$dest/run.log" 2>&1
  fi
}
if [[ ${1:-} == audit ]]; then
  python3 - <<'PY'
import csv,json
import numpy as np
from pathlib import Path
contract=json.loads(Path("docs/shield1_mechanism/FROZEN_REFERENCE_TRANSFORM.json").read_text())
with open("docs/m4_state_handoff/FROZEN_REFERENCE_PAIRS.csv") as src, open("run/reference.tsv","w") as dst:
    for row in csv.DictReader(src):
        xyz=np.array([float(row["ref_"+a]) for a in "xyz"])
        point=(xyz-np.array(contract["translation"]))@np.array(contract["rotation"])
        print(row["stamp_ns"], *point, file=dst)
PY
  replay audit on shield
else
  for dataset in shield iilabs; do
    for pass in 1 2 3; do
      modes=(off on)
      if [[ $pass == 2 ]]; then modes=(on off); fi
      for mode in "${modes[@]}"; do
        replay "$pass" "$mode" "$dataset"
      done
    done
  done
fi
