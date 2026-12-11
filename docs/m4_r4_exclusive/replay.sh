#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OMP_NUM_THREADS=8
unset M2_NATIVE_ON M2_SUPPORT_AUDIT M2_REFERENCE_FIXTURE
dest=run/support
mkdir -p "$dest"
python3 - <<'PY'
import csv,json
import numpy as np
from pathlib import Path
contract=json.loads(Path("docs/shield1_mechanism/FROZEN_REFERENCE_TRANSFORM.json").read_text())
with open("docs/m4_state_handoff/FROZEN_REFERENCE_PAIRS.csv") as src, open("run/support/reference.tsv","w") as dst:
    for row in csv.DictReader(src):
        xyz=np.array([float(row["ref_"+a]) for a in "xyz"])
        point=(xyz-np.array(contract["translation"]))@np.array(contract["rotation"])
        print(row["stamp_ns"], *point, file=dst)
PY
assets=/home/jian/shield1_mechanism_ws/run
/usr/bin/time -v -o "$dest/resource.txt" env U_SUPPORT_DIR="$dest" U_REFERENCE_FIXTURE="$dest/reference.tsv" run/exclusive_probe "$assets/shield1_cached.bag" "$assets/fixed/prior_ndt_15cm.pcd" "$assets/fixed/prior_bievr_observed.bin" /home/jian/m4_shield1_ws/run/centroids.bin /home/jian/m4_handoff_ws/run/short/handoff.txt "$dest" F 2624 8 > "$dest/run.log" 2>&1
