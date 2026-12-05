#!/usr/bin/env bash
set -euo pipefail
f=$1
historic=$2
d=docs/p64_r3_q11_r5_t6_incremental_geometric_information
source docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery/common_env.sh
out=run/t6_incremental
mkdir -p "$out/poses" "$out/final"
python3 - "$out/scans/scan$f.npz" "$out/scans/comp$f.pcd" <<'PY'
import sys
import numpy as np
from prepare_prefix_replay import write_pcd
with np.load(sys.argv[1]) as g:
    p=g["points"]
    write_pcd(__import__("pathlib").Path(sys.argv[2]),np.c_[p,np.zeros(len(p))])
PY
env LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 "$out/native" "$R5/ndt_map_v015.pcd" "$out/scans/comp$f.pcd" "$out/maps/context$f.tsv" "$f" "$historic" 1.9 >"$out/poses/final$f.csv" 2>"$out/poses/final$f.log"
python3 -u "$d/audit.py" "$out/scans/scan$f.npz" "$out/maps" "$out/poses/final$f.csv" "$out/maps/context$f.tsv" "$out/final_matched/$f" "$f"
