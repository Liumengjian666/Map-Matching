#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p run/test
old=/home/jian/p64_r3_q11_r5_t11_ws/run/assets
map=/home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map
bash_command=docs/p64_r3_q11_r5_t13_tunnel_failure_prevention/run_case.sh
env LD_LIBRARY_PATH=/opt/ros/noetic/lib run/causal m8-calibrate "$old/west/full" > run/test/calibration.csv
rms_lambda=$(awk -F, '$1=="lambda" {print $2}' run/test/calibration.csv)
test -n "$rms_lambda"
env LD_LIBRARY_PATH=/opt/ros/noetic/lib run/causal m8-init run/slippage "$map/map.pcd" > run/test/bootstrap.log 2>&1
test -s run/slippage/anchor.tsv
for arm in A M1 C7 C19 C31 D E; do
  method=$arm
  seed=7
  case "$arm" in A) method=OFF;; C*) method=RANDOM; seed=${arm#C};; D) method=VOXEL_ONCE;; E) method=RMS;; esac
  M8_RMS_LAMBDA="$rms_lambda" M1_METHOD="$method" M1_SEED="$seed" T13_RUNNER="$PWD/run/causal" bash "$bash_command" run/slippage "$map" "run/test/$arm" A
done
python3 - <<'PY'
from pathlib import Path
import csv
import numpy as np
a=list(csv.DictReader(open('run/test/A/trajectory.csv')))
scan=[r.split() for r in Path('run/slippage/scans.tsv').read_text().splitlines()]
with open('run/test/common_states.tsv','w') as out:
    for i in np.linspace(0,len(a)-1,12,dtype=int):
        assert a[i]['stamp_ns']==scan[i][0]
        print(i,scan[i][1],*(a[i][f'pred{j}{k}'] for j in range(4) for k in range(4)),file=out)
PY
env LD_LIBRARY_PATH=/opt/ros/noetic/lib run/causal m8-fixed run/slippage "$map/map.pcd" run/test/common_states.tsv "$rms_lambda" > run/test/terminal_probe.csv
