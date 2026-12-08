#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
mode=$1
bag=$(realpath "$2")
port=$3
if [[ "${bag##*/}" == Shield_tunnel1_gamma.bag && -f "$root/run/shield1_cached.bag" ]]; then
  bag="$root/run/shield1_cached.bag"
fi
out="$root/run/$mode"
exec 9>"$root/run/$mode.lock"
flock 9
if [[ -s "$out/runtime.txt" ]] && grep -q 'Exit status: 0' "$out/runtime.txt"; then
  exit 0
fi
mkdir "$out"
if [[ "$mode" == D_timing && -d "$root/run/C" ]]; then
  until grep -q 'Exit status: 0' "$root/run/C/runtime.txt" 2>/dev/null; do sleep 2; done
fi
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI="http://127.0.0.1:$port"
export LD_LIBRARY_PATH="$root/run/install/lib:/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
cp "$root/run/BIEVR/config/sensor_configs/gamma.yaml" "$out/sensor.yaml"
python3 - "$root" "$out" "$mode" <<'PY'
from pathlib import Path
import sys, yaml
root,out=map(Path,sys.argv[1:3])
mode=sys.argv[3]
p=yaml.safe_load((root/'run/BIEVR/config/params.yaml').read_text())
p['preprocess']['informed_sampling']=mode in ('prefix','frozen_seed','D_timing')
p['optimization']['img_residual']=mode!='A'
p['optimization']['img_jacobian']=mode not in ('A','B')
p['debug'].update(dashboard=False,publish_all_clouds=True,trajectory_path='' if mode=='frozen_seed' else str(out/'trajectory.tum'))
(out/'params.yaml').write_text(yaml.safe_dump(p,sort_keys=False))
PY
export SHIELD_RUNTIME_CSV="$out/frame_runtime.csv"
if [[ "$mode" == prefix ]]; then
  export SHIELD_STOP_NS=1706671529700000000 SHIELD_CAPTURE="$out/capture.bin"
elif [[ "$mode" == frozen_seed ]]; then
  export SHIELD_FREEZE_NS=1706671529700000000 SHIELD_CAPTURE="$out/capture.bin"
fi
roscore -p "$port" >"$out/master.log" 2>&1 &
master=$!
trap 'kill -INT "$master" 2>/dev/null || true' EXIT
for _ in $(seq 1 40); do if rosparam list >/dev/null 2>&1; then break; fi; sleep .25; done
rosparam list >/dev/null
cores=${SHIELD_CORES:-4-11}
[[ "$mode" == prefix || "$mode" == frozen_seed ]] && cores=0-3,12-15
/usr/bin/time -v -o "$out/runtime.txt" taskset -c "$cores" "$root/run/build-ros/devel/lib/bievr_lio_ros/process_bag" --sensor_config_file "$out/sensor.yaml" --params_file "$out/params.yaml" --bag "$bag" >"$out/author.log" 2>&1
