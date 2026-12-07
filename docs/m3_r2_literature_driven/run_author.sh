#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(realpath "$here/../..")
bag=$(realpath "$1")
out=$(realpath -m "$2")
sensor=${3:-enwide}
port=${4:-11651}
set +u
source /opt/ros/noetic/setup.bash
set -u
export ROS_MASTER_URI="http://127.0.0.1:$port"
export ROS_PACKAGE_PATH="$root/run/BIEVR-LIO/interfaces/ros1:${ROS_PACKAGE_PATH:-}"
export LD_LIBRARY_PATH="$root/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
mkdir -p "$out"
python3 - "$root/run/BIEVR-LIO/config/params.yaml" "$out" <<'PY'
import sys
from pathlib import Path
import yaml
base, destination = map(Path, sys.argv[1:])
values = yaml.safe_load(base.read_text())
values["debug"].update(dashboard=False, publish_all_clouds=True, trajectory_path=str(destination/"trajectory.tum"))
(destination/"params.yaml").write_text(yaml.safe_dump(values, sort_keys=False))
PY
roscore -p "$port" >"$out/master.log" 2>&1 &
master=$!
observer=""
trap 'if test -n "$observer"; then kill -INT "$observer" 2>/dev/null || true; fi; kill -INT "$master" 2>/dev/null || true' EXIT
for attempt in $(seq 1 45); do if rosparam list >/dev/null 2>&1; then break; fi; sleep .2; done
rosparam list >/dev/null
/usr/bin/python3 "$here/record_clouds.py" "$out" >"$out/observer.log" 2>&1 &
observer=$!
sleep 1
/usr/bin/time -v -o "$out/timing.txt" taskset -c 4-11 "$root/run/build_ros1/devel/lib/bievr_lio_ros/process_bag" --sensor_config_file "$root/run/BIEVR-LIO/config/sensor_configs/$sensor.yaml" --params_file "$out/params.yaml" --bag "$bag" >"$out/author.log" 2>&1
