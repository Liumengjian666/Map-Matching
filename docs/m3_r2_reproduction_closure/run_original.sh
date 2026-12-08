#!/usr/bin/env bash
set -euo pipefail
assets=/home/jian/m3_r2_ws/run
work=$(cd "$(dirname "$0")/../.." && pwd)
bag=$(realpath "$1")
output=$(realpath -m "$2")
sensor=${3:-enwide}
port=${4:-11676}
core="$assets/build_ros1/devel/lib/bievr_lio_ros/process_bag"
if [[ "$sensor" == gamma ]]; then
  core="$work/run/build_livox_ros1/devel/lib/bievr_lio_ros/process_bag"
fi
test -x "$core"
mkdir "$output"
set +u
source /opt/ros/noetic/setup.bash
set -u
export LD_LIBRARY_PATH="$assets/ceres_install/lib:${LD_LIBRARY_PATH:-}"
export ROS_MASTER_URI="http://127.0.0.1:$port"
cp "$assets/BIEVR-LIO/config/sensor_configs/$sensor.yaml" "$output/sensor.yaml"
python3 - "$assets/BIEVR-LIO/config/params.yaml" "$output" "$sensor" <<'PY'
from pathlib import Path
import sys, yaml
original,out=map(Path,sys.argv[1:3])
p=yaml.safe_load(original.read_text())
p["debug"].update(dashboard=False,publish_all_clouds=sys.argv[3]=="gamma",
                  trajectory_path=str(out/"trajectory.tum"))
(out/"params.yaml").write_text(yaml.safe_dump(p,sort_keys=False))
PY
roscore -p "$port" >"$output/master.log" 2>&1 &
master=$!
observer=""
trap 'if test -n "$observer"; then kill -INT "$observer" 2>/dev/null || true; fi; kill -INT "$master" 2>/dev/null || true' EXIT
for attempt in $(seq 1 40); do if rosparam list >/dev/null 2>&1; then break; fi; sleep .25; done
rosparam list >/dev/null
if [[ "$sensor" == gamma ]]; then
  /usr/bin/python3 "$work/docs/m3_r2_literature_driven/record_clouds.py" "$output" >"$output/observer.log" 2>&1 &
  observer=$!
  sleep 1
fi
rosbag info -y "$bag" >"$output/bag_info.yaml"
sha256sum "$core" "$output/sensor.yaml" "$output/params.yaml" >"$output/executable_and_config.sha256"
/usr/bin/time -v -o "$output/runtime.txt" taskset -c 4-11 "$core" --sensor_config_file "$output/sensor.yaml" --params_file "$output/params.yaml" --bag "$bag" >"$output/author.log" 2>&1
test -s "$output/trajectory.tum"
