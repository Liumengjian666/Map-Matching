#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11713
export ROS_PACKAGE_PATH="$root/docs/m4_shield1_continuous/ros:${ROS_PACKAGE_PATH:-}"
mkdir -p "$root/run/ros_test"
out="$root/run/ros_test"
taskset -c 0-3,12-15 roslaunch m4_shield1 shield1.launch out:="$out" arm:=F rviz:="${M4_RVIZ:-false}" >"$out/launch.log" 2>&1 &
launch=$!
observer=
trap 'if [[ -n "$observer" ]]; then kill -INT "$observer" 2>/dev/null || true; fi; kill -INT "$launch" 2>/dev/null || true' EXIT
for _ in $(seq 1 100); do if rostopic info /m4/io >/dev/null 2>&1; then break; fi; sleep .2; done
rostopic info /m4/io >/dev/null
/usr/bin/python3 "$root/docs/m4_shield1_continuous/ros_observer.py" "$out/observer.csv" >"$out/observer.log" 2>&1 &
observer=$!
sleep 1
rosbag play --clock --start 239.5 --rate 1.0 /home/jian/shield1_mechanism_ws/run/shield1_cached.bag --topics /livox/lidar /livox/imu >"$out/bag.log" 2>&1
sleep 1
test -s "$out/F.csv"
