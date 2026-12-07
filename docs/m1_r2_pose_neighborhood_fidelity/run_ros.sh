#!/usr/bin/env bash
# Isolated ROS masters, same 329 real scans in all arms.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
work=$(realpath "$here/../..")
source /opt/ros/noetic/setup.bash
base=/home/jian/p64_r3_q11_r5_t12_ws
t12="$base/run"
map="$t12/enwide_survey_aided/target"
export ROS_PACKAGE_PATH="$here/ros1:$base/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:$base/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}"
out=$(realpath -m "${1:?output root}")
mkdir -p "$out"
ros_port=11419
for mode in OFF M1 R2_ADAPT; do
  export ROS_MASTER_URI="http://127.0.0.1:$ros_port"
  taskset -c 10-13 roslaunch m1_r2_replay r2.launch mode:="$mode" runner:="$work/run/prototype/causal" map:="$map/map.pcd" tile:="$map/normals.pcd" cache:="$map/legacy_cache" anchor:="$t12/enwide_full_input_v2/anchor.tsv" ouster_metadata:="$t12/assets/os_enwide.json" output:="$out/$mode" >"$out/$mode.launch.log" 2>&1 &
  launch=$!
  trap 'kill -INT "$launch" 2>/dev/null || true' EXIT
  for ((k=0;k<100;k++)); do
    if [ -s "$out/$mode/timing.csv" ]; then break; fi
    kill -0 "$launch" || exit 1
    sleep .3
  done
  test -s "$out/$mode/timing.csv"
  rosbag play --delay=1 --queue=100 --rate=1.0 "$t12/assets/tunnel_d_gyro_prefix33.bag" >"$out/$mode.play.log" 2>&1 &
  play=$!
  rosnode info /m1_rviz >"$out/$mode.rviz.txt"
  wait "$play"
  for ((k=0;k<360;k++)); do
    if [ -s "$out/$mode/resources.json" ]; then break; fi
    sleep .5
  done
  test -s "$out/$mode/resources.json"
  kill -INT "$launch" 2>/dev/null || true
  wait "$launch" || true
  trap - EXIT
  ros_port=$((ros_port+1))
done
