#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
work=$(realpath "$here/../..")
source /opt/ros/noetic/setup.bash
base=/home/jian/p64_r3_q11_r5_t12_ws
t12="$base/run"
map="$t12/enwide_survey_aided/target"
export ROS_PACKAGE_PATH="$here/ros1:$base/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:$base/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}"
out=$(realpath -m "${1:?output directory}")
mkdir -p "$out"
for enabled in 0 1; do
  export ROS_MASTER_URI="http://127.0.0.1:$((11554+enabled))"
  taskset -c 10-13 roslaunch m3_r1_replay m3.launch enable:=1 m3_enable:="$enabled" patches:="$work/run/map_ring/structures.pcd" runner:="$work/run/build_verified/causal" map:="$map/map.pcd" tile:="$map/normals.pcd" cache:="$map/legacy_cache" anchor:="$t12/enwide_full_input_v2/anchor.tsv" ouster_metadata:="$t12/assets/os_enwide.json" output:="$out/$enabled" >"$out/$enabled.launch.log" 2>&1 &
  launch=$!
  trap 'kill -INT "$launch" 2>/dev/null || true' EXIT
  for ((k=0;k<100;k++)); do
    if test -s "$out/$enabled/timing.csv"; then break; fi
    kill -0 "$launch" || exit 1
    sleep .3
  done
  test -s "$out/$enabled/timing.csv"
  rosnode info /m3_rviz >"$out/$enabled.rviz.txt"
  rosbag play --delay=1 --queue=100 --rate=1.0 "$t12/assets/tunnel_d_gyro_prefix33.bag" >"$out/$enabled.play.log" 2>&1
  for ((k=0;k<360;k++)); do
    if test -s "$out/$enabled/resources.json"; then break; fi
    sleep .5
  done
  test -s "$out/$enabled/resources.json"
  kill -INT "$launch" 2>/dev/null || true
  wait "$launch" || true
  trap - EXIT
done
