#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
out=$(realpath -m "${1:?output directory}")
mode=${2:-1}
runner=${M3R2_RUNNER:-$root/docs/m3_r2_literature_driven/runner.sh}
base=/home/jian/p64_r3_q11_r5_t12_ws
t12="$base/run"
source /opt/ros/noetic/setup.bash
export LD_LIBRARY_PATH="$root/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
export ROS_PACKAGE_PATH="$root/docs/m3_r2_literature_driven/ros1:$root/docs/m3_r1_stable_micro_geometry/ros1:$base/docs/p64_r3_q11_r5_t12_public_degenerate_dataset_evaluation/ros1:$base/docs/p64_r3_q11_r5_t11_independent_system_evaluation/ros1:${ROS_PACKAGE_PATH:-}"
export ROS_MASTER_URI="http://127.0.0.1:$((11662+mode))"
map="$t12/enwide_survey_aided/target"
mkdir -p "$(dirname "$out")"
taskset -c 10-13 roslaunch m3_r2_replay m3r2.launch enable:=1 m3_enable:="$mode" patches:="$root/run/fixed_assets/ENWIDE.bin" runner:="$runner" map:="$map/map.pcd" tile:="$map/normals.pcd" cache:="$map/legacy_cache" anchor:="$t12/enwide_full_input_v2/anchor.tsv" ouster_metadata:="$t12/assets/os_enwide.json" output:="$out" >"$out.launch.log" 2>&1 &
launch=$!
trap 'kill -INT "$launch" 2>/dev/null || true' EXIT
for ((k=0;k<120;k++)); do
  if test -s "$out/timing.csv"; then break; fi
  kill -0 "$launch" || exit 1
  sleep .3
done
test -s "$out/timing.csv"
rosnode info /m3_rviz >"$out/rviz_topics.txt"
rosbag play --delay=1 --queue=100 --rate=1.0 "$t12/assets/tunnel_d_gyro_prefix33.bag" >"$out.play.log" 2>&1
for ((k=0;k<480;k++)); do
  if test -s "$out/resources.json"; then break; fi
  sleep .5
done
test -s "$out/resources.json"
