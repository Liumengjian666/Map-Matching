#!/usr/bin/env bash
set -euo pipefail
work=$(pwd)
d=docs/p64_r3_q11_r5_t5_geometric_discrimination_recovery
previous=$work/run/t3_strong_fine
run=$work/run/t5_recovery
session="$run/ros_actual_t5_verified"
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11351
export ROS_HOSTNAME=127.0.0.1
export ROS_HOME="$run/ros_home"
export ROS_PACKAGE_PATH="$work/$d/ros1:$ROS_PACKAGE_PATH"
export PYTHONPATH="$previous/read/docs/p64_r3_q11_r5_t2_regional_objective_preservation:$work/run/t2_regional/read/docs/p64_r3_q11_r5_fusionportable_translational_degeneracy:$work/run/t2_regional/read/docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination:${PYTHONPATH:-}"
mkdir -p "$run/ros_cache"
ln -sfn "$previous/tiles/tile1470.npz" "$run/ros_cache/tile1470_035.npz"
PYTHONUNBUFFERED=1 roslaunch "$d/ros1/t5.launch" runner:="$run/bin_full/causal" map:="$work/run/corridor_complete/ndt_map_v015.pcd" tile:="$previous/tiles/tile1470.pcd" cache:="$run/ros_cache" anchor:="$previous/window_1467/anchor.tsv" output:="$session" rviz:=false > "$run/ros_launch_final.log" 2>&1 &
launch_pid=$!
trap 'kill "$launch_pid" 2>/dev/null || true; wait "$launch_pid" 2>/dev/null || true' EXIT
for _ in $(seq 1 80); do
  if [[ $(rosnode list 2>/dev/null || true) == *r4_live* ]] && timeout 4 rostopic info /os_cloud_node/points 2>/dev/null | grep -q 'r4_live'; then break; fi
  if ! kill -0 "$launch_pid" 2>/dev/null; then cat "$run/ros_launch_final.log";exit 1;fi
  sleep .25
done
timeout 45 rosbag play -q -r 0.8 "$previous/window_1467/sensor_window.bag" > "$run/ros_play_final.log" 2>&1
for _ in $(seq 1 480); do
  if grep -q 'processed 24 scans' "$run/ros_launch_final.log"; then
    timeout 8 rostopic list > "$run/ros_topics_final.txt"
    exit 0
  fi
  sleep .25
done
tail -n 30 "$run/ros_launch_final.log"
exit 1
