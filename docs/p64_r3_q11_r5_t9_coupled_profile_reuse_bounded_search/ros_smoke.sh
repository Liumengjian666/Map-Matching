#!/usr/bin/env bash
set -eo pipefail
d=$(cd "$(dirname "$0")" && pwd)
work=$(cd "$d/../.." && pwd)
old=${T9_R5_WORKSPACE:-/home/jian/p64_r3_q11_r5_ws}
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:${T9_ROS_PORT:-11493} ROS_HOSTNAME=127.0.0.1
export ROS_PACKAGE_PATH="$d/ros1:${ROS_PACKAGE_PATH:-}" T9_R5_WORKSPACE="$old" PYTHONUNBUFFERED=1
test_dir="$work/run/ros_smoke_$(date +%s)"
mkdir -p "$test_dir/cache"
printf '%s\n' "$test_dir" > "$work/run/ros_current"
tile="$old/run/t3_strong_fine/tiles/tile1470"
window="$old/run/t3_strong_fine/window_1467"
ln -s "$tile.npz" "$test_dir/cache/tile1470_035.npz"
roslaunch "$d/ros1/t9.launch" runner:="$1" map:="$old/run/corridor_complete/ndt_map_v015.pcd" tile:="$tile.pcd" cache:="$test_dir/cache" anchor:="$window/anchor.tsv" output:="$test_dir/session" variant:=D2 rviz:=false >"$test_dir/launch.log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
ready=false
for _ in $(seq 1 60); do
  if timeout 3 rostopic info /os_cloud_node/points 2>/dev/null | grep -q 'r4_live'; then ready=true; break; fi
  sleep .25
done
if ! "$ready"; then tail -30 "$test_dir/launch.log"; exit 1; fi
timeout 40 rosbag play -q -r .8 "$window/sensor_window.bag" >"$test_dir/bag.log" 2>&1
for _ in $(seq 1 480); do
  if grep -q 'processed 24 scans' "$test_dir/launch.log"; then
    timeout 8 rostopic list >"$test_dir/topics.txt"
    wc -l "$test_dir/session/track/trajectory.csv" "$test_dir/session/track/t5_events.csv"
    exit 0
  fi
  sleep .25
done
tail -30 "$test_dir/launch.log"
exit 1
