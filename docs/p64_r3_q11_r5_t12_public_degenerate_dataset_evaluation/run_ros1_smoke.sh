#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
runner=$(realpath "${1:?provide frozen T11 causal executable}")
input=$(realpath "${2:?provide the prepared sample}")
raw=$(realpath "${3:?provide a ROS1 bag}")
metadata=$(realpath "${4:?provide metadata}")
out=$(realpath -m "${5:?provide a new output directory}")
method=${6:-A}
port=${7:-12413}
rate=${8:-.5}
map=$(realpath "${9:-$input}")
normalized=${10:-false}
case "$method" in A|GICP|D0|E0|T10) ;; *) exit 2;; esac
case "$normalized" in true) lidar=/ouster/points_imu;; false) lidar=/ouster/points;; *) exit 2;; esac
source /opt/ros/noetic/setup.bash
t11=$(dirname "$here")/p64_r3_q11_r5_t11_independent_system_evaluation
export ROS_MASTER_URI="http://127.0.0.1:$port" ROS_HOSTNAME=127.0.0.1
export ROS_PACKAGE_PATH="$here/ros1:$t11/ros1:${ROS_PACKAGE_PATH:-}"
export ROS_LOG_DIR="$out/roslog" PYTHONUNBUFFERED=1
mkdir -p "$out"
test -d "$map/legacy_cache"
scans=$(wc -l < "$input/scans.tsv")
roslaunch --port "$port" "$here/ros1/enwide.launch" runner:="$runner" map:="$map/map.pcd" lidar_topic:="$lidar" normalized_input:="$normalized" \
  tile:="$map/normals.pcd" cache:="$map/legacy_cache" anchor:="$input/anchor.tsv" \
  ouster_metadata:="$metadata" output:="$out/session" method:="$method" \
  finish_after_scans:="$scans" rviz:="${T12_RVIZ:-false}" > "$out/launch.log" 2>&1 &
launch_pid=$!
trap 'kill -INT "$launch_pid" 2>/dev/null || true; wait "$launch_pid" || true' EXIT
ready=false
for _ in {1..40}; do
    if [ -s "$out/session/bridge_stages.csv" ]; then ready=true; break; fi
    if [ -f "$out/launch.log" ] && grep -q 'Traceback' "$out/launch.log"; then tail -25 "$out/launch.log"; exit 1; fi
    sleep .3
done
"$ready"
rosbag play --delay 1 --queue 100 --rate "$rate" --quiet "$raw" > "$out/play.log" 2>&1
for _ in {1..1800}; do
    if grep -q "T11 processed $scans scans" "$out/launch.log"; then
        timeout 8 rostopic list > "$out/topics.txt"
        test "$(wc -l < "$out/session/track/trajectory.csv")" -eq "$((scans + 1))"
        exit 0
    fi
    sleep .3
done
tail -30 "$out/launch.log"
exit 1
