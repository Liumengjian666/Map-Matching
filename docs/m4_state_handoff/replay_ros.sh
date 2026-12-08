#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11719
export ROS_PACKAGE_PATH="$root/docs/m4_state_handoff/ros:${ROS_PACKAGE_PATH:-}"
out="$root/run/ros_test"
mkdir -p "$out"
roslaunch m4_shield1_handoff shield1.launch out:="$out" arm:=F threads:=8 rviz:="${M4_RVIZ:-false}" >"$out/launch.log" 2>&1 &
launch=$!
observer=
sampler=
trap 'if [[ -n "$sampler" ]]; then kill "$sampler" 2>/dev/null || true; fi; if [[ -n "$observer" ]]; then kill -INT "$observer" 2>/dev/null || true; fi; kill -INT "$launch" 2>/dev/null || true' EXIT
for _ in $(seq 1 100); do if rostopic info /m4/io >/dev/null 2>&1; then break; fi; sleep .2; done
rostopic info /m4/io >/dev/null
/usr/bin/python3 "$root/docs/m4_shield1_continuous/ros_observer.py" "$out/observer.csv" >"$out/observer.log" 2>&1 &
observer=$!
sleep 1
(
  printf 'wall_s,pid,cumulative_cpu_pct,rss_kib,peak_rss_kib\n'
  while true; do
    pid=$(pgrep -f "^$root/run/ukf_handoff live" | head -1 || true)
    if [[ -n "$pid" ]]; then
      read -r cpu rss < <(ps -p "$pid" -o pcpu=,rss=)
      peak=$(awk '$1=="VmHWM:" { print $2 }' "/proc/$pid/status")
      printf '%s,%s,%s,%s,%s\n' "$(date +%s.%N)" "$pid" "$cpu" "$rss" "$peak"
    fi
    sleep 1
  done
) >"$out/resources.csv" &
sampler=$!
rosbag play --clock --start 251 --duration "${M4_DURATION:-48}" --rate 1.0 /home/jian/shield1_mechanism_ws/run/shield1_cached.bag --topics /livox/lidar /livox/imu >"$out/bag.log" 2>&1
rostopic list >"$out/topics.txt"
for topic in /m4/map /m4/initial_pose /m4/imu_prediction /m4/match /m4/path /m4/observation /m4/weak_axis; do
  rostopic info "$topic"
done >"$out/visual_topics.txt"
sleep 1
test -s "$out/F.csv"
