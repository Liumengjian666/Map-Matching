#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
work=$(cd "$here/../.." && pwd)
runner=$(realpath "$1")
policy=$2
rate=$3
out=$(realpath -m "$4")
port=$5
old=${T9_R5_WORKSPACE:-/home/jian/p64_r3_q11_r5_ws}
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI="http://127.0.0.1:$port" ROS_HOSTNAME=127.0.0.1
export ROS_HOME="$out/ros_home" PYTHONUNBUFFERED=1
export ROS_PACKAGE_PATH="$here/ros1:${ROS_PACKAGE_PATH:-}" T9_R5_WORKSPACE="$old"
arm=T5_D; variant=E0; screen=B0; risk=C0
case "$policy" in
  A) arm=T5_A; variant=D0;;
  D0) variant=D0;;
  E0) ;;
  T10) screen=B2; risk=C2;;
  *) exit 2;;
esac
mkdir -p "$out/cache" "$ROS_HOME"
tile="$old/run/t3_strong_fine/tiles/tile1470"
window="$old/run/t3_strong_fine/window_1467"
ln -s "$tile.npz" "$out/cache/tile1470_035.npz"
roslaunch "$here/ros1/t10.launch" runner:="$runner" map:="$old/run/corridor_complete/ndt_map_v015.pcd" tile:="$tile.pcd" cache:="$out/cache" anchor:="$window/anchor.tsv" output:="$out/session" arm:="$arm" variant:="$variant" screen:="$screen" risk:="$risk" rviz:=false >"$out/launch.log" 2>&1 &
pid=$!
bag_pid=
cleanup() {
  if [ -n "$bag_pid" ]; then kill "$bag_pid" 2>/dev/null || true; wait "$bag_pid" 2>/dev/null || true; fi
  kill "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}
trap cleanup EXIT
ready=false
for _ in $(seq 1 70); do
  if timeout 3 rostopic info /os_cloud_node/points 2>/dev/null | grep -q 'r4_live'; then ready=true; break; fi
  sleep .25
done
if ! "$ready"; then tail -30 "$out/launch.log"; exit 1; fi
rosbag play -q --keep-alive --delay=1 --queue=180 -r "$rate" "$window/sensor_window.bag" >"$out/bag.log" 2>&1 &
bag_pid=$!
for _ in $(seq 1 600); do
  if grep -q 'processed 24 scans' "$out/launch.log"; then
    timeout 8 rostopic list >"$out/topics.txt"
    wc -l "$out/session/track/trajectory.csv" "$out/session/timing.csv"
    exit 0
  fi
  sleep .25
done
tail -30 "$out/launch.log"
exit 1
