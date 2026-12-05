#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
runner=$(realpath "$1")
assets=$(realpath "$2")
out=$(realpath -m "$3")
port=$4; arm=$5; transport=$6; visuals=$7; segment=${8:-west}
old=${T9_R5_WORKSPACE:-/home/jian/p64_r3_q11_r5_ws}
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI="http://127.0.0.1:$port" ROS_HOSTNAME=127.0.0.1
export ROS_HOME="$out/ros_home" PYTHONUNBUFFERED=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export ROS_PACKAGE_PATH="$here/ros1:${ROS_PACKAGE_PATH:-}" T9_R5_WORKSPACE="$old"
mode=T5_D; variant=E0; screen=B0; risk=C0
case "$arm" in
  A) mode=T5_A; variant=D0;;
  E0) ;;
  T10) screen=B2; risk=C2;;
  *) exit 2;;
esac
map=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01/nav_a_diff_prior_voxel0p15.pcd
tile="$assets/iilabs_normals.pcd"
sourcebag="$assets/$segment/natural_qualification.bag"
window="$assets/$segment/full"
lidar=/eve/lidar3d
imu=/eve/livox/imu
read -r start _ < "$window/scans.tsv"
read -r imu_start _ < "$window/imu.tsv"
n=$(wc -l < "$window/scans.tsv")
mkdir -p "$out/cache" "$ROS_HOME"
ln -s "$old/run/t3_strong_fine/tiles/tile1470.npz" "$out/cache/tile1470_035.npz"
roslaunch "$here/ros1/t11.launch" runner:="$runner" map:="$map" tile:="$tile" cache:="$out/cache" anchor:="$window/anchor.tsv" output:="$out/session" arm:="$mode" variant:="$variant" screen:="$screen" risk:="$risk" transport:="$transport" sensor:=livox imu_topic:="$imu" lidar_topic:="$lidar" imu_scale:=9.80665 imu_quat:='[0.,0.,0.,1.]' start_ns:="$start" imu_start_ns:="$imu_start" finish_after_scans:="$n" visualize_messages:="$visuals" rviz:=false >"$out/launch.log" 2>&1 &
pid=$!
bag_pid=
sink_pid=
cleanup(){
 if [ -n "$sink_pid" ]; then kill -INT "$sink_pid" 2>/dev/null || true; wait "$sink_pid" 2>/dev/null || true; fi
 if [ -n "$bag_pid" ]; then kill "$bag_pid" 2>/dev/null || true; wait "$bag_pid" 2>/dev/null || true; fi
 kill "$pid" 2>/dev/null || true
 wait "$pid" 2>/dev/null || true
}
trap cleanup EXIT
ready=false
for _ in $(seq 1 90); do
 if timeout 2 rostopic info "$lidar" 2>/dev/null | grep -q '/r4_live'; then ready=true; break; fi
 if ! kill -0 "$pid" 2>/dev/null; then break; fi
 sleep .3
done
if ! "$ready"; then tail -30 "$out/launch.log"; exit 1; fi
if [ "${T11_VISUAL_SINK:-0}" = 1 ] && [ "$visuals" = true ]; then
 /usr/bin/python3 "$here/ros1/visualization_sink.py" "$out/visualization_deliveries.json" >"$out/sink.log" 2>&1 &
 sink_pid=$!
 for _ in $(seq 1 25); do
  if timeout 2 rostopic info /r4_live/scan 2>/dev/null | grep -q /t11_serialization_sink; then break; fi
  sleep .2
 done
fi
rosbag play -q --keep-alive --delay=1 --queue=250 -r 1.0 "$sourcebag" >"$out/bag.log" 2>&1 &
bag_pid=$!
for _ in $(seq 1 720); do
 if grep -q "T11 processed $n scans" "$out/launch.log"; then
   timeout 8 rostopic list >"$out/topics.txt"
   wc -l "$out/session/track/trajectory.csv" "$out/session/timing.csv"
   exit 0
 fi
 if grep -q 'Traceback\|causal core exited' "$out/launch.log"; then tail -30 "$out/launch.log"; exit 1; fi
 sleep .5
done
tail -30 "$out/launch.log"
exit 1
