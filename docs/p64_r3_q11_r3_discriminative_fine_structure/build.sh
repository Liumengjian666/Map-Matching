#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
old=/home/jian/p64_r3_q10_ws
base=$old/run/q10b/build_control_retry
runtime=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime
mkdir -p "$1"
b=$(realpath "$1")
python3 "$d/instrument.py" "$base/research_pipeline.cpp" "$b/research_pipeline.cpp"
c=(-std=c++17 -O2 -DNDEBUG -fopenmp -I"$d" -I"$base" -I"$old/docs/p64_r3_q10_a_r1_complete_hilti" -I"$old/docs/p64_r2_q1_candidate_search" -I"$runtime/src/hdl_localization/include" -I"$runtime/src/ndt_omp/include" -I/usr/include/pcl-1.10 -I/usr/include/eigen3 -I/opt/ros/noetic/include)
env -u LD_LIBRARY_PATH g++ "${c[@]}" "$b/research_pipeline.cpp" "$base/tracker.o" -L"$runtime/devel/lib" "-Wl,-rpath,$runtime/devel/lib" -lndt_omp -L/opt/ros/noetic/lib -Wl,-rpath,/opt/ros/noetic/lib -lrostime -lroscpp -lpcl_filters -lpcl_registration -lpcl_io -lpcl_common -lpcl_kdtree -lpcl_search -lcrypto -o "$b/causal"
