#!/usr/bin/env bash
set -euo pipefail
out=$1
d=$(cd "$(dirname "$0")" && pwd)
t4=$(cd "$d/../p64_r3_q11_r5_t4_bias_aware_fine_localization" && pwd)
t3=$(cd "$d/../p64_r3_q11_r5_t3_strong_fine_coupling" && pwd)
old=/home/jian/p64_r3_q10_ws
base=$old/run/q10b/build_control_retry
runtime=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime
r4=/home/jian/p64_r3_q11_r4_ws/run/r4/build/research_pipeline.cpp
mkdir -p "$out"
python3 "$t3/instrument.py" "$r4" "$out/causal.cpp"
python3 "$t4/instrument_t4.py" "$out/causal.cpp"
python3 "$d/instrument.py" "$base" "$out"
common=(-std=c++17 -O1 -DNDEBUG -fopenmp -I"$out" -I"$d" -I"$t4" -I"$t3" -I"$base" -I"$old/docs/p64_r3_q10_a_r1_complete_hilti" -I"$old/docs/p64_r2_q1_candidate_search" -I"$PWD/docs/p64_r3_q11_r4_map_guided_fine_geometry" -I"$runtime/src/hdl_localization/include" -I"$runtime/src/ndt_omp/include" -I/usr/include/pcl-1.10 -I/usr/include/eigen3 -I/opt/ros/noetic/include)
env -u LD_LIBRARY_PATH g++ "${common[@]}" -c "$out/tracker.cpp" -o "$out/tracker.o"
env -u LD_LIBRARY_PATH g++ "${common[@]}" "$out/causal.cpp" "$out/tracker.o" -L"$runtime/devel/lib" "-Wl,-rpath,$runtime/devel/lib" -lndt_omp -L/opt/ros/noetic/lib -Wl,-rpath,/opt/ros/noetic/lib -lrostime -lroscpp -lpcl_filters -lpcl_registration -lpcl_io -lpcl_common -lpcl_kdtree -lpcl_search -lcrypto -o "$out/causal"
