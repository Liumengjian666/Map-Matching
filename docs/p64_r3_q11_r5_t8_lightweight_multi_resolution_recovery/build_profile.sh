#!/usr/bin/env bash
set -euo pipefail
out=$1
old=${2:-/home/jian/p64_r3_q11_r5_ws}
d=$(cd "$(dirname "$0")" && pwd)
q10=/home/jian/p64_r3_q10_ws
runtime=/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime
t5=$(echo "$old"/docs/*t5_geometric*)
t4=$(echo "$old"/docs/*t4_bias*)
t3=$(echo "$old"/docs/*t3_strong*)
python3 "$d/profile_overlay.py" "$old" "$runtime/src/ndt_omp/include" "$out"
common=(-std=c++17 -O1 -DNDEBUG -fopenmp -include "$d/probe.hpp" -I"$out" -I"$t5" -I"$t4" -I"$t3" -I"$q10/run/q10b/build_control_retry" -I"$q10/docs/p64_r3_q10_a_r1_complete_hilti" -I"$q10/docs/p64_r2_q1_candidate_search" -I"$old/docs/p64_r3_q11_r4_map_guided_fine_geometry" -I"$runtime/src/hdl_localization/include" -I"$runtime/src/ndt_omp/include" -I"$runtime/src/ndt_omp/include/pclomp" -I/usr/include/pcl-1.10 -I/usr/include/eigen3 -I/opt/ros/noetic/include)
env -u LD_LIBRARY_PATH g++ "${common[@]}" -c "$out/tracker.cpp" -o "$out/tracker.o"
env -u LD_LIBRARY_PATH g++ "${common[@]}" "$out/causal.cpp" "$out/tracker.o" -L"$runtime/devel/lib" "-Wl,-rpath,$runtime/devel/lib" -lndt_omp -L/opt/ros/noetic/lib -Wl,-rpath,/opt/ros/noetic/lib -lrostime -lroscpp -lpcl_filters -lpcl_registration -lpcl_io -lpcl_common -lpcl_kdtree -lpcl_search -lcrypto -o "$out/causal"
