#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "$0")" && pwd)
out=$(realpath -m "${1:?provide a build directory}")
old=${T9_R5_WORKSPACE:-/home/jian/p64_r3_q11_r5_ws}
t8work=${T9_T8_WORKSPACE:-/home/jian/p64_r3_q11_r5_t8_ws}
t8=$(echo "$t8work"/docs/*t8_lightweight*)
runtime=${T9_RUNTIME:-/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime}
mkdir -p "$out"
python3 "$t8/profile_overlay.py" "$old" "$runtime/src/ndt_omp/include" "$out"
t9=$(echo "$d"/../*t9_coupled*)
python3 "$t9/overlay.py" "$out"
t10=$(echo "$d"/../*t10_event*)
python3 "$t10/overlay.py" "$out"
python3 "$d/overlay.py" "$out"
q10=/home/jian/p64_r3_q10_ws
t5=$(echo "$old"/docs/*t5_geometric*)
t4=$(echo "$old"/docs/*t4_bias*)
t3=$(echo "$old"/docs/*t3_strong*)
common=(-std=c++17 -O1 -DNDEBUG -fopenmp -include "$t8/probe.hpp" -include "$t9/t9.hpp" -include "$t10/t10.hpp" -I"$d" -I"$t10" -I"$t9" -I"$out" -I"$t5" -I"$t4" -I"$t3" -I"$q10/run/q10b/build_control_retry" -I"$q10/docs/p64_r3_q10_a_r1_complete_hilti" -I"$q10/docs/p64_r2_q1_candidate_search" -I"$old/docs/p64_r3_q11_r4_map_guided_fine_geometry" -I"$runtime/src/hdl_localization/include" -I"$runtime/src/ndt_omp/include" -I"$runtime/src/ndt_omp/include/pclomp" -I/usr/include/pcl-1.10 -I/usr/include/eigen3 -I/opt/ros/noetic/include)
env -u LD_LIBRARY_PATH g++ "${common[@]}" -c "$out/tracker.cpp" -o "$out/tracker.o"
env -u LD_LIBRARY_PATH g++ "${common[@]}" -c "$d/gicp.cpp" -o "$out/gicp.o"
env -u LD_LIBRARY_PATH g++ "${common[@]}" "$out/causal.cpp" "$out/tracker.o" "$out/gicp.o" -L"$runtime/devel/lib" "-Wl,-rpath,$runtime/devel/lib" -lndt_omp -L/opt/ros/noetic/lib -Wl,-rpath,/opt/ros/noetic/lib -lrostime -lroscpp -lpcl_filters -lpcl_registration -lpcl_io -lpcl_common -lpcl_kdtree -lpcl_search -lcrypto -o "$out/causal"
