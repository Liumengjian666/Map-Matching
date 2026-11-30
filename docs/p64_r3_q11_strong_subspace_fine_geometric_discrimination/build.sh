#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
runtime=${P64_NDT_RUNTIME:-/home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_051_runtime}
headers=${P64_R1_HEADERS:-/home/jian/p64_r3_q10_ws/run/r1/equiv_build}
env -u LD_LIBRARY_PATH g++ -std=c++17 -O2 -DNDEBUG -shared -fPIC -fopenmp -I"$headers" -I"$runtime/src/ndt_omp/include" -I/usr/include/eigen3 -I/usr/include/pcl-1.10 "$here/native.cpp" -L"$runtime/devel/lib" "-Wl,-rpath,$runtime/devel/lib" -lndt_omp -lpcl_filters -lpcl_registration -lpcl_io -lpcl_common -lpcl_kdtree -lpcl_search -o "$1"
