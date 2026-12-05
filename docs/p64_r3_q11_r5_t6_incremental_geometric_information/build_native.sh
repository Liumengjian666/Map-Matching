#!/usr/bin/env bash
set -euo pipefail
base=$1
out=$2
here=$(cd "$(dirname "$0")" && pwd)
t3=$(cd "$here/../p64_r3_q11_r5_t3_strong_fine_coupling" && pwd)
t4=$(cd "$here/../p64_r3_q11_r5_t4_bias_aware_fine_localization" && pwd)
t5=$(cd "$here/../p64_r3_q11_r5_t5_geometric_discrimination_recovery" && pwd)
env -u LD_LIBRARY_PATH g++ -std=c++17 -O1 -DNDEBUG -fopenmp -I"$t3" -I"$t4" -I"$t5" -I"$base/src/ndt_omp/include" -I/usr/include/pcl-1.10 -I/usr/include/eigen3 "$here/native.cpp" -L"$base/devel/lib" "-Wl,-rpath,$base/devel/lib" -lndt_omp -lpcl_filters -lpcl_registration -lpcl_io -lpcl_common -lpcl_kdtree -lpcl_search -o "$out"
