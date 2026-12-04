#!/usr/bin/env bash
set -euo pipefail
base=$1
output=$2
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
env -u LD_LIBRARY_PATH g++ -std=c++17 -O1 -DNDEBUG -fopenmp -I"$base/src/ndt_omp/include" -I/usr/include/pcl-1.10 -I/usr/include/eigen3 "$here/native_probe.cpp" -L"$base/devel/lib" "-Wl,-rpath,$base/devel/lib" -lndt_omp -lpcl_filters -lpcl_registration -lpcl_io -lpcl_common -lpcl_kdtree -lpcl_search -o "$output"
