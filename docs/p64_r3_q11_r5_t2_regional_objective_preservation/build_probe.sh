#!/usr/bin/env bash
set -euo pipefail
base=$1
out=$2
here=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$out"
python3 "$here/patch_native.py" "$base/src/ndt_omp/include/pclomp" "$out"
env -u LD_LIBRARY_PATH g++ -std=c++17 -O1 -DNDEBUG -fopenmp -I"$out" -I"$base/src/ndt_omp/include" -I/usr/include/pcl-1.10 -I/usr/include/eigen3 "$here/weighted_probe.cpp" -L"$base/devel/lib" "-Wl,-rpath,$base/devel/lib" -lndt_omp -lpcl_filters -lpcl_registration -lpcl_io -lpcl_common -lpcl_kdtree -lpcl_search -o "$out/weighted_probe"
