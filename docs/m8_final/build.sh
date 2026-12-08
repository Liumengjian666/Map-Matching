#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
root=$PWD
old=/home/jian/m1_r1_ws/run/m1-build
authors=/home/jian/m8_rms_upstream
test "$(git -C "$authors" rev-parse HEAD)" = d9a01440ff27f16dbd246819014b70e9ebfd2538
python3 docs/m8_final/rms_adapt.py "$authors" run/rms
python3 docs/m8_final/adapt_legacy.py "$old/causal.cpp" run/causal.cpp
python3 - "$old" "$root" "$authors" <<'PY'
from pathlib import Path
import sys
old,root,authors=map(Path,sys.argv[1:])
p=(old/'compiler.sh').read_text()
p=p[:p.index('env -u LD_LIBRARY_PATH g++')]
p+='''
env -u LD_LIBRARY_PATH g++ -I"$m8_frozen" "${common[@]}" -I"$root/docs/m8_final" -I"$root/run/rms" -I"$authors/include" -I"$authors/thirdparty/robin-map/include" -I"$m8_frozen" "$out/causal.cpp" "$root/run/rms/rms.cpp" "$authors/src/histogram.cpp" "$m8_frozen/tracker.o" "$m8_frozen/gicp.o" -L"$runtime/devel/lib" "-Wl,-rpath,$runtime/devel/lib" -lndt_omp -L/opt/ros/noetic/lib -Wl,-rpath,/opt/ros/noetic/lib -lrostime -lroscpp -lpcl_filters -lpcl_registration -lpcl_io -lpcl_common -lpcl_kdtree -lpcl_search -lcrypto -o "$out/causal"
'''
(root/'run/compile.sh').write_text(p)
PY
export root authors
export m8_frozen=$old
bash run/compile.sh "$root/run"
