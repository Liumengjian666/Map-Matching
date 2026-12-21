set -euo pipefail
python3 -c 'import json;assert json.load(open("corridor.json"))["verdict"]=="PASS"'
b=../../run/rtbuild
mkdir -p "$b"
cp ~/m6_rt_seed_ws/run/build/{driver.o,mix.o,bridge.h,motion.hpp,causal.cpp} "$b/"
cp ../../run/build/{guide.o,hold.o,link} "$b/"
grep -E '/(driver.o|mix.o|causal.cpp)$' ../m6_rt_seed/BUILD.sha256|sed s@run/build/@run/rtbuild/@|sha256sum -c -
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/link" "$b"
sha256sum "$b"/* > RT_BUILD.sha256
for k in east west 14-34 14-38;do ln -s "/home/jian/m4_deskew_ws/run/$k" ../../run/;done
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -Bu rt.py | tee RT.log
