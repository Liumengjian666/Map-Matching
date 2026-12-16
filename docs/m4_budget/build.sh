set -eu
b=../../run/build
cp ~/m4_deskew_ws/run/build/{driver.o,bridge.h,link} "$b/"
cp ~/m4_geo_ws/run/build/kernel.cpp "$b/"
grep 'kernel.cpp' ../m4_geo/BUILD.sha256 | sha256sum -c -
grep -E 'driver.o|tracker.o|link$' ../m4_deskew/BUILD.sha256 |sha256sum -c -
cp budget.hpp "$b/"
g++ -std=c++17 -O3 test.cpp -o "$b/test"
"$b/test"
python3 -B generate.py
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -c "$b/kernel.cpp" -o "$b/mix.o"
env root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream bash "$b/link" "$b"
sha256sum "$b"/{driver.o,link,kernel.cpp,mix.o,causal} >BUILD.sha256
