set -eu
b=../../run/build
mkdir -p "$b"
d=$HOME/m4_deskew_ws/run
sed "s@../../run/@$d/@" ../m4_deskew/BUILD.sha256|sha256sum -c -
grep kernel.cpp ../m4_geo/BUILD.sha256|sed "s@../../run/@$HOME/m4_geo_ws/run/@"|sha256sum -c -
grep causal.cpp ../m7_radix/build.sha256|sed "s@../../run/@$HOME/m7_radix_ws/run/@"|sha256sum -c -
cp "$d"/build/{causal.cpp,compile,link,bridge.h,motion.hpp} "$b/"
python3 driver.py
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
python3 kernel.py
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -c "$b/kernel.cpp" -o "$b/mix.o"
bash "$b/link" "$b"
sha256sum "$b"/{driver.o,link,kernel.cpp,mix.o,causal,causal.cpp} >BUILD.sha256
