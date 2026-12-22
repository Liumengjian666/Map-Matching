set -eu
a=$HOME/m7_radix_ws/run
b=../../run/build
mkdir -p "$b"
d=$HOME/m4_deskew_ws/run
sed "s@../../run/@$a/@" ../m7_radix/build.sha256 |sha256sum -c -
sed "s@../../run/@$d/@" ../m4_deskew/BUILD.sha256 |sha256sum -c -
grep kernel.cpp ../m4_geo/BUILD.sha256|sed "s@../../run/@$HOME/m4_geo_ws/run/@" |sha256sum -c -
cp "$a"/build/{causal.cpp,motion.hpp,compile,link,bridge.h,budget.hpp,balance.hpp,radix.hpp} "$b/"
cp ~/m4_geo_ws/run/build/kernel.cpp "$b/"
python3 generate.py
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b" & pid=$!
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -c "$b/kernel.cpp" -o "$b/mix.o"
wait "$pid"
bash "$b/link" "$b"
sha256sum "$b"/{causal.cpp,driver.o,link,kernel.cpp,mix.o,causal,compile,balance.hpp,motion.hpp,radix.hpp} >build.sha256
