set -eu
b=../../run/build
mkdir -p "$b"
a=$HOME/m4_resp_ws/run
sed "s@../../run/@$a/@" ../m4_resp/BUILD.sha256|sha256sum -c -
grep kernel.cpp ../m4_geo/BUILD.sha256|sed "s@../../run/@$HOME/m4_geo_ws/run/@"|sha256sum -c -
cp "$a"/build/{driver.o,bridge.h,link,causal.cpp} "$b/"
python3 generate.py
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -c "$b/kernel.cpp" -o "$b/mix.o"
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/link" "$b"
sha256sum "$b"/{driver.o,link,kernel.cpp,mix.o,causal,causal.cpp} >BUILD.sha256
