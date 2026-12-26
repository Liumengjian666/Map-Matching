set -euo pipefail
b=../../run/build
mkdir -p "$b"
old=$HOME/m4_resp_ws/run/build
sed "s@../../run/build@$old@" ../m4_resp/BUILD.sha256|sha256sum -c -
cp "$old"/{bridge.h,link,driver.o} "$b/"
python3 kernel.py
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -c "$b/kernel.cpp" -o "$b/mix.o"
bash "$b/link" "$b"
sha256sum "$b"/{driver.o,link,bridge.h,kernel.cpp,mix.o,causal} >BUILD.sha256
