set -euo pipefail
b=../../run/build
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -I"$b" -c seed.cpp -o "$b/seed.o"
ld -r "$b/seed.o" "$b/ref.o" -o "$b/mix.o"
bash "$b/link" "$b"
sha256sum "$b"/{causal.cpp,driver.o,link,ref.o,mix.o,causal} seed.cpp field.inc >BUILD.sha256
