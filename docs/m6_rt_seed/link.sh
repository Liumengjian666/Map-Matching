set -euo pipefail
b=../../run/build
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
python3 generate.py
g++ -O3 -fopenmp -std=c++17 -I/usr/include/eigen3 -I"$b" -I../m6_seed test.cpp -o "$b/test"
"$b/test" |tee TEST.txt
g++ -O3 -fopenmp -std=c++17 -I/usr/include/eigen3 -c "$b/guide.cpp" -o "$b/guide.o"
bash "$b/link" "$b"
sha256sum "$b"/{driver.o,causal.cpp,guide.cpp,guide.o,mix.o,link,causal} >BUILD.sha256
