set -euo pipefail
b=../../run/build
python3 generate.py
for name in hold "$b/guide";do
 g++ -O3 -fopenmp -std=c++17 -I/usr/include/eigen3 -I"$b" -c "$name.cpp" -o "$b/$(basename "$name").o"
done
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/link" "$b"
sha256sum "$b"/{driver.o,causal.cpp,guide.cpp,guide.o,hold.o,mix.o,link,causal} ../m4_r9/mix9.cpp > BUILD.sha256
