set -eu
b=../../run/build
cp ~/m4_deskew_ws/run/build/{causal.cpp,motion.hpp,compile} "$b/"
cp ~/m4_budget_ws/run/build/{kernel.cpp,link,bridge.h,budget.hpp} "$b/"
grep -E 'causal.cpp|compile$|tracker.o' ../m4_deskew/BUILD.sha256 |sha256sum -c -
grep -E 'kernel.cpp|link$' ../m4_budget/BUILD.sha256 |sha256sum -c -
cmp "$b/budget.hpp" ../m4_budget/budget.hpp
cp balance.hpp "$b/"
g++ -std=c++17 -O3 -I"$b" test.cpp -o "$b/test"
"$b/test"
python3 -B generate.py
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -c "$b/kernel.cpp" -o "$b/mix.o"
bash "$b/link" "$b"
sha256sum "$b"/{causal.cpp,driver.o,link,kernel.cpp,mix.o,causal} >BUILD.sha256
