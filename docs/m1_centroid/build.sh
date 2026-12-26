set -eu
b=../../run/build
mkdir -p "$b"
o=$HOME/m7_radix_ws/run/build
sed "s@../../run/build@$o@" ../m7_radix/build.sha256 |sha256sum -c -
cp "$o"/{causal.cpp,compile,link,bridge.h,motion.hpp,budget.hpp,radix.hpp,balance.hpp,mix.o} "$b/"
cmp "$b/budget.hpp" ../m4_budget/budget.hpp
cmp "$b/radix.hpp" ../m7_radix/radix.hpp
python3 patch.py
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
bash "$b/link" "$b"
sha256sum "$b"/{causal.cpp,driver.o,link,mix.o,causal,compile,balance.hpp,motion.hpp,control.hpp} >BUILD.sha256
