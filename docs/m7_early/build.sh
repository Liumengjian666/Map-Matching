set -eu
b=../../run/build
mkdir -p "$b"
a=$HOME/m4_balance_ws/run
d=$HOME/m4_deskew_ws/run
for pair in "m4_balance $a" "m4_deskew $d"; do
 set -- $pair
 sed "s@../../run/@$2/@" ../$1/BUILD.sha256 | sha256sum -c -
done
cp "$a"/build/{causal.cpp,motion.hpp,compile,link,bridge.h,budget.hpp,balance.hpp} "$b/"
cmp "$b/balance.hpp" ../m4_balance/balance.hpp
cmp "$b/budget.hpp" ../m4_budget/budget.hpp
cp "$d/build/mix.o" "$b/"
g++ -std=c++17 -O3 -I"$b" ../m4_balance/test.cpp -o "$b/test"
"$b/test"
python3 -B generate.py
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
bash "$b/link" "$b"
sha256sum "$b"/{causal.cpp,driver.o,link,mix.o,causal,compile,motion.hpp} >BUILD.sha256
