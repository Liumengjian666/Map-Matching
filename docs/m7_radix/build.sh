set -eu
a=$HOME/m7_early_ws/run
d=$HOME/m4_deskew_ws/run
b=../../run/${1:?profilebuild or build}
mkdir -p "$b"
sed "s@../../run/@$a/@" ../m7_early/BUILD.sha256 |sha256sum -c -
sed "s@../../run/@$d/@" ../m4_deskew/BUILD.sha256 |sha256sum -c -
cp "$a"/build/{causal.cpp,motion.hpp,compile,link,bridge.h,budget.hpp,balance.hpp,mix.o} "$b/"
cmp "$b/balance.hpp" ../m4_balance/balance.hpp
cmp "$b/budget.hpp" ../m4_budget/budget.hpp
python3 instrument.py "$b"
if test "$1" = build;then
 python3 radix.py "$b"
 cp ../m4_balance/test.cpp "$b/quota.cpp"
 g++ -std=c++17 -O3 -I"$b" "$b/quota.cpp" -o "$b/quota"
 "$b/quota"
 g++ -std=c++17 -O3 -I"$b" test.cpp -o "$b/test"
 "$b/test"
fi
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
bash "$b/link" "$b"
sha256sum "$b"/{causal.cpp,driver.o,link,mix.o,causal,compile,balance.hpp,motion.hpp} >"$1.sha256"
