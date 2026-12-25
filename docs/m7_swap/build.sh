set -eu
b=../../run/build
d=$HOME/m7_radix_ws/run
sed "s@../../run/@$d/@" ../m7_radix/build.sha256|sha256sum -c -
mkdir -p "$b"
cp "$d"/build/{causal.cpp,compile,link,bridge.h,budget.hpp,radix.hpp,balance.hpp,motion.hpp,mix.o} "$b/"
cmp "$b/budget.hpp" ../m4_budget/budget.hpp
sed -i 's/balance::select(/selectSwap(/g; /Cloud::Ptr early85/i balance::Pick selectSwap(int n,unsigned seed,unsigned frame){if(!std::getenv("UNIFORM_SWAP"))return balance::select(n,seed,frame); auto u=half64::select(n,seed,frame,{},false); balance::Pick x;x.ids=std::move(u.ids);x.digest=u.digest;return x;}' "$b/causal.cpp"
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
bash "$b/link" "$b"
sha256sum "$b"/{causal.cpp,driver.o,link,mix.o,causal,compile,balance.hpp,motion.hpp,budget.hpp,radix.hpp} >build.sha256
