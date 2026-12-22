source ../m3_tangent_rt/config.sh
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
f=../../run/fixedbuild
mkdir -p "$f" "$b"
t=~/m3_tangent_rt_ws/run
sed "s@../../run/@$t/@" ../m3_tangent_rt/BUILD.sha256 | sha256sum -c -
cp "$t"/build/{driver.o,bridge.h,compile,link,motion.hpp,mix.o} "$b/"
python3 generate.py
g++ -I. -I"$b" "$b/ls.cpp" "${opts[@]}" -c -o "$b/ls.o"
cp "$b"/{mix.o,bridge.h,compile,link,motion.hpp,ls.o} "$f/"
bash "$b/link" "$b" &
pid=$!
bash "$f/compile" "$f"
bash "$f/link" "$f"
wait "$pid"
sha256sum "$b"/{driver.o,ls.cpp,ls.o,mix.o,causal} "$f"/{causal.cpp,causal} >BUILD.sha256
