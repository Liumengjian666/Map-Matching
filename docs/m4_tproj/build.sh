source ../m3_tangent_rt/config.sh
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
f=../../run/fixedbuild
mkdir -p "$f"
cp ~/m3_tangent_rt_ws/run/build/{driver.o,mix.o,bridge.h,compile,link,motion.hpp} "$b/"
grep -E '(driver|mix).o' ../m3_tangent_rt/BUILD.sha256|sha256sum -c -
python3 generate.py
g++ -I. -I"$b" "$b/ls.cpp" "${opts[@]}" -c -o "$b/ls.o"
cp "$b"/{mix.o,bridge.h,compile,link,motion.hpp,ls.o} "$f/"
bash ../../run/shield.sh other &
pid=$!
bash "$f/compile" "$f" && bash "$f/link" "$f" && bash "$b/link" "$b"
wait "$pid"
sha256sum "$b"/{ls.cpp,ls.o,qualify.hpp,ablate.cpp,causal} "$f"/{causal.cpp,causal} ../../run/ukf_handoff >BUILD.sha256
