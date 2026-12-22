source ../m3_tangent_rt/config.sh
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
f=../../run/fixedbuild
mkdir -p "$f" "$b"
t=~/m3_tangent_rt_ws/run
d=~/m4_deskew_ws/run
sed "s@../../run/@$t/@" ../m3_tangent_rt/BUILD.sha256 | sha256sum -c -
sed "s@../../run/@$d/@" ../m4_deskew/BUILD.sha256 | sha256sum -c -
cp "$d"/build/{driver.o,bridge.h,link} "$b/"
cp "$t"/fixedbuild/driver.o "$f/"
objcopy --redefine-sym _Z6align8PKfiiS0_Pf=_Z6align9PKfiiS0_Pf --redefine-sym _Z6build8PKfiibPKc=_Z6build9PKfiibPKc "$d/build/mix.o" "$b/mix.o"
sed -n '15,24p' "$src/src/preprocess.cpp" > "$b/structs.h"
sed -n '/Lookup hash for each point based/,/^  points_fine.resize/{ /points_fine.resize/!p; }' "$src/src/preprocess.cpp" > "$b/select.h"
g++ -I"$b" adapter.cpp "${opts[@]}" -c -o "$b/adapter.o"
sed -i 's@-lcrypto@-lcrypto "$out/adapter.o" -L/home/jian/shield1_mechanism_ws/run/install/lib -Wl,-rpath,/home/jian/shield1_mechanism_ws/run/install/lib -Wl,-rpath,/home/jian/m3_r2_ws/run/ceres_install/lib -Wl,-rpath-link,/home/jian/m3_r2_ws/run/ceres_install/lib -lbievr_lio -ltbb -lglog@' "$b/link"
cp "$b"/{mix.o,adapter.o,link} "$f/"
bash "$b/link" "$b" &
pid=$!
bash "$f/link" "$f"
wait "$pid"
sha256sum "$b"/{driver.o,adapter.o,mix.o,causal,select.h,structs.h} "$f"/{driver.o,causal} >BUILD.sha256
