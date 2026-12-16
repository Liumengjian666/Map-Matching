set -eu
b=../../run/build
cp ~/m4_geo_ws/run/build/{mix.o,bridge.h,link} "$b/"
cp ~/m4_corridor_ws/run/build/compile "$b/"
cp motion.hpp "$b/"
grep -E 'mix.o|/link$' ../m4_geo/BUILD.sha256 | sha256sum -c -
g++ -std=c++17 -I/usr/include/eigen3 test.cpp -o "$b/test"
"$b/test"
{ head -192 ../m4_r6/causal.cpp; head -9 ../m4_r8/entry.inc; cat deskew.inc; sed '/auto frames=file/i\  auto desk=file(out/"desk.csv","timestamp,raw_count,age_ns,tmin,tmax,speed,omega,delta_mean,delta_max,front_ms");std::ifstream rate(dir/"gyro");
s/auto scan=downsample(raw);/uint64_t mid,last;Eigen::Vector3d w;need(bool(rate>>mid>>last>>w.x()>>w.y()>>w.z())\&\&mid==ns\&\&last<=mid,"gyro time"); auto scan=correct63(raw,dir\/(scan_file+".time"),tracker.logged_mean(),w,desk,ns,last,stop==20);/' ../m4_corridor/driver.inc; } > "$b/causal.cpp"
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
bash "$b/link" "$b"
sha256sum "$b"/{causal.cpp,causal,driver.o,mix.o,compile,link} "$m8_frozen/tracker.o" >BUILD.sha256
