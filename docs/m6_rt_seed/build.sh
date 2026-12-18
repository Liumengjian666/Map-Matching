set -euo pipefail
d=/home/jian/m4_deskew_ws
b=../../run/build
mkdir -p "$b"
cp "$d"/run/build/{compile,link,mix.o,bridge.h,motion.hpp,causal.cpp} "$b/"
(cd "$d/docs/m4_deskew" && sha256sum -c BUILD.sha256)
sed -i '/^struct Dispatch :/i void initSeed(const float*,int,int,const char*);\nvoid guide(const float*,int,int,const float*,float*);
s/actual->align(output,init);/Pose local=init; guide(\&input_->front().x,input_->size(),sizeof(Point)\/4,init.data(),local.data()); actual->align(output,local);/
 /auto target=load(argv\[2\]);/a\  initSeed(\&target->front().x,target->size(),sizeof(Point)\/4,argv[5]);
' "$b/causal.cpp"
grep 'initSeed\|guide(' "$b/causal.cpp"
sed -i 's@"$out/mix.o"@"$out/mix.o" "$out/guide.o"@' "$b/link"
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
