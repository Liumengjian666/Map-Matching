set -euo pipefail
b=../../run/build
mkdir -p "$b"
cp ~/m6_seed_ws/run/build/{causal.cpp,bridge.h,compile} "$b/"
cp ~/m6_rt_seed_ws/run/build/{mix.o,link,guide.cpp} "$b/"
cp ~/m4_corridor_ws/run/prefix ../../run/
echo "37b2ba2995d72160ac9800c213a449c80d9a39c2cd5d025881ea62c4f6ebaaaa  ../../run/prefix"|sha256sum -c -
grep 'causal.cpp' ../m6_seed/BUILD.sha256|sha256sum -c -
grep -E '/mix.o|/link$|guide.cpp' ../m6_rt_seed/BUILD.sha256|sha256sum -c -
sed -i '/^struct Dispatch :/i void initSeed(const float*,int,int,const char*);\nvoid guide(const float*,int,int,const float*,float*);
s/actual->align(output,init);/Pose local=init; guide(\&input_->front().x,input_->size(),sizeof(Point)\/4,init.data(),local.data()); actual->align(output,local);/
 /auto target=load(argv\[2\]);/a\  initSeed(\&target->front().x,target->size(),sizeof(Point)\/4,argv[5]);
' "$b/causal.cpp"
mv "$b/guide.cpp" "$b/oldguide.cpp"
sed -i 's@"$out/guide.o"@"$out/guide.o" "$out/hold.o"@' "$b/link"
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
