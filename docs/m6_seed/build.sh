set -euo pipefail
b=../../run/build
c=/home/jian/m4_corridor_ws
mkdir -p "$b"
cp "$c"/run/build/{bridge.h,compile,link,causal.cpp,mix.o,driver.o,causal} "$b/"
cp "$c"/run/prefix ../../run/
sha256sum -c "$c"/docs/m4_corridor/BUILD.sha256
echo "37b2ba2995d72160ac9800c213a449c80d9a39c2cd5d025881ea62c4f6ebaaaa  ../../run/prefix"|sha256sum -c -
python3 -c 'import json,hashlib,pathlib;assert all(hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()==h for p,h in json.load(open("/home/jian/m4_corridor_ws/docs/m4_corridor/inputs.json"))["sha256"].items())'
sed -i 's/int sign=std::stoi/float sign=std::stof/' "$b/causal.cpp"
grep -q 'float sign=std::stof' "$b/causal.cpp"
objcopy --redefine-sym _Z6align8PKfiiS0_Pf=_Z8alignRefPKfiiS0_Pf --redefine-sym _Z6build8PKfiibPKc=_Z8buildRefPKfiibPKc "$b/mix.o" "$b/ref.o"
export root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream
bash "$b/compile" "$b"
bash compile_seed.sh
