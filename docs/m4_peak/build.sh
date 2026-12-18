set -euo pipefail
b=../../run/build
mkdir -p "$b"
cp ~/m4_corridor_ws/run/build/{driver.o,link,bridge.h} "$b/"
cp ~/m4_corridor_ws/run/prefix ../../run/
echo "37b2ba2995d72160ac9800c213a449c80d9a39c2cd5d025881ea62c4f6ebaaaa  ../../run/prefix"|sha256sum -c -
grep -E 'driver.o|tracker.o|/link$' /home/jian/m4_corridor_ws/docs/m4_corridor/BUILD.sha256|sha256sum -c -
python3 -c 'import json,hashlib,pathlib;assert all(hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()==h for p,h in json.load(open("/home/jian/m4_corridor_ws/docs/m4_corridor/inputs.json"))["sha256"].items())'
python3 generate.py
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -c "$b/kernel.cpp" -o "$b/mix.o"
env root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream bash "$b/link" "$b"
sha256sum "$b"/{driver.o,link,kernel.cpp,mix.o,causal} >BUILD.sha256
