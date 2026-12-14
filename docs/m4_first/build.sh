set -euo pipefail
b=../../run/build
mkdir -p "$b"
cp ~/m4_corridor_ws/run/build/{driver.o,link,bridge.h} "$b/"
cp ~/m4_corridor_ws/run/prefix ../../run/
echo "37b2ba2995d72160ac9800c213a449c80d9a39c2cd5d025881ea62c4f6ebaaaa  ../../run/prefix"|sha256sum -c -
grep -E 'driver.o|tracker.o|/link$' ../m4_corridor/BUILD.sha256|sha256sum -c -
python3 -c 'import json,hashlib,pathlib;assert all(hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()==h for p,h in json.load(open("../m4_corridor/inputs.json"))["sha256"].items())'
sed -e '1i#include <filesystem>' -e 's/^void build8(/void buildBase(/' -e 's/^Receipt align8(\(.*\)float\*out){/Receipt solve(\1float*out,int limit){/' -e 's/j<35/j<limit/' ../m4_r9/mix9.cpp > "$b/kernel.cpp"
cat guided.inc >> "$b/kernel.cpp"
g++ -std=c++17 -O3 -fopenmp -I/usr/include/eigen3 -c "$b/kernel.cpp" -o "$b/mix.o"
env root=/home/jian/m8_full_ws m8_frozen=/home/jian/m1_r1_ws/run/m1-build authors=/home/jian/m8_rms_upstream bash "$b/link" "$b"
sha256sum "$b"/{driver.o,link,kernel.cpp,mix.o,causal} >BUILD.sha256
