set -euo pipefail
dest=../../run
data=/home/jian/m8_full_ws/run/fp_complete
map=/home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd
sha256sum -c BUILD.sha256
python3 -c 'import json,hashlib,pathlib;assert all(hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()==h for p,h in json.load(open("/home/jian/m4_corridor_ws/docs/m4_corridor/inputs.json"))["sha256"].items())'
for shift in 0 0.9 -0.9; do
 out=$dest/held_$shift
 test ! -e "$out"
 echo "$out"
 /usr/bin/time -v -o "$out.time" env -u GEOMETRY -u R9_AUDIT -u R9_LEGACY -u R9_SEED_ONLY PEAK_SEED=1 LC_ALL=C OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 $dest/build/causal "$data" "$map" A "$shift" "$out" >"$out.log" 2>&1
 cmp "$out/states" ~/m6_seed_ws/run/G0_$shift/states
 for f in seed validation frames;do test "$(wc -l < "$out/$f.csv")" = 608; done
done
