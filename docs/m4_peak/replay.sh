set -euo pipefail
dest=../../run
data=/home/jian/m8_full_ws/run/fp_complete
map=/home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd
sha256sum -c BUILD.sha256
for shift in 0 1 -1;do
 for arm in Peak Shuffle;do
 out=$dest/${arm}_$shift
 test ! -e "$out"
 echo "$out"
 /usr/bin/time -v -o "$out.time" env -u R9_AUDIT -u R9_LEGACY -u R9_SEED_ONLY GEOMETRY="$arm" LC_ALL=C OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 $dest/build/causal "$data" "$map" H1c "$shift" "$out" >"$out.log" 2>&1
 cmp "$out/states" ~/m4_corridor_ws/run/H1c_$shift/states
 test "$(wc -l < "$out/frames.csv")" = 608
 test "$(wc -l < "$out/selection.csv")" = 608
 done
done
