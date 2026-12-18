set -euo pipefail
dest=../../run
data=/home/jian/m8_full_ws/run/fp_complete
map=/home/jian/p64_r3_q11_r5_ws/run/corridor_complete/ndt_map_v015.pcd
sha256sum -c BUILD.sha256
for shift in 0 1 -1 0.9 -0.9; do
 for arm in H0c H1c G0 G1; do
  opt=()
  case "$arm" in
   H*) [[ "$shift" = *0.9 ]] || continue; mode=$arm;;
   G*) mode=H${arm:1}c; opt=(PEAK_SEED=1);;
  esac
  out=$dest/${arm}_$shift
  test ! -e "$out"
  echo "$out"
  /usr/bin/time -v -o "$out.time" env -u R9_AUDIT -u R9_LEGACY -u R9_SEED_ONLY -u PEAK_SEED "${opt[@]}" LC_ALL=C OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 $dest/build/causal "$data" "$map" "$mode" "$shift" "$out" >"$out.log" 2>&1
  python3 verify.py "$out"
 done
done
