set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4 MKL_NUM_THREADS=1 LC_ALL=C LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0
for k in east west;do
 f=../../run/$1/$k
 mkdir -p ../../run/$1
 test ! -e "$f"
 /usr/bin/time -v -o "$f.time" python3 -Bu replay.py "$k" "$1" >"$f.log" 2>&1
 tail -2 "$f.log"
done
