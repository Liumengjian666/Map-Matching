#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
r=$(realpath "$1")
q=/home/jian/p64_r3_q10_ws/run/r1
frames=${2:-160}
case "$frames" in 160) folder=heldout;; 1093) folder=full;; *) exit 2;; esac
mkdir -p "$r/$folder/inputs"
inp="$r/$folder/inputs"
base="$q/qualified/input_full"
head -"$frames" "$base/scans.tsv" >"$inp/scans.tsv"
last=$(tail -1 "$inp/scans.tsv" | cut -d' ' -f1)
awk -v last="$last" '$1<=last' "$base/imu.tsv" >"$inp/imu.tsv"
ln -s "$base/anchor.tsv" "$inp/anchor.tsv"
while read -r _ file; do ln -s "$base/$file" "$inp/$file"; done <"$inp/scans.tsv"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0
export R3_SOCKET="$r/$folder/r3.sock" R2_SEARCH_S=1.5
python3 "$d/worker.py" "$R3_SOCKET" "$r/hilti.npz" >"$r/$folder/worker.log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; rm -f "$R3_SOCKET"' EXIT
for _ in $(seq 1 100);do [[ -S "$R3_SOCKET" ]] && break; sleep .1; done
[[ -S "$R3_SOCKET" ]]
for m in H0 H1 H; do
 export R3_BANK=1
 mode=R2_NATIVE
 [[ $m != H0 ]] || export R3_BANK=0
 [[ $m != H ]] || mode=R3_H
 "$r/build/causal" "$inp" "$q/full_map/products/map.pcd" "$r/$folder/$m" "$mode" -1 6 S3 "$d/worker.py" >"$r/$folder/$m.log" 2>&1
done
