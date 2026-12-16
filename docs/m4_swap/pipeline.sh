set -euo pipefail
cd "$(dirname "$0")"
b=../../run
exec 9>"$b/swap.lock"
flock -n 9 || exit 10
while [[ -n "${1:-}" ]] && ps -p "$1" -o args= | grep -q '[f]etch_ranges.py'; do sleep 30;done
for workers in 32 16 8;do
 if python3 -Bu ~/m8_full_ws/docs/m8_full/fetch_ranges.py "$b" --workers "$workers" >>"$b/retry-$workers.log" 2>&1;then break;fi
 if [[ "$workers" == 8 ]];then echo BLOCKED_TRANSFER;exit 1;fi
done
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
sha256sum -c ../m4_deskew/BUILD.sha256
sha256sum -c INPUT.sha256
python3 -Bu "$b/prepare_rt.py" decode
python3 -Bu "$b/times.py"
( cd "$b";sha256sum */scans.tsv */anchor.tsv */imu.tsv */gyro */*.pcd */*.pcd.time > inputs.sha256 )
python3 -Bu "$b/execute.py"
python3 -Bu "$b/evaluate_rt.py"
python3 -Bu "$b/evidence.py"
( cd "$b";sha256sum --quiet -c inputs.sha256
tar -czf ../docs/m4_swap/archive/receipts.tar.gz objects.tsv inputs.sha256 {east,west}/{contract.json,integrity.csv,map_receipt.json,anchor.tsv,gyro,identity.csv} {smoke,full}/*/{receipt,states} {smoke,full}/*.{time,log} smoke/*/{frames.csv,desk.csv} full/*/stats )
echo VERIFIED
