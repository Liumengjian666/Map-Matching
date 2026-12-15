set -euo pipefail
cd "$(dirname "$0")"
b=../../run
exec 9>"$b/rt.lock"
flock -n 9 || exit 10
while [[ -n "${1:-}" ]] && ps -p "$1" -o args= | grep -q '[f]etch_ranges.py'; do sleep 30;done
for workers in 20 12 8;do
 date
 if python3 -Bu ~/m8_full_ws/docs/m8_full/fetch_ranges.py "$b" --workers "$workers" >>"$b/retry-$workers.log" 2>&1;then
  date
  export PYTHONUNBUFFERED=1
  bash pipeline.sh
  date
  exit 0
 fi
done
echo BLOCKED_INCOMPLETE_TRANSFER
exit 1
