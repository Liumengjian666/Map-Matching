#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
base=${T13_T12_RUN:-/home/jian/p64_r3_q11_r5_t12_ws/run}
work=$(cd "$here/../.." && pwd)
cd "$work"
mkdir -p run/diagnostics
jobs=()
start() {
  local core=$1
  shift
  taskset -c "$core" "$here/run_case.sh" run/prefix "$base/enwide_survey_aided/target" "run/diagnostics/$@" &
  jobs+=("$!")
}
T13_TRACE=1 start 0 A A
T13_TRACE=1 start 2 T10 T10
start 4 C18 A 18 IMU
start 6 C20 A 20 IMU
start 8 C21 A 21 IMU
start 10 D20 A 20 SHADOW
start 12 K K
status=0
for p in "${jobs[@]}"; do wait "$p" || status=1; done
exit "$status"
