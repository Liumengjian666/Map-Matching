#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
case "$1" in
  J) ;;
  J_fast)
    test -s "$root/run/ndt_fast/libndt_fast.so"
    export LD_PRELOAD="$root/run/ndt_fast/libndt_fast.so${LD_PRELOAD:+:$LD_PRELOAD}"
    ;;
  *) exit 2 ;;
esac
shift
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
exec "$root/run/lean" live "$@"
