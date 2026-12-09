#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
cache=$(realpath "${1:?set Boreas cache}")
metadata=$(realpath "${2:?set metadata path}")
fetching=${3:-0}
mapping=${4:-0}
decoding=${5:-0}
replay="$cache/replay"
exec 7>"$cache/managed.lock"
flock -n 7
wait_pid() {
  local process=$1
  while [[ "$process" != 0 ]] && kill -0 "$process" 2>/dev/null &&
        [[ $(ps -p "$process" -o stat=) != Z* ]]; do
    sleep 15
  done
}
(
  wait_pid "$fetching"
  python3 docs/m8_full/fetch.py "$cache" "$metadata" 80
) > "$cache/managed_fetch.log" 2>&1 &
(
  wait_pid "$mapping"
  if [[ ! -s "$replay/map_receipt.json" ]]; then
    python3 docs/m8_full/prepare.py "$cache" "$metadata" "$replay" map
  fi
) > "$cache/managed_map.log" 2>&1 &
(
  wait_pid "$decoding"
  if [[ $(find "$replay" -maxdepth 1 -type f -name '*.pcd' ! -name map.pcd -printf . | wc -c) -ne 8866 ]]; then
    python3 docs/m8_full/prepare.py "$cache" "$metadata" "$replay" scans
  fi
) > "$cache/managed_scans.log" 2>&1 &
M8_STREAM_A=1 bash docs/m8_full/run_boreas_full.sh "$cache" "$metadata"
wait
