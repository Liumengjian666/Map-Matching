#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
cache=$(realpath "${1:?set Boreas cache directory}")
metadata=$(realpath "${2:?set Boreas metadata directory}")
replay="$cache/replay"
out="$cache/baselines"
report="$cache/metrics"
reference="$metadata/boreas-2021-04-08-12-44_lidar_poses.csv"
map="$replay/map.pcd"
exec 9>"$cache/full_replay.lock"
flock -n 9
deadline=$((SECONDS+86400))
while [[ ! -s "$replay/map_receipt.json" || ! -s "$replay/input_receipt.json" ]] || [[ $(find "$replay" -maxdepth 1 -type f -name '*.pcd' -printf . | wc -c) -ne 8867 ]]; do
  if (( SECONDS > deadline )); then
    echo 'Verified full map or 8866 scans not ready after 24 hours' >&2
    exit 1
  fi
  sleep 30
done
test "$(wc -l < "$replay/scans.tsv")" -eq 8866
test "$(sha256sum "$map" | cut -d' ' -f1)" = "$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["sha256"])' "$replay/map_receipt.json")"
for arm in A GICP; do
  if [[ ! -e "$out/$arm" ]]; then
    bash docs/m8_full/run_case.sh "$replay" "$map" "$out/$arm" "$arm" 8866
  fi
  grep -q 'Exit status: 0' "$out/$arm.time.txt"
done
/usr/bin/python3 docs/m8_full/evaluate.py Boreas "$replay" "$map" "$reference" "$out" "$report" A GICP
if ! python3 - "$report/Boreas_A_metrics.json" <<'PY'
import sys,json
a=json.load(open(sys.argv[1]))
sys.exit(0 if a['scans']==8866 and a['reference_pairs']==8866 and a['severe_events']==0 else 1)
PY
then
  echo 'Frozen NDT full tracking did not qualify as a sampling positive control'
  exit 0
fi
arms=(A GICP)
for arm in M1 random7 random19 random31 voxel RMS; do
  if [[ ! -e "$out/$arm" ]]; then
    bash docs/m8_full/run_case.sh "$replay" "$map" "$out/$arm" "$arm" 8866
  fi
  grep -q 'Exit status: 0' "$out/$arm.time.txt"
  arms+=("$arm")
  /usr/bin/python3 docs/m8_full/evaluate.py Boreas "$replay" "$map" "$reference" "$out" "$report" "${arms[@]}"
done
