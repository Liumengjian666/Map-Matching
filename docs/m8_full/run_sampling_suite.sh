#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."

dataset=${1:?dataset must be Boreas or FusionPortable}
input=$(realpath "${2:?ordered scan input directory required}")
map=$(realpath "${3:?frozen map required}")
reference=$(realpath "${4:?offline evaluation reference required}")
out_root=$(realpath -m "${5:?new output root required}")

case "$dataset" in
  Boreas) expected=8866 ;;
  FusionPortable) expected=5726 ;;
  *) echo "unsupported dataset: $dataset" >&2; exit 2 ;;
esac
count=$(wc -l < "$input/scans.tsv")
test "$count" -eq "$expected"
test -s "$map"
test -s "$reference"
mkdir -p "$out_root/baselines" "$out_root/metrics"

runner=$(realpath run/build/causal)
runner_sha=$(sha256sum "$runner" | awk '{print $1}')
manifest="$out_root/input.sha256"
printf '%s  %s\n' \
  "$(sha256sum "$input/scans.tsv" | awk '{print $1}')" "$input/scans.tsv" \
  "$(sha256sum "$map" | awk '{print $1}')" "$map" \
  "$(sha256sum "$reference" | awk '{print $1}')" "$reference" \
  "$runner_sha" "$runner" > "$manifest.new"
if [[ -e "$manifest" ]]; then
  cmp -s "$manifest" "$manifest.new" || { echo "input or runner hash differs from this output root" >&2; exit 3; }
  rm "$manifest.new"
else
  mv "$manifest.new" "$manifest"
fi

completed=()
for arm in A M1 random7 voxel random19 random31 RMS; do
  out="$out_root/baselines/$arm"
  if [[ -e "$out" ]]; then
    test -s "$out.time.txt" && grep -q 'Exit status: 0' "$out.time.txt" || { echo "refusing incomplete existing output: $out" >&2; exit 4; }
    test "$(($(wc -l < "$out/trajectory.csv") - 1))" -eq "$count" || { echo "frame count mismatch in existing output: $out" >&2; exit 5; }
  else
    bash docs/m8_full/run_case.sh "$input" "$map" "$out" "$arm" "$count"
  fi
  completed+=("$arm")
  /usr/bin/python3 docs/m8_full/evaluate.py "$dataset" "$input" "$map" "$reference" "$out_root/baselines" "$out_root/metrics" "${completed[@]}"
done

printf 'completed dataset=%s scans=%s runner_sha256=%s output=%s\n' "$dataset" "$count" "$runner_sha" "$out_root"
