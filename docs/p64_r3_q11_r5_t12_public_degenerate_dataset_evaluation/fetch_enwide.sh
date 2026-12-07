#!/usr/bin/env bash
set -euo pipefail
output=$(realpath -m "${1:?provide the asset directory}")
sequence=${2:?provide s or d}
case "$sequence" in
    s) bag=2023-08-08-17-12-37-tunnel_s.bag; size=14983936757;;
    d) bag=2023-08-08-17-50-31-tunnel_d.bag; size=7485669675;;
    *) exit 2;;
esac
base=https://libdrive.ethz.ch/public.php/dav/files/TaWP9QcSnR2Pz9Z
mkdir -p "$output"
dest="$output/tunnel_${sequence}.bag"
exec 9>"$dest.lock"
flock -n 9
if [[ ! -f "$dest" ]]; then
    stalled=0
    touch "$dest.part"
    while (( $(stat -c %s "$dest.part") < size )); do
        before=$(stat -c %s "$dest.part")
        curl --fail --location --silent --show-error --connect-timeout 20 --max-time 320 \
             --continue-at - "$base/tunnel_$sequence/$bag" --output "$dest.part" || true
        after=$(stat -c %s "$dest.part")
        printf '%s %s %s/%s\n' "$(date -u +%FT%TZ)" "$sequence" "$after" "$size"
        if (( after <= before )); then
            stalled=$((stalled + 1))
            if (( stalled >= 4 )); then exit 1; fi
            sleep 5
        else
            stalled=0
        fi
    done
    [[ $(stat -c %s "$dest.part") == "$size" ]]
    cmp -s <(head -c13 "$dest.part") <(printf '%s\n' '#ROSBAG V2.0')
    mv "$dest.part" "$dest"
fi
[[ $(stat -c %s "$dest") == "$size" ]]
sha256sum "$dest" > "$dest.sha256"
