#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
upstream=/home/jian/m4_handoff_ws/run/BIEVR/BIEVR/include
g++ -std=c++2a -fconcepts -O1 -I"$upstream" -I/usr/include/eigen3 docs/m3_r4_cdma/measure_rss.cpp -o run/measure_rss
out=docs/m3_r4_cdma/ISOLATED_ATTRIBUTE_RSS.csv
printf 'site,payload_bytes,rss_before_KiB,rss_after_KiB,rss_delta_KiB\n' > "$out"
for site in shield iilabs; do
  printf '%s,' "$site" >> "$out"
  run/measure_rss "run/attrs_$site/attr_A.bin" >> "$out"
done
