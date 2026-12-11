#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
upstream=/home/jian/m4_handoff_ws/run/BIEVR/BIEVR/include
g++ -std=c++2a -fconcepts -O2 -DNDEBUG -I"$upstream" -I/usr/include/eigen3 docs/m3_frozen_map_closure/gradient_cache_bench.cpp -ltbb -o run/gradient_cache_bench
awk 'FNR>1 || NR==1' run/early/point_details.csv run/late/point_details.csv > run/shield_point_details.csv
run/gradient_cache_bench /home/jian/shield1_mechanism_ws/run/fixed/prior_bievr_observed.bin run/shield_point_details.csv docs/m3_frozen_map_closure/OFFLINE_GRADIENT_BENCHMARK.csv
