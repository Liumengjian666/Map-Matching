#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
base="$here/../p64_r3_q11_r5_t13_tunnel_failure_prevention"
runner=${M0_RUNNER:-$(realpath -m "$here/../../run/m0-build")/causal}
exec env T13_RUNNER="$runner" T13_POLICY=A T13_OFFSET=0 T13_WARMUP=0 T13_TRACE=0 "$base/run_case.sh" "$1" "$2" "$3" A
