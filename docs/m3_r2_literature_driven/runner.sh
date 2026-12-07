#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
export LD_LIBRARY_PATH="$root/run/ceres_install/lib:${LD_LIBRARY_PATH:-}"
exec "$root/run/verified/causal" "$@"
