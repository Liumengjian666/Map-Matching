#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export LD_LIBRARY_PATH=/opt/ros/noetic/lib
export LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0
exec python3 "$here/run.py" "$@"
