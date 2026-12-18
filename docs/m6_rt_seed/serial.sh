set -euo pipefail
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
sha256sum -c BUILD.sha256
python3 -Bu run.py | tee RUN.log
