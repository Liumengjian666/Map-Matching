set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
sha256sum -c BUILD.sha256
python3 -Bu execute.py
python3 -B ../m4_rt/evaluate_rt.py
python3 -B ../m4_rt/evidence.py
