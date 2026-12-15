set -euo pipefail
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
b=../../run
sha256sum -c DEPENDENCIES.sha256
python3 -B prepare_rt.py decode
python3 -B launch.py
python3 -B evaluate_rt.py
if test -f $b/allow_shuffle;then
 python3 -B launch.py shuffle
 python3 -B evaluate_rt.py
fi
