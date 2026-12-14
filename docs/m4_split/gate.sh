set -eu
cd "$(dirname "$0")/../.."
export LD_LIBRARY_PATH="/home/jian/m3_r2_ws/run/ceres_install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OMP_NUM_THREADS=8 M2_NATIVE_ON=1
unset M2_SUPPORT_AUDIT M2_REFERENCE_FIXTURE
data=/home/jian/shield1_mechanism_ws/run
mkdir run/gate
/usr/bin/time -v -o run/gate/resource.txt run/native_probe "$data/shield1_cached.bag" "$data/fixed/prior_ndt_15cm.pcd" "$data/fixed/prior_bievr_observed.bin" /home/jian/m4_shield1_ws/run/centroids.bin /home/jian/m4_handoff_ws/run/short/handoff.txt run/gate F 200 8 >run/gate/log 2>&1
