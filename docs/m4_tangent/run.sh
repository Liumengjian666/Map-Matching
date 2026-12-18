set -euo pipefail
h=$HOME/m4_handoff_ws
s=$HOME/shield1_mechanism_ws/run
export LD_LIBRARY_PATH=$HOME/m3_r2_ws/run/ceres_install/lib:/opt/ros/noetic/lib OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=1
unset FIRST_AUDIT OMIT_TANGENT M4_QUERY_TRACE
cd ../../run
d=$1
limit=20
case $d in
 on) export FIRST_AUDIT=on/first.csv;;
 off) export FIRST_AUDIT=off/first.csv OMIT_TANGENT=1;;
 full) export OMIT_TANGENT=1;limit=0;;
 *) exit 1;;
esac
mkdir "$d"
/usr/bin/time -v -o "$d/resources" ./ukf_handoff "$s/shield1_cached.bag" "$s/fixed/prior_ndt_15cm.pcd" "$s/fixed/prior_bievr_observed.bin" "$HOME/m4_shield1_ws/run/centroids.bin" "$h/run/short/handoff.txt" "$d" F "$limit" 8 >"$d/log" 2>&1
cmp "$d/common_state.txt" "$h/run/full/common_state.txt"
