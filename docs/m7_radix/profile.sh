set -eu
sha256sum -c profilebuild.sha256
export LC_ALL=C OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LD_LIBRARY_PATH=/opt/ros/noetic/lib LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 POINT_SEED=7
unset REPLAY85 GEOMETRY R9_AUDIT R9_LEGACY
root=$(realpath ../../run)
d=$HOME/m4_deskew_ws/run
for k in east west;do
 (cd "$d/smoke/$k-input" && "$root/profilebuild/causal" "$d/$k" "$d/$k/map.pcd" H0c 0 "$root/profile-$k")
 cmp "$root/profile-$k/zero" "$HOME/m7_early_ws/run/smoke/${k}_H7/zero"
 cp "$root/profile-$k/desk.csv" "$k-profile.csv"
done
