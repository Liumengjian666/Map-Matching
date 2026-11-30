# Reproduction and ROS1

Workspace /home/jian/p64_r3_q11_r3_ws. Base 621c1a5dd68fa14c78e86ce961dafc74a1c4ffe6. All run directories are R3 outputs. The inherited NDT scorer and ROS1 Noetic HDL UKF are used without altering the stable project. For the Python matching worker use Open3D 0.19 and one OpenMP/BLAS thread. The input paths describe prepared real LiDAR and IMU, not a prerecorded output track.

```bash
cd /home/jian/p64_r3_q11_r3_ws && mkdir -p run/r3 && docs/p64_r3_q11_r3_discriminative_fine_structure/build.sh run/r3/build
cd /home/jian/p64_r3_q11_r3_ws && OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r3_discriminative_fine_structure/cache_map.py /home/jian/p64_r3_q10_ws/run/r1/full_map/products/geometry_map.pcd run/r3/hilti.npz 106.9 33.9 -.45
cd /home/jian/p64_r3_q11_r3_ws && OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r3_discriminative_fine_structure/cache_map.py /home/jian/p64_r3_q9_ws/run/pairs/W1/dense_target.pcd run/r3/w1.npz -.07 4.79 .34
cd /home/jian/p64_r3_q11_r3_ws && docs/p64_r3_q11_r3_discriminative_fine_structure/replay.sh run/r3
cd /home/jian/p64_r3_q11_r3_ws && docs/p64_r3_q11_r3_discriminative_fine_structure/fallback_replay.sh run/r3
cd /home/jian/p64_r3_q11_r3_ws && docs/p64_r3_q11_r3_discriminative_fine_structure/holdout.sh run/r3 160
cd /home/jian/p64_r3_q11_r3_ws && docs/p64_r3_q11_r3_discriminative_fine_structure/holdout.sh run/r3 1093
cd /home/jian/p64_r3_q11_r3_ws && env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r3_discriminative_fine_structure/fixed_audit.py run/r3 run/r3/fixed
cd /home/jian/p64_r3_q11_r3_ws && env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r3_discriminative_fine_structure/extra_geometry.py run/r3
cd /home/jian/p64_r3_q11_r3_ws && docs/p64_r3_q11_r3_discriminative_fine_structure/baselines.sh run/r3
cd /home/jian/p64_r3_q11_r3_ws && PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages OPENBLAS_NUM_THREADS=1 python3 docs/p64_r3_q11_r3_discriminative_fine_structure/summarize.py run/r3 docs/p64_r3_q11_r3_discriminative_fine_structure && python3 docs/p64_r3_q11_r3_discriminative_fine_structure/pack_report.py docs/p64_r3_q11_r3_discriminative_fine_structure
```

The ROS1 frontend expects prepared scan-start rotation-deskewed xyz and calibrated IMU topics. Use a new output directory. For headless acceptance use `rviz:=false`. Commands use the normal local ROS master.

```bash
cd /home/jian/p64_r3_q11_r3_ws && source /opt/ros/noetic/setup.bash && R3_DIR="$PWD/docs/p64_r3_q11_r3_discriminative_fine_structure/ros1" && ROS_PACKAGE_PATH="$R3_DIR:${ROS_PACKAGE_PATH:-}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 roslaunch "$R3_DIR/r3.launch" runner:="$PWD/run/r3/build/causal" map:=/home/jian/p64_r3_q10_ws/run/r1/full_map/products/map.pcd cache:="$PWD/run/r3/hilti.npz" anchor:=/home/jian/p64_r3_q10_ws/run/r1/qualified/input100/anchor.tsv output:="$PWD/run/r3/live_verified" finish_after_scans:=100
source /opt/ros/noetic/setup.bash && rosbag play -r 2 /home/jian/p64_r3_q10_ws/run/q10b/sensor100.bag
```

The quick CSV exports retain all short-window trajectories and the leading three scored candidates per arm. The corresponding ALL gzip files contain the full unfiltered CSVs, including the 1093-frame runs and complete rankings. The Hilti point subset is derived from Zhang et al., Hilti-Oxford Exp18 and Sheldonian map, CC BY-NC-SA 3.0. The IILABS witnesses are generated locally by the same scripts.

[Hilti dataset and license](https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022)
