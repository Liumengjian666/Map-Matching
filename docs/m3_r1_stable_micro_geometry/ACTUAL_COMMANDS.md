# 复现命令

工作区和数据目录沿用 T12、Q2、M1、M2。必须先有冻结 M2 的编译产物及其预处理资产。

```bash
cd /home/jian/m3_r1_ws && python3 docs/m3_r1_stable_micro_geometry/map_assets.py /home/jian/p64_r3_q11_r5_t12_ws/run/enwide_survey_aided/georeferenced_batches run/map > run/map.log
cd /home/jian/m3_r1_ws && python3 docs/m3_r1_stable_micro_geometry/map_assets.py /home/jian/p64_r3_q11_r5_t12_ws/run/enwide_survey_aided/georeferenced_batches run/map_ring --annulus > run/map_ring.log
cd /home/jian/m3_r1_ws && python3 docs/m3_r1_stable_micro_geometry/build.py /home/jian/m2_r1_ws/run/build /home/jian/m2_r1_ws/docs/m2_r1_reliable_degeneracy run/build_verified
cd /home/jian/m3_r1_ws && python3 docs/m3_r1_stable_micro_geometry/fixtures.py /home/jian "$PWD/run/fixtures"
cd /home/jian/m3_r1_ws && env LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0 LD_LIBRARY_PATH=/opt/ros/noetic/lib OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 taskset -c 4-5 run/build_verified/causal m3-fixed run/fixtures/bank.tsv run/fixed
cd /home/jian/m3_r1_ws && docs/m3_r1_stable_micro_geometry/run_ros.sh run/ros
cd /home/jian/m3_r1_ws && python3 docs/m3_r1_stable_micro_geometry/analyze.py "$PWD" /home/jian
```

```bash
cd /home/jian/m3_r1_ws && python3 docs/m3_r1_stable_micro_geometry/physical_examples.py "$PWD" /home/jian/p64_r3_q11_r5_t12_ws/run
```
