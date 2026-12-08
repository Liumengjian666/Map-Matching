# 复现

准备隔离工作区。Shield1 地图、质心和已验收状态只从旧资产读入。分支使用此前工具链中的 NDT-OMP、BIEVR 及原 UKF，额外编译 VGICP。

```bash
cd /home/jian/m4_surface_ws && mkdir -p run && ln -s /home/jian/m4_handoff_ws/run/BIEVR run/BIEVR && ln -s /home/jian/m4_handoff_ws/run/tracker run/tracker && git clone https://github.com/koide3/fast_gicp.git run/fast_gicp && git -C run/fast_gicp checkout --detach 0e7ec1441c99f7be453db2ea216d5de029387417
cd /home/jian/m4_surface_ws && cmake -S run/fast_gicp -B run/vgicp_build -DBUILD_VGICP_CUDA=OFF -DBUILD_apps=OFF -DCMAKE_BUILD_TYPE=Release && cmake --build run/vgicp_build -j 3 && bash docs/m4_surface_ndt/build.sh && bash docs/m4_surface_ndt/test.sh
cd /home/jian/m4_surface_ws && bash docs/m4_surface_ndt/run.sh native A 25
cd /home/jian/m4_surface_ws && bash docs/m4_surface_ndt/run.sh early FGV 200
cd /home/jian/m4_surface_ws && M4_SURFACE_DIAG=1 M4_LATE_FORK=2524 bash docs/m4_surface_ndt/run.sh late FDGV 2624
cd /home/jian/m4_surface_ws && M4_SURFACE_DIAG=1 bash docs/m4_surface_ndt/run.sh geometry F 2624 && python3 docs/m4_surface_ndt/evaluate.py "$PWD" && python3 docs/m4_surface_ndt/plot_support.py "$PWD"
```

正常回归仅用独立 DIFF 建图走航。沿用已冻结的地图点投影、点时、外参、参考时标和原点，输出逐点真实测距用于作者加权。测试使用另一采集 OMNI，测试数据和动捕轨迹不参与构图。三窗的唯一初值继承既有协议中的预定首帧动捕种子。即使在该有利的初始条件下，三窗误差仍未达标；无测试参考种子的正常系统验收仍 BLOCKED。

```bash
cd /home/jian/m4_surface_ws && mkdir -p run/normal && source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/m4_surface_ndt/project_diff.py /home/jian/rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1 run/normal/diff_points.bin
cd /home/jian/m4_surface_ws && LD_LIBRARY_PATH=/home/jian/m3_r2_ws/run/ceres_install/lib:${LD_LIBRARY_PATH:-} /usr/bin/time -v -o run/normal/tracking_resources.txt run/surface_ndt iilabs /home/jian/p64_r3_q11_r5_t13_ws/run/iilabs_map/map.pcd run/normal/diff_points.bin /home/jian/p64_r3_q11_r5_t11_ws/run/assets run/normal && python3 docs/m4_surface_ndt/normal_evaluate.py "$PWD"
```
