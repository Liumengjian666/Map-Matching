# 复现实验

在独立研究工作区运行。环境为 ROS1 Noetic、作者 Ceres 2.2 依赖、已装 Livox CustomMsg、PCL 和此前 M0 的 NDT-OMP 构建。另需 Python 的 numpy、scipy、pandas、evo 与 matplotlib。公用依赖地址写在构建脚本中。本地获得的 4.5 GB 原始 bag 为 SHA-256 `162ed09ab6b262f89ac46c45bac36ad2335a6f869b360b80d80ddf59d0b22091`。如用本地缓存，先比较该哈希。

```bash
docs/shield1_mechanism/build_author.sh
docs/shield1_mechanism/build_fixed.sh
source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/shield1_mechanism/split_bag.py /home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag run/outbound.bag
docs/shield1_mechanism/run_author.sh B /home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag 11701
docs/shield1_mechanism/run_author.sh C /home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag 11702
docs/shield1_mechanism/run_author.sh A /home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag 11703
docs/shield1_mechanism/run_author.sh prefix run/outbound.bag 11704
docs/shield1_mechanism/run_author.sh frozen_seed /home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag 11705
docs/shield1_mechanism/run_author.sh D_timing run/outbound.bag 11706
mkdir -p run/fixed && LD_LIBRARY_PATH="$PWD/run/install/lib:/home/jian/m3_r2_ws/run/ceres_install/lib" taskset -c 0-3,12-15 run/fixed_map run/prefix/capture.bin run/frozen_seed/capture.bin run/fixed
python3 docs/shield1_mechanism/analyze.py odometry run /home/jian/p64_r3_q11_r5_t12_ws/run/assets/Shield_tunnel1.txt docs/shield1_mechanism
python3 docs/shield1_mechanism/analyze.py frozen run /home/jian/p64_r3_q11_r5_t12_ws/run/assets/Shield_tunnel1.txt docs/shield1_mechanism
```

ROS1 原始回放走作者 bag 节点，公开 LiDAR/IMU 话题进入原版前端，作者原有调试话题仍正常发布。固定地图验证是给定共同因果预测的独立 C++ 实验接口。它未替换稳定 ROS1 定位栈，也未改 UKF。
