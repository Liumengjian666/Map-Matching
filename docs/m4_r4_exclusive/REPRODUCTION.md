# 复现共状态支撑实验

环境继承 M2-R2 的 ROS Noetic、Eigen、PCL 1.10、TBB 和 Ceres。作者 Git 对象、缓存录包、冻结地图和因果完整状态交接路径见 [构建脚本](build.sh)、[回放脚本](replay.sh) 与 [冻结输入哈希](MAP_ASSET_SHA256.txt)。

```bash
cd /home/jian/m4_exclusive_ws && bash docs/m4_r4_exclusive/build.sh
```

```bash
cd /home/jian/m4_exclusive_ws && bash docs/m4_r4_exclusive/replay.sh
```

```bash
cd /home/jian/m4_exclusive_ws && python3 docs/m4_r4_exclusive/evaluate_support.py
```

运行器按原 F-ID 从冻结边界依序传播到第 2623 帧。adapt.py 的 18–27 行在 sampleInformed 后、原 F 求解前读取同一世界种子和实际 ID 点序。诊断开关 U_SUPPORT_DIR 仅启用六帧审计。support.hpp 的 Support::write 调用实际细层插值与原生 DIRECT7 的 query。条件参考由独立 U_REFERENCE_FIXTURE 传入，仅诊断位置替换。诊断输出不影响求解或 UKF。原始轨迹、逐点 CSV 和资源收据在 run/support。evaluate_support.py 核查逐点分类唯一性、资格距离、原 F 输出和注册门槛。

未通过前置条件的表格以 BLOCKED 登记。历史 F 基线只作引用。没有对应 U 的精度—代价曲线、连续轨迹或 ROS1 验收记录。 [历史 F 完整实验](../m4_state_handoff/CONTINUOUS_LOCALIZATION_RESULTS.csv)
