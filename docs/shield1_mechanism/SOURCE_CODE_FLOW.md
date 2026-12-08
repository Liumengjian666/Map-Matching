# 源码调用链

| 源码（作者 ccb7828） | 函数与作用 |
|---|---|
| interfaces/ros1/src/process_bag.cpp:34–84 | 设置 TBB、原始 ROS bag Livox 和 IMU 转换，进入同步器 |
| BIEVR/src/synchronizer.cpp:29 起 | 保证每扫描的 IMU 时间覆盖，调用 Pipeline |
| BIEVR/src/pipeline.cpp:46–133 | IMU 传播、去畸变、初始化和 `sampleSource`。HR 使用高密度体素，ID 加入细/粗分类 |
| BIEVR/src/preprocess.cpp · `sampleInformed` | 查询冻结 MID，按高 MID 体素留密，其余再稀疏 |
| BIEVR/src/ls_optimizer.cpp:52–136 | 当前位姿按体素查询、残差、掩码、Huber GN 重加权、法向与切向项 |
| BIEVR/include/bievr_lio/ls_optimizer.h:27–149 | `getSubPixelValue` 和 `sampleValueAndGradient`，掩码双线性及中心差分 |
| BIEVR/src/ls_optimizer.cpp:155–197 | LM 试探与重关联，实际右乘更新 |
| BIEVR/src/pipeline.cpp:138–169 | 优化终值、真实去畸变回波积累、独立惯性滑窗、发布及 TUM |
| BIEVR/src/bievr_map.cpp:151–234, 296–392 | 主平面、高度图重投影及加权平滑、有效像素、MID |

本轮 `author_instrumentation.patch` 引入无切向项的零初始化、A/B/C 计数计时、去程捕获与冻结开关。 `split_bag.py` 物理分离去程录包。 `fixed_map.cpp` 从独立去程捕获重建作者高度图及 DIRECT7 目标点云，读取返程因果预测，运行 M2、同预算体素/MID 和作者原生局部优化器。 `analyze.py` 只运行离线评分。 [作者源码](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e)

固定图诊断校验发现，旧 NDT-OMP 叶访问器按值返回逆协方差。初版在本地对返回临时量使用 Eigen 惰性表达，造成 M2 输出异常。改为立即存入 Eigen::Matrix3f 后，使用同一捕获、同一地图哈希、固定时刻和原阈值重跑一次固定诊断。初版输出留在本地 run/fixed_pre_covariance_fix，未用作结论。作者消融三轨迹不受该辅助工具问题影响。
