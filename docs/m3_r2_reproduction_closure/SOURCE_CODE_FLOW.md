# 原版源码调用链

以下行号对应作者固定版本 `ccb78282786c3e191e7bb8a8069f751b42ef759e`。

| 顺序 | 文件与行号 | 数据与调用 |
| --- | --- | --- |
| 1 | `interfaces/ros1/src/process_bag.cpp:44–84` | 按作者配置枚举原始 ROS1 bag 中的 LiDAR 和 IMU。原生反序列化 ENWIDE 的 PointCloud2 或 Shield1 的 Livox CustomMsg。统一转换后分别入两个同步队列 |
| 2 | `BIEVR/src/synchronizer.cpp:29` 起 | `Synchronizer::synchronizeData` 按扫描起止和 IMU 覆盖出队。扫描起点领先 IMU 队首超过 20 ms 时舍弃。同步完成调用 `Pipeline::processFrame` |
| 3 | `BIEVR/src/pipeline.cpp:46–110` | 范围过滤、`T_I_L` 坐标变换、惯性初始化及扫描内运动补偿。标记扫描尾时标 |
| 4 | `BIEVR/src/pipeline.cpp:138–161, 236–266` | 作者地图引导采样产生粗、细结构点，`LsqRegistration::computeTransformation` 优化当前姿态。合格扫描用于在线地图更新及滑窗惯性优化 |
| 5 | `BIEVR/src/bievr_map.cpp:151–200, 203–234, 301–392` | 局部主平面、像素加权高差、有效掩码和平滑。MID 从有支撑的高度像素得到。我们用同一核心对实测样本补做可视化 |
| 6 | `BIEVR/src/pipeline.cpp:343–395` | 发布原版 `odom`、`points/registered`、`points/coarse` 和 `points/fine`。TUM 写入扫描尾时间及 `T_W_I` |
| 7 | 本目录 `evaluate_evo.py` | 仅在离线评分中处理参考原点、时间关联、无尺度 SE(3) 对齐。参考不进入作者原版过程 |

新增脚本 `run_original.sh` 启动私有 ROS master 并打开原版调试轨迹和点云输出。地图由当前在线序列生成，因此本次运行属于作者的里程计复现。补做结构快照不修改原版更新或匹配过程。 [原版源码](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e)
