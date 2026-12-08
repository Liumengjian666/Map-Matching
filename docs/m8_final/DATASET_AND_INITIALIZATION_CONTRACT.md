# 数据与合法初始状态

## 本轮独立评价

采用 IILABS 公共 Livox Slippage（2025-02-05 16:25:36 命名录包），先验地图仍是 15 cm 的独立 Nav A DIFF 建图走航回波投影和冻结图，SHA-256 为 c72c5d6f19b622759f421f05c01c3ee09433ed9967a4b2df0f313129c744f158。LiDAR 和 OptiTrack 原始包从作者发布下载，HTTP 字节范围和文件完整性保留。该走航未出现在既有 M1、M7 或 T10/T11 参数设计和评价的走航清单中。它与建图独立采集，在同一实验室验证；它是轮胎打滑与横向快速运动场景，不能据此宣称独立正常序列或隧道泛化。 [官方走航说明](https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/sequences/benchmark_sequences/#slippage) · [原始动捕说明](https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/ground_truth/)

初始化在感知数据中冻结首 1 s 前缀。用该段 Mid-360 IMU 重力方向给定初始水平姿态；在冻结地图的平面网格和离散航向做 DIRECT7 评分，再由现行 1 m NDT 细化最多 24 个种子。根据同一完整源云的原生目标选择最高分且有效的已收敛解。用首扫描从该解重匹配检查运动与静止假设。初始位置/姿态从这段 LiDAR/IMU 取得，速度和零偏沿用静止假设与原 UKF 的零初值，协方差沿用原固定 P=0.01I。最后一条已到达 IMU 的读数只用于初始化旧 UKF 的时钟，随后处理真实的后续传感器。初始估计只写一次，七臂共享同一文件及完整因果输入，各自独立递推。MAT 目标、场景及阈值已在测试前固定。OptiTrack 原包不被预处理、初始化、RMS 定参或任何在线进程打开。

所有轨迹复用冻结外参和 T_map_world。参考从独立 OptiTrack 的 world→base 消息内插，夹点间隔最多 20 ms，无外推；评价映射 T_map_lidar=T_map_world·T_world_base·T_base_lidar。禁止逐臂轨迹后验刚体拟合。复用原 IILABS 10 cm 预处理、1 m DIRECT7 与旧 UKF 的扫头时间定义；逐回波去畸变没有改动或重做。该合同的主要限制是快运动时的单帧内时序误差。RPE 采用共同参考上的 1 s 相对位姿，ATE 只在共同匹配的参考样本评分，所有输出仍保留。

## 实际准入结果

整段 910 个评价扫描均有≤20 ms 的严格动捕夹点。初始化仅凭前缀数据通过静止检查，原生得分最高的候选实际落在错误模式。冻结初始位姿对动捕的误差为 7.693 m / 2.887°。因此录包及采集独立性通过，因果初始化的轨迹起始资格失败，正式独立定位精度为 BLOCKED。七臂回放保留作为同一错误起点下的连续诊断，史料没有事后重对齐或重选候选。 [首段候选离线审计](OFFLINE_BOOTSTRAP_AUDIT.csv)

## 资格边界

历史 OMNI 及已用 Loop 窗、Shield1、ENWIDE 和 FusionPortable 均已接触，只作既有证据的汇总。IILABS Slippage 作为一次有限补充下载；Ramp、Elevator 的既有地图覆盖或完整外参参考合同未证实，其他本地室内/室外资产仅有已用片段或旧条件协议，本轮不启动第二套采集或下载。独立正常、异几何环境与自然纵向失锁留出验证仍有证据缺口。
