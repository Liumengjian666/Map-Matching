# FusionPortable corridor_day 坐标、时标及评价合同

## 录包字段与物理时标

沿用公开原包和独立 Leica 地图。全包审计含 5730 个 LiDAR 消息、114567 个 STIM300 消息。点字段 t 为 UInt32，按实际列发布，同列跨环一致；旧规则有 5589 帧约 100 ms 合法、141 帧隔离。历史生成包未被改写。T3 的第 43 帧成对修复仅用于去畸变敏感性实验。 [T2 包审计](../p64_r3_q11_r5_t2_regional_objective_preservation/SENSOR_AND_FRAME_CONTRACT.md)

核对同年代 Ouster ROS 源码提交 66bf370，os_cloud_node 取第一条非零列时标作为 PointCloud2 消息头。ros.cpp 将各列时标减该锚后写入 t，单位纳秒。2022 录包实际字段布局与该结构匹配。尚缺当时部署的驱动提交、传感器时钟配置及是否重写消息头的记录，因此该实现说明了最有依据的扫描起点语义，尚不能认证每个受损扫描或 STIM300 时钟偏差。FusionPortable 公开工具的点云与里程计导出直接保留头时标；它没有提供生成本序列 NDT 参考的上游录制配置。 [同期 Ouster 节点](https://github.com/ouster-lidar/ouster-ros/blob/66bf3706550fb4c2c67ff3ee858a066a0838ea52/src/os_cloud_node.cpp) · [逐点时间编码](https://github.com/ouster-lidar/ouster-ros/blob/66bf3706550fb4c2c67ff3ee858a066a0838ea52/src/ros.cpp) · [FusionPortable 导出工具](https://github.com/fusionportable/fusionportable_dataset_tools)

## 外参与 PALoc 发布配置的差异

官方 option 1 的旋转四元数 xyzw 为 (0.004028, −0.002505, 0.003725, 0.999982)，平移为 (−0.037354, 0.006824, −0.020190) m，配置注释为激光雷达到 STIM300。PALoc corridor_loc 使用另一组数值，平移为 (−0.036897, 0.00787575, −0.0228079) m，显式定义从 LiDAR 到 IMU。其 FAST-LIO 以消息头开始、IMU 推算至扫描末端并以末端时刻发布 body 里程计。PALoc 走廊 YAML 设置 timestamp_unit=0，预处理非特征分支将 t 乘 time_unit_scale，而原始 t 的字段证据是 ns。作者代码还有不同扫描分支和接口类型。不能将公开 YAML 当成该发布参考确切生成配置。官方 YAML 的 −0.137092331 s 来自多 IMU 标定，在线各臂冻结 T3 的头时标和角速度适配，未施加这个时间差或重新解释向量方向。该冻结复现保留了原有外参方向未独立验证、无逐点去畸变和无加速度杆臂校正的局限。T2/T3 的完整外参去畸变对照独立于本次在线臂。 [官方标定](https://fusionportable.github.io/dataset/fusionportable/) · [PALoc YAML](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/paloc/config/yaml/fp_os128_corridor_loc.yaml) · [PALoc 预处理与时钟](https://github.com/JokerJohn/PALoc/tree/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/paloc/src/fastlio)

## 参考来源与开放项

FusionPortable 论文说明走廊官方参考为先验地图中的 LiDAR NDT 位姿。PALoc 的保存代码以 odom_time 保存多个轨迹变体，生成的更新消息标为 map→lidar，原始 FAST-LIO 话题则为 body。发布 README 只将 fp_gt 标为生成参考，缺少具体输出变体、生成配置及先验 PCD 的坐标签名或固定变换。需要这三项之外的原设备时钟来源与头锚证据才能统一两个物理原点和时刻。合法公开查询渠道是 FusionPortable 工具仓库 issues 及 PALoc 源码仓库。当前只核查了公开材料。 [FusionPortable 论文](https://fusionportable.github.io/files/jiao2022fusionportable.pdf) · [PALoc 保存代码](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/paloc/src/paloc/paloc.cpp) · [发布轨迹](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/fp_gt/20220216_corridor_day_ref.txt)

两份文件进行未对齐、无时钟拟合的同时间插值诊断，5724 对发布位姿的 X 分量 RMS 相差 107.6 mm，YZ 34.5 mm，姿态 0.825°。按约 1 s 的发布位姿差分，平移 RMS 差 42.5 mm、姿态 0.530°。这些是原文件之间的诊断量，包含未闭合的物理原点和时标。最近扫描头和最近候选末端的差异都只有毫秒量级，因扫描周期近似稳定，一个头时标附近也可能是上一扫描的末端。仅凭最近时间不能确认对应是哪一扫描。没有用算法或参考误差选择时标。正式固定图 APE、参考 RPE 与跨模式真实正确率均为 NOT_RUN。在线与离线实验使用原生地图相对结果和受控恢复；连续首帧采用历史前一帧原生位姿，未复制滤波速度、协方差或零偏。 [无拟合参考诊断](REFERENCE_PROVENANCE_DIAGNOSTICS.csv)

## 两套真实 IMU 的时差及去畸变复验

从原包独立读取 Ouster 内置 IMU 2997 条、STIM300 5993 条。用陀螺模长在三个预先切分时段比较同一运动，Ouster 的时间加 73、73、82 ms 后分别取得相关系数 0.967、0.960、0.922。这个测量针对 IMU 通道间的有效时差，仍可能包含采样及滤波延迟，不能代替扫描与 IMU 的硬件同步证明。用约 30 s 处的两条真实 LiDAR 扫描、第 300 和 302 帧，以基于早前原生状态的同一速度初值做完整外参运动去畸变。使用 Ouster 本地时钟后的重匹配相对无去畸变位姿分别变化 42.3、36.0 mm；STIM300 73 ms 假设下为 42.2、36.5 mm。原始 STIM 时标对照为 44.6、43.9 mm。相近结论来自独立惯性信号，未利用定位误差反推时间差。所有这些是原生重匹配敏感性，不作精度指标。 [IMU 证据](IMU_CLOCK_EVIDENCE.json) · [真实去畸变](CLOCK_DESKEW_SENSITIVITY.csv)
