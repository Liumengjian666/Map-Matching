# T6 传感器、地图和独立参考

## FusionPortable

同一候选对、地图分辨率及源采样对照共享真实 Ouster 回波 ID。ID 为从原始点消息解析出的有效回波序号，在体素与距离过滤之前固定。去畸变以消息头为首有效列的条件协议，用 Ouster 内置 IMU、公开全外参及 R5 历史因果速度补偿。发射点和返回点使用同一运动，程序对每条波束校验测距不变。扫描时标、样本数、位移改变量及具体帧号见记录。T4 的 73–82 ms 仅为两套 IMU 的有效时差，没有作为雷达硬件时钟偏移施加。 [T6 运动补偿记录](DESKEW_RECEIPT.csv) · [同期 Ouster ROS](https://github.com/ouster-lidar/ouster-ros/blob/66bf3706550fb4c2c67ff3ee858a066a0838ea52/src/os_cloud_node.cpp) · [T5 时标和外参](../p64_r3_q11_r5_t5_geometric_discrimination_recovery/SENSOR_AND_FRAME_CONTRACT.md)

原论文支持官方参考为扫描器在地图中的 NDT 位姿。PALoc 源码保存多个时间与位姿变体。走廊此次录制实际驱动构建、同步配置、文件的物理原点和地图世界变换仍缺可追溯的导出记录。T5 对已知时标和原点解释的条件敏感性保持。T6 固定依照历史未扰动因果轨迹附近的代理坐标评价，并排保留原生候选成本。Leica 使用官方独立合并图，缺原始分站来源等字段，所以共享面片的重复支撑不能校准成独立物理误差界。 [FusionPortable 论文](https://fusionportable.github.io/files/jiao2022fusionportable.pdf) · [PALoc](https://github.com/JokerJohn/PALoc) · [T5 条件敏感性](../p64_r3_q11_r5_t5_geometric_discrimination_recovery/CONDITIONAL_REFERENCE_SENSITIVITY.csv) · [作者技术咨询草稿](AUTHOR_TECHNICAL_QUERY_DRAFT.md)

## IILABS 独立局部精度资格

IILABS Nav A 官方使用 OptiTrack，原始参考消息的世界为 `world`，机器人位姿在 `base_link`。沿用历史冻结 DIFF-only 地图的 `T_map_world` 与 `T_base_lidar`，对同场不同采集 OMNI 查询作时间内插。匹配候选不读参考。原始包从官方开放数据目录恢复 26,162,913 B，与历史 SHA-256 `4d2cb85d45765292f3c101d5d3ad39630138c125bc6c6536201fe803d3d49ea1` 一致。只用已有独立先验图局部表达和 W1–W3 真实源点池，对比两层共同源点的有限重关联。W1–W3 已在历史实验曝光，此结果只用于局部机制跨传感器核对。OptiTrack 测量精度与固定地图、杆臂、时间误差应分别理解。 [IILABS 动捕文档](https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/ground_truth/) · [官方资源目录](https://open-datasets.inesctec.pt/Aja94l1j/ground-truth/benchmark/livox_mid-360/nav_a_omni/) · [实际误差](IILABS_INDEPENDENT_REFERENCE_RESULTS.csv)
