# FusionPortable T5 时标、外参与评价合同

## 固定地图与参考边界

FusionPortable 2022 的 corridor_day 使用独立 Leica BLK360 合并先验图。论文明确原版走廊轨迹来自地图内的 LiDAR 六自由度 NDT 定位。该文件可作为地图相关参考做条件性比较，不能充当独立厘米级真值。PALoc 公布另外一套先验辅助估计。公开保存代码以 odom_time 写多个 TUM 变体，代码的更新位姿消息写作 map→lidar，底层 FAST-LIO 里程计是 body。PALoc 仓库没有把发布参考与具体 TUM 保存变体、地图文件散列和设备时钟配置逐一对应。T4 两份公开轨迹在未拟合坐标下纵向 RMS 差约 108 mm。 [FusionPortable 论文](https://fusionportable.github.io/files/jiao2022fusionportable.pdf) · [PALoc 发布与代码](https://github.com/JokerJohn/PALoc/tree/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9) · [T4 数据合同](../p64_r3_q11_r5_t4_bias_aware_fine_localization/SENSOR_AND_FRAME_CONTRACT.md)

条件表分别比较两个发布参考，保持无坐标对齐。针对原始发布文件用消息头或消息头加已认证扫描跨度，在两种来源原点解释下分别计算纵横向差、姿态差与相邻相对位姿差。LiDAR NDT 论文支持 LiDAR 原点解释，另列 IMU 原点敏感性。坐标关系使用预定恒等假设。未根据算法误差选择时标、原点或刚体变换，正式 APE、RPE 依然未闭合。 [条件参考对照](CONDITIONAL_REFERENCE_SENSITIVITY.csv)

## 实际运动去畸变

同期 Ouster ROS 节点以第一有效扫描列时标作为消息头，将列时标差写入 uint32 t。选择 300–323 的 24 帧合法真实点时标，使用同设备 Ouster 内置 IMU，且采用公开 LiDAR 到 Ouster 内置 IMU 的全外参，平移为 (0.006253, −0.011775, 0.007645) m，旋转为单位。用历史原生的前两帧速度作独立预处理初值。整体积分比旋转补偿增加加速度重力校正和平移运动。每个真实波束的点和发射原点使用相同外参、时间和运动变换，测距在补偿前后保持。保留合法点时标检测；冻结首列起点假设；未施加 T4 73–82 ms 的跨 IMU 有效延迟。UKF 仍读取冻结 STIM300 路径。以同变换和初值对 A–G 公平回放，并以同批原始回波作对照。主要退化长窗为冻结的无补偿协议，原始射线在消息头位姿下使用中心原点近似。 [Ouster ROS 节点](https://github.com/ouster-lidar/ouster-ros/blob/66bf3706550fb4c2c67ff3ee858a066a0838ea52/src/os_cloud_node.cpp) · [测距时标编码](https://github.com/ouster-lidar/ouster-ros/blob/66bf3706550fb4c2c67ff3ee858a066a0838ea52/src/ros.cpp) · [实际校正记录](DESKEW_RECEIPT.csv)

## 所需独立证据和有限补充资格

唯一未闭合项是缺失可追溯的走廊导出记录。需要作者给出原始传感器驱动及同步配置、发布参考所用记录的具体时间语义与物理坐标原点，以及发布参考生成时使用的原图标识和固定变换。FusionPortable 工具仓库与 PALoc 数据仓库可公开提交技术问题。本轮核查公开材料，没有代用户对外联系。只有 Leica 合并图可用，缺分站归属和独立重复记录，因此局部平面误差只作经验度量，最高贡献块不能认定为真实独立结构。 [数据工具与联系渠道](https://github.com/fusionportable/fusionportable_dataset_tools)

有限补充核查 Hilti-Oxford 2022 实验材料。该基准有独立激光先验图、Phasma 激光与 IMU、实测稀疏控制点和地图配准密集轨迹。密集参考来自 ICP，稀疏控制点有独立物理定义，但现有资料不足以同时证实特定自然退化区间、连续独立弱向参考和本研究先验图固定关系，故保持候选资格，未下载。 [Hilti-Oxford 原论文](https://robots.ox.ac.uk/~mfallon/publications/2023RAL_zhang.pdf)
