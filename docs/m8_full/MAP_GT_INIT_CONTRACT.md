# M8-R2 固定地图、传感器与初值合同

依据 V2.4 的 34e68d376402e5e4fbd225e6f6bcd9c3a544a965。运行器只读冻结地图，每臂只创建一次定位器与 UKF，传感器按源时标排序。在线唯一参考信息是初始位姿。后续参考只用于离线精度及覆盖评价。M0–M7 源码和稳定机器狗工作区均未改动。

## Boreas

冬季 2020-12-18 独立建图走航每第10帧，共961个点包。沿用原2–40 m过滤、每第三个回波、0.25 m占用体素首回波。冬季扫描内部用同一走航位姿点级内插。春季查询使用首个公开 LiDAR ENU 位姿，往后的发布轨迹不写入在线输入。全8866扫描及183869条 IMU 输入记录写入同一清单，查询端保留 R1 无逐点去畸变的条件。

原始 IMU 为约200 Hz。采用 2Fast-2Lamaa 旧版 raw IMU→LiDAR 外参，用官方 T_applanix_lidar 验证旋转和杆臂。首个因果 IMU 比首扫描早4.962 ms，初始比力在 ENU 中为 (0.007, −0.003, 9.800) m/s²。杆臂加速度来自原始读数与后向差分。POSPac 和算法输入使用同一惯性硬件，姿态仍存在跨走航系统偏差。位置 ATE 使用发布共框，1 s RPE 同时给出相对姿态和基于 ENU 位移的误差。 [Boreas 数据约定](https://github.com/utiasASRL/pyboreas/blob/master/DATA_REFERENCE.md) · [2Fast-2Lamaa 转换](https://github.com/clegenti/2fast2lamaa/blob/main/scripts/boreas_to_ros2bags.py)

春季查询全段保留8,866个按原始扫描时间排序的点云和183,869条IMU记录；首末点云时标分别为1617900271190186000 ns与1617901190530518000 ns。每个定位臂从同一公开首帧位置/姿态初始化，之后只使用真实因果IMU和扫描，不在批次边界重置、不读取测试参考初始化或选图。在线地图被冻结为冬季地图；本轮不使用测试轨迹逐算法后验对齐。原有未做逐点查询去畸变的条件和跨走航姿态误差仍然保留。

全段输出与查询参考严格配对8,866/8,866。原生NDT全段收到8,866次地图更新；冻结GICP仅更新1,118次，最后更新帧为1117。该差异是实际全程门控结果，不通过参考误差选择评价区间。

## FusionPortable Corridor

采用文档支持的条件口径。官方文字参考作为 Leica 图中的 LiDAR NDT 位姿。保持历史独立 Leica 合并图对应的15 cm目标。初始化用首个发布参考 1645005900402228355 ns，实际首扫描头 1645005900404786081 ns，相差2.558 ms。首帧用发布姿态直接投影，99.24%抽查回波距固定图不足1 m，P95 0.215 m。没有对初始地图或后验轨迹做拟合。

原包点云 frame_id 为 os_sensor，内置 IMU 为 os_imu。官方标定两者单位旋转，时差为0。首个因果 IMU 早于扫描10.596 ms，首窗平均比力映入地图轴为 (0.297, −0.186, 9.800) m/s²。沿用传感器轴平行近似，未对约15 mm杆臂实施高频角加速度补偿。预设扫描头与参考5 ms最近邻，保留覆盖不足的区间。首帧 uint32 t 原值跨度1.9999 s，超过一圈周期，沿用刚性扫描头输入。发布现场驱动版本、硬件时钟模式及轨迹导出器仍未认证。历史73–82 ms是两惯性通道的有效差，未用于 LiDAR 校时。PALoc 消费代码有多个 TUM 输出变体，与实际公开文本未绑定，因此 PALoc 不进入本轮主评价。 [FusionPortable 原论文](https://arxiv.org/abs/2208.11865) · [PALoc 源码](https://github.com/JokerJohn/PALoc/tree/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9) · [首帧核验](FP_INITIAL_ADMISSION.json)

## Newer College Short

核对官方分卷中央目录后，总计15,301个不同扫描时标。本地8,001、缺7,300，缺失跨越整条走航。五个遗失分卷为 ouster_scan-001.zip 至 005.zip，共10,732,000,530 B。仓库附精确缺帧表，本轮只取五分卷中央目录和小元数据。官方 Leica TLS 为独立图，公开参考由向同图 ICP 生成。

发布页将原版 stereo 参考描述为 RS_C1，原研究与官方 URDF 提示与相机光学帧共点的机器人 Base。两者不共轴。尚未认证该 CSV 的作者导出链或直接发布的 LiDAR 帧位姿。该分歧没有按定位误差决定。 [官方 Ground Truth](https://ori-drs.github.io/newer-college-dataset/ground-truth/) · [官方原论文](https://arxiv.org/html/2003.05691v2) · [分卷核验](NCD_ARCHIVE_RECEIPT.json)

## 待作者确认

- FusionPortable 20220216_corridor_day.txt 是否为 20220222_corridor/merged_scan.pcd 中的 T_map_os_sensor？时标由首个有效列、消息头还是扫尾生成？请提供记录所用驱动、时钟源及具体导出版本。如果发布参考使用 os_lidar、os_imu 或 STIM300，请提供固定变换。
- Newer College Short 的 ground_truth/registered_poses.csv 中 xyzw 是 T_Leica_Base 还是 T_Leica_RS_C1 optical？是否有原版10 Hz T_Leica_OS_L 或对应发布程序？原版离线 PCD 的 Ouster 驱动和点云 frame 是什么？

以上为技术咨询草稿，尚未外发。

补充静止比力对照从原版发布 Ouster IMU 的首0.5秒取50条记录，典型间隔约10 ms，最大角速度0.0461 rad/s。按机器人 Base 解释，地图系比力偏离 +Z 为0.862°；按光学 RS_C1 直接解释为91.560°。没有运行定位或用后验误差挑坐标。该独立物理结果支持机器人 Base 的条件使用。实际 CSV 写出版本与完整扫描分卷仍缺，正式全段验收保持 BLOCKED。 [静止比力实证](NCD_STATIC_AXES.json)
