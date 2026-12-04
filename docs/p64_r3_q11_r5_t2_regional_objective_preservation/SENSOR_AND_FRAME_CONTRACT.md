# Ouster、STIM300 与地图合同

## 压缩流和消息

直接检查原始 7-Zip 成员。从偏移 32 开始有一个 LZMA2 词典序列，562,069 个数据块。原始结束标记位于 32,244,197,140，随后 170 字节属于容器尾部。LZMA2 块头声明解码大小 104,445,029,452 B。旧程序把整个文件剩余内容交给可读串联成员的 Python 解压器。T2 使用严格的成员边界，避免把容器尾部读作下一个 LZMA2 流。旧回放的截断行保留。终止状态及消息数见运行收据。

话题为 /os_cloud_node/points 与 /stim300/imu/data_raw。扫描头为 ROS UNIX 时标。点格式匹配实际 128×2048 的 UINT32 t 字段。采样率及原始扫描时标请见逐扫描审计。原论文说明传感器硬件同步。还需从采集驱动确定消息头对应扫描开始、结束或另一个硬件时刻。 [FusionPortable 原论文](https://fusionportable.github.io/files/jiao2022fusionportable.pdf)

## 逐点时间

从 T1 的九帧冻结候选规则开始。对原始列顺序中超过 100 ms 的正跳变，每次减去 950,000,000 ticks。逐帧检查所有行的单调性、跨度 90–110 ms 和行间同列一致性。表中隔离不通过的扫描。即使扫描内序列看起来合理，仍必须确定消息头时间锚及偏置后才使用完整时标进入正式定位。PALoc 配置将 Ouster 输入设为 lidar_type 3、128 线。作者代码中同时存在直接按 t 和以角度索引生成时间的路径。不能仅凭配置中的 timestamp_unit 数字反推本录包 t 的实际编码。 [PALoc corridor 定位配置](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/paloc/config/yaml/fp_os128_corridor_loc.yaml) · [PALoc 点云预处理](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/paloc/src/fastlio/preprocess.cpp)

## 外参和实际运动去畸变

设 \(T_{IL}\) 将 LiDAR 坐标变为 STIM300 坐标。官方 option 1 采用 wxyz 四元数 (0.999982, 0.004028, −0.002505, 0.003725) 和平移 (−0.037354, 0.006824, −0.020190) m。PALoc 配置为 LiDAR 到 IMU，平移 (−0.036897, 0.007876, −0.022808) m。官方偏置值 −0.137092331 s 属于多 IMU 标定。当前未确认该偏置是否适用到公开录包的 STIM300 与 LiDAR 话题，故未施加。

实际在第 300 帧读取 73 条相邻 IMU 消息，分别按头时刻为起点或终点实施完整外参变换、角速度积分、比力和重力处理、用历史两帧初速的扫描内平移补偿。将 \(T_{IL}^{-1}T_{I_0I(t)}T_{IL}\) 作用到实际点，使用共同的历史预测在同一地图重新跑原生 NDT。两种时间锚使结果相对于原始扫描分别变化约 44.6 mm / 0.194°、66.0 mm / 0.301°。这项真实运动敏感性说明时间锚直接影响相对结果。它尚未验证哪种锚点正确，亦未改动历史轨迹、UKF 或冻结原生拟合输入。 [逐点及匹配敏感性](DESKEW_SENSITIVITY.csv)

## 参考物理原点

地图 M 为独立 Leica 合并图。FusionPortable 走廊参考通过载体 LiDAR 与先验图配准估计，不能当独立测量真值。PALoc 本地文件与作者 fp_gt 文件 SHA-256 一致，作者保存 TUM 轨迹为时间、xyz、xyzw。保存函数直接写给定图优化位姿，其地图导出开关不会替每个 TUM 文件转换原点。作者发布轨迹对应的具体生成入口、物理原点以及固定世界到 Leica 的变换还缺少完整证据。没有使用测试参考拟合固定坐标变换。本轮绝对定位评价仅保留为 NOT_RUN。 [PALoc 发布参考](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/fp_gt/20220216_corridor_day_ref.txt) · [作者轨迹导出](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/paloc/src/paloc/data_saver.cpp)

附加审计发现，部分异常帧除两个约 +950 ms 跳变外，还有一组约 +295/−295 ms 的成对偏移。两个事件之间的块可能带有共同偏移。以帧 84 为例，两个跃迁的和为 101,390 ticks，均分为 50,695 ticks，与附近正常列间距同量级。这与第三次 +950 ms 跳变的假设不符。样本记录保存两侧的原始数值。旧回放保留为读包合同修复之前的结果。 [时标跳变原始证据](TIME_DISCONTINUITY_RAW.csv)

在九个固定扫描对比两份已发布参考的两种坐标解释。仅使用邻近时间戳，将官方完整外参应用于 IMU 原点假设，并直接计算同一地图原生固定姿态奖励。两种解释的相对评分随帧而变，因此不能通过单次得分判定发布参考物理原点，也没有据此调整测试坐标。 [原点假设诊断](REFERENCE_FRAME_HYPOTHESES.csv)

四个包含成对偏移的控制帧在只减去同一段偏移后恢复到 99.876–100.043 ms 且严格单调。方法保留成对跳变的原始时间差之和。全包统计仍使用冻结的初始规则，未将这项局部修复回填到全包或在线匹配。 [局部修复对照](TIMING_PAIR_OFFSET_DIAGNOSTIC.csv)

全包限定成员读取已正常到达 ROS 解析 EOF，解码 5,730 帧 LiDAR、114,567 条 IMU。两话题消息头均严格递增，采样周期中位数分别约 99.999754 和 4.999708 ms。旧 5,723 个完整定位时刻全部与录包消息头精确对应，原录包另有初始化前 4 帧、保存终点后 3 帧。初始逐点修复在 5,589 帧通过单调与扫描跨度核验，141 帧隔离。最近 IMU 消息头时间差中位数为 1.313 ms，P95 为 2.382 ms。消息头接近无法认证真实扫描起止与物理时间偏差。 [整包收据](sensor_stream_result.json) · [时标汇总](SENSOR_STREAM_SUMMARY.json)
