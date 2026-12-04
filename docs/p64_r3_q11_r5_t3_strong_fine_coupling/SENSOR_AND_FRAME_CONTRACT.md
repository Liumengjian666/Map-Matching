# FusionPortable 传感器与参考合同

T3 使用公开 corridor_day 录包、独立 Leica 合并图、冻结 1 m NDT 图及高分辨率 Leica 局部图。继承 T2 按固定成员边界的完整解码结果。5,730 帧 LiDAR、114,567 条 IMU 中，5,589 帧通过冻结逐点规则，141 帧隔离。旧全程定位保存的 5,723 条位姿均具有原始消息头时间戳对应关系。原始录包未重写。 [T2 全包合同](../p64_r3_q11_r5_t2_regional_objective_preservation/SENSOR_AND_FRAME_CONTRACT.md)

在旧规则隔离的原始扫描 47（R5 轨迹帧 43）中，读取了真实 PointCloud2、235,293 个有效回波和 73 条相邻原始 IMU 消息。对原始列时标先去掉诊断已确认的约 950 ms 跳变，再检查一段成对的约 +295 / −295 ms 偏移。成对修复保留该对跳变量之和。用官方完整 LiDAR→STIM300 外参及同一初速协议做两种扫描锚敏感性试验。相对原始扫描，头为开始的假设使重新匹配变化约 2.69 mm / 0.0125°；头为结束的假设使重新匹配变化约 1.24 mm / 0.00481°。这段的角速度较小。T2 更快运动的第 300 帧有 44.6 和 66.0 mm 的变化。两者共同说明时标误差需先于绝对毫米级评价解决。未从测试误差选择时间锚。 [实际运动去畸变对照](DESKEW_SENSITIVITY.csv)

官方 option 1 以四元数 xyzw (0.004028, −0.002505, 0.003725, 0.999982)，平移 (−0.037354, 0.006824, −0.020190) m 描述激光雷达到 STIM300。完整外参只用于上述独立去畸变试验。连续 T3 复用冻结旋转适配和消息头协议，扫描点未经去畸变。校准中的 −0.137092331 s 属于公布的多 IMU 标定，未未经验证施加到当前雷达和 IMU 话题。 [数据集](https://fusionportable.github.io/dataset/fusionportable/) · [PALoc 外参配置](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/paloc/config/yaml/fp_os128_corridor_loc.yaml)

原论文的走廊发布参考来自在先验图中的 6-DoF NDT。PALoc 作者发布的官方文件为地图相关估计，保存代码为 TUM 格式。发布物理原点、精确扫描头锚、固定世界变换仍无独立认证。两份文件均未用于 T3 在线算法、选择或对齐。短窗首帧使用此前原生轨迹的上一帧位姿作为共同热启动，不导入真值、历史滤波器速度或协方差。禁用 2 秒初始化冷却的隔离科研版本用于所有臂。绝对定位精度为 NOT_RUN。 [原论文](https://fusionportable.github.io/files/jiao2022fusionportable.pdf) · [PALoc 发布参考](https://github.com/JokerJohn/PALoc/blob/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/fp_gt/20220216_corridor_day_ref.txt)
