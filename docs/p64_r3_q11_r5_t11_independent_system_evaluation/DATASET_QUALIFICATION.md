# 数据资格与固定坐标评价

T10 的 UTC [1738773103,1738773115] 119 帧已经曝光，T11 独立集合排除此窗及历史 W1–W3。IILABS DIFF 扫描形成固定地图，OMNI 和 Loop 都为另一次采集。三个 OMNI 时段覆盖转弯入口、东段和西段物理区，Loop 补充不同日期走航。先从公开标定和真值覆盖确定时段，再封存协议，后续 NDT 结果不改变范围。 [IILABS 采集序列](https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/sequences/benchmark_sequences/) · [动捕说明](https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/ground_truth/)

| 窗口 | 原包头时标范围（UTC epoch 秒） | 扫描 |
| --- | --- | ---: |
| turn | [1738773043,1738773055] | 119 |
| east | [1738773197,1738773214] | 169 |
| west | [1738773295,1738773334] | 389 |
| loop_independent | [1738866298,1738866311] | 129 |

按官方原包的头、尾索引和所需完整数据块获取输入。每次请求检查 HTTP 内容范围，归档字节块散列，保留可复现读包命令。对 OptiTrack world→base 时间内插，外推禁止，插值夹点间隔不超过 20 ms。组成 T_map_lidar=T_map_world · T_world_base · T_base_lidar。DIFF-only 的前两项外部变换和杆臂读取原冻结地图合同，不依据查询结果拟合。轨迹参考独立于所有被评估 NDT、ICP 和 GICP。 [IILABS 官方文件](https://open-datasets.inesctec.pt/Aja94l1j/benchmark/livox_mid-360/)

## 受控与自然分开

受控矩阵使用三个 OMNI 窗口各自头 48 条固定连续扫描，施加 map-X ±0.6/±1.5 m 与 map-Y ±0.8 m。纵向及横向作为扰动方向，不以场景名称代替物理退化确认。统一离线轴为直段地图 X，在 turn 仅为声明的地图投影轴。完整窗口 ATE 和 1 s RPE 均以独立参考计算，保留缺失分母。恢复判断需纵向与正交都 ≤0.20 m、姿态 ≤2°，连续 5 帧。恢复墙钟为累积到确认帧的实测核心处理时间，另列传感器时间。将被实际提交的模式切换后验检查同一 GT 条件。自然事件沿用 T8，要求走廊弱轴与纵轴夹角 ≤20°、随独立参考纵向漂移 >0.50 m 且持续 ≥1 秒，再核实地图与时序合同。

## 限定三个来源

1. **IILABS OMNI/Loop**。实际固定地图、同步 LiDAR/IMU/OptiTrack 和已封存窗口均具备。Loop 的外部走廊在作者参考覆盖之外，本轮只对满足合同的内部独立走航评分。
2. **SuperLoc Corridor01/02**。论文明确使用独立 FARO 地图，在走廊定量结果中以定位重建的地图内外点率评分。发布页面轨迹的来源与时钟基准未建立为独立连续外部测量，已有文件亦为片段或不完整。资料不足以认证 T8 自然失锁。 [SuperLoc 数据说明](https://superodometry.com/superloc) · [论文实验 §IV-B](https://arxiv.org/html/2412.02901v2)
3. **Hilti-Oxford Exp07 Long Corridor**。作者提供稀疏独立测量点及 IMU 参考帧说明。现有控制点无法判定持续 1 s 的逐帧误差事件，本轮未下载 11 GB 全包。 [Hilti 2022 官方序列与参考规格](https://hilti-challenge.com/dataset-2022)

FusionPortable 的 +1.90 m 已曝光片段仅用于工程路径计时和传输等价复核，不进入独立精度或自然资格。
