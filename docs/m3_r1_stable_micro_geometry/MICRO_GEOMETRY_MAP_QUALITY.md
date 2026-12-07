# 实测地图来源及分辨率

ENWIDE 的 1 m NDT 网格在冻结 T12 原始或测绘辅助 15 cm 点地图上构建。5 cm 回波代表从独立 TunnelS 建图走航原始回波生成。以完整时间批次划分两组，并保留批次清单。选择规则为每四个原始回波取一个，在 5 cm 目标格中保留实际测量代表。两组沿用共同 COIN-LIO 建图轨迹和 TunnelS 测站校正，独立的是采集回波时间组。未建立不同扫描组的独立标定，故共享重影或形变仍可能存在。原生地图组没有覆盖同样的点和局部表面密度。

TunnelS 作者资产建图位置采用全站仪约束和运动补偿。T12 保留组的棱镜位置残差 RMSE 9.47 cm、轴向 RMSE 4.26 cm。两值不能直接解释为局部拟合噪声，亦不能用作不同位置的细结构认证。地图 5 cm 体素是代表点计算分辨率，不是激光真实空间分辨率。表面粗糙度和法向一致性来自两组实际回波重叠。同样地，TunnelD 扫描继承 T12 陀螺补偿及点时间异常限制。

FusionPortable 继承官方 Leica 合并图和 T6 导出的实际高密地图回波。当前本地编制只有合并图，没有可回读的原始分站 ID 或分站变换，独立重复性未认证。保留 T6 1350 帧真实回波 ID 损失审计作为补充，最大差异结构块中原始回波 1,514，3.5 cm 时 293，10 cm 时 35。三个 H 样本使用冻结 Azure Kinect 图及源云，历史标签协议与真实隧道 LiDAR 不合并。

首轮小近邻和尺度修正后的实际统计均在 STRUCTURAL_REPEATABILITY_RESULTS.csv。成熟点面历史结果沿用 T13 的同框相应剖面，当前不同表面表达的支撑密度和候选排序在 MULTI_RESOLUTION_STRUCTURE_RESULTS.csv。

实测粗细地图切片与 ENWIDE 第 244 帧诊断点索引见 [实际地图切片](ENWIDE_COARSE_FINE_PHYSICAL_CUTOUT.png)、[地图 PCD](ENWIDE_ACTUAL_MAPPING_CUTOUT.pcd) 和 [点索引](ENWIDE244_STRUCTURE_INDICES.csv.gz)。PCD intensity 字段标识来源，0 为冻结 15 cm 图，1、2 为 TunnelS A、B，3 为跨组重复表面。
