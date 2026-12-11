# 成熟地图表达与关联前例（M4-R5复用）

本轮不复现新的完整SLAM系统，只用既有论文/源码映射解释地图支撑链路，并核对其对当前固定图查询的边界。

| 方法 | 已核对的成熟机制 | 与本轮的关系及限制 |
|---|---|---|
| Magnusson 3D-NDT / NDT-OMP | 体素内样本均值与协方差形成高斯分布；DIRECT7是离散的邻域叶查询，再执行原生有效叶与距离/概率评价。 | 本轮计数来自冻结DIRECT7候选，而不是把高斯分布的无限支撑视为物理覆盖。NDT-OMP具体最小点数、协方差正则及DIRECT7调用继承M4-R4源码审计。NDT-OMP是成熟基线，不是本轮创新。 |
| BIEVR-LIO，RSS 2026 | 0.5 m体素主平面、5 cm高度像素、观测权重/掩码和局部高度梯度；匹配端按实际有效像素建立高度残差和切向导数。 | 使用作者冻结SHA `ccb78282786c3e191e7bb8a8069f751b42ef759e` 的地图定义。点级输入经0.5–200 m测距筛选，`point_filter_num=1`；0.1 m降采样只在 `sampleSource` 的匹配采样路径。建图并未用0.1 m选点代替全积分回波。 |
| MRSMap，多分辨率surfel map，JVCIR 2014，DOI `10.1016/j.jvcir.2013.02.008` | 八叉树层级存储多分辨率形状/颜色统计；关联可沿树层级进行，细层已有子节点对应时避免重复接受粗层关联。 | 这是多尺度地图/关联的成熟前例，且原始任务与RGB-D稠密建图有关；本轮没有把它当固定NDT算法，也没有把“排除重复关联”登记为新颖点。[论文](https://www.sciencedirect.com/science/article/pii/S104732031300028X) · [全文](https://www.ais.uni-bonn.de/papers/JVCI_13_RGB-D-SLAM.pdf) · 历史源码映射：`mrsmap` SHA `5f1ffbc4d5c2540cf13759f67069b511723a7691`，BSD，`multiresolution_surfel_registration.cpp` 802–839、888–900行。 |
| MARS，IROS 2021 | 自适应多分辨率surfel图及层级关联；通过其连续时间里程计/配准过程使用不同空间分辨率。 | 为不同尺度表面表示提供成熟前例。它是在线里程计系统，本轮不移植其连续时间后端；历史源码核查 SHA `e16a1c54f6e4adf55df406c64bd8333857047354`，BSD-3-Clause。[论文](https://www.ais.uni-bonn.de/videos/iros2021_quenzel/iros2021_quenzel_final_submission.pdf) · [源码](https://github.com/AIS-Bonn/lidar_mars_registration/tree/e16a1c54f6e4adf55df406c64bd8333857047354) |
| Variable Resolution NDT，Machines 2022，DOI `10.3390/machines10121200` | 依据点数/曲率改变NDT地图采样分辨率。 | 说明可变分辨率NDT已有先例；它主要控制地图构建/尺度，不能据此认定固定尺度间自动互补已经通过。历史全文研究已归档，无已核验作者源码SHA。 |
| KISS-ICP，RA-L 2023 | 稀疏体素地图、邻近体素搜索、运动补偿、鲁棒核及随运动偏差更新的自适应对应阈值。 | 可参考有限空间查询、最近邻和边界处理；其局部在线地图和点到点ICP与冻结Gaussian/high-map的支撑合同不同。本轮不迁移其阈值策略，也不把最近邻本身称为创新。[论文](https://arxiv.org/abs/2209.15397) · [作者源码](https://github.com/PRBonn/kiss-icp)。 |

MARS来源核实可参见[作者论文页面及PDF](https://arxiv.org/abs/2105.02010)和[作者源码仓](https://github.com/AIS-Bonn/lidar_mars_registration)。论文页显示其为IROS 2021投稿版本；会议论文不赋SCI分区。MRSMap发表于期刊，具体分区随年份/评价口径变化，本轮不声称其分区。

## 本轮应用的共通原则

1. 统计“有限地图覆盖”必须以真实被积分回波/代表点和合法查询为准，不能把任意高斯椭球的数学支持当成物理表面。
2. 不同地图层的支撑是对同一个源点的替代/互补资格，不是独立测量数。DIRECT7多个叶命中不能充当多个唯一源点。
3. 近邻只证明空间接近，不自动证明同一表面、正确数据关联或存在有用的位姿约束。
4. 原始回波、15 cm代表点、1 m Gaussian、0.5 m/5 cm高度图和运行时有效匹配是不同信息层。逐层报告，不以一个总“匹配点数”混为一谈。

详细的M4-R4公式、源码和许可审计见历史归档 `docs/m4_r4_exclusive/LITERATURE_AND_SOURCE_MAPPING.md`（验收提交 `0c8c7e34da46fffdb3deaa8128720a8f20c04245`）；本轮只引用，不重复作者复现。
