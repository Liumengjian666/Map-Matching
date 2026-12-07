# 原文依据及与本轮关系

| 工作及协议 | 冗余和保存量 | 计算与实验 | 对 M1 的影响 |
|---|---|---|---|
| Biber 与 Straßer，IROS 2003；Magnusson，3D NDT §6 | 每网格以均值、协方差表达局部点分布，扫描目标为变换点在目标分布中的一致性 | 原论文用 2D 室内定位和建图；3D 版本明确旋转导数及线搜索。本轮实际使用 NDT-OMP 的 DIRECT7 多叶累加 | 原生目标的尺度、邻域和数值门控以运行源码为准。[原始 DOI](https://doi.org/10.1109/IROS.2003.1249285) · [3D 原文](https://oru.diva-portal.org/smash/get/diva2%3A276162/FULLTEXT02.pdf) · [NDT-OMP](https://github.com/koide3/ndt_omp) |
| Gelfand 等，*Geometrically Stable Sampling for the ICP Algorithm*，3DIM 2003 §3–4 | 点面约束的力矩与法向构成矩阵，沿条件差的特征方向优先取样，减少滑动 | Stanford 扫描模型等配准实验；主要成本为协方差和按方向排序。论文评估收敛稳定性，不能直接换算本试验耗时 | `STABLE` 采用同一思想，在本轮 DIRECT7 PSD 代理的六个主方向上循环取高贡献点，属于受控适配。[DOI](https://doi.org/10.1109/IM.2003.1240258) · [原文](https://graphics.stanford.edu/papers/stabicp/stabicp.pdf) |
| Jiao 等，*Greedy-Based Feature Selection for Efficient LiDAR SLAM*，ICRA 2021 §III–IV | 约束点数下近似最大化信息矩阵 log-det，以随机贪心和信息亏损判断调节特征数 | 显式计算候选匹配贡献，缓存已查询候选；RHD01lab、RHD02garden、OR 等实测，作者报告改进误差及延迟 | 信息性采样已有成熟着作。本轮研究局部保持全云目标和梯度，未复刻其多 LiDAR SLAM 的优化问题。[DOI](https://doi.org/10.1109/ICRA48506.2021.9561262) · [原文](https://arxiv.org/pdf/2103.13090) · [作者实现](https://github.com/gogojjh/M-LOAM) |
| *Error Analysis-Based Map Compression for Efficient 3-D Lidar Localization*，IEEE TIE 2023 §III-D | 多位姿可观测性和定位误差灵敏度，按多尺度空间单元及线／面配额压缩地图 | 自采多轨迹数据，论文报告在 0.1% 保留率下仍可工作；成本主要是离线地图采样及打分 | EAMC 的空间覆盖和多类型必要点原则属于前序方案。M1 使用固定地图和逐扫描源云选择。[DOI](https://doi.org/10.1109/TIE.2022.3219077) |
| Koide 等，*Exact Point Cloud Downsampling for Fast and Accurate Global Trajectory Optimization*，IROS 2023 §III–IV；*Tightly Coupled Range Inertial Odometry and Mapping with Exact Point Cloud Downsampling*，ICRA 2025 §III–IV | 非负加权子集复原线性化处的二次 GICP 目标，后续工作延迟重算压缩因素 | 2023 KITTI 全局轨迹优化报告约 87% 降时、99% 降内存。2025 扩展到滑窗里程计和全局建图；线性时间求解针对论文的二次因子 | 目标矩匹配与局部近似已有先例。M1 使用原生指数目标的无权重点，保留原生重关联；不沿用全局优化的加速数字。[IROS 原文](https://arxiv.org/pdf/2307.02948) · [ICRA 原文](https://arxiv.org/pdf/2505.01017) · [作者实现](https://github.com/koide3/caratheodory2) |
| Petráček 等，*RMS: Redundancy-Minimizing Point Cloud Sampling for Real-Time Pose Estimation*，IEEE RA-L 2024 §III–IV | 从输入几何估计 gradient flow，在平移方向做均衡以减少冗余 | 无需已知目标对应；用 KISS-ICP 和 LOAM 在 KITTI、Hilti-Oxford 和 UAV 场景比较速度及精度 | 无地图查询的 RMS 是后续效率对照。M1 使用固定先验图的指数响应、梯度及六自由度方向，本轮未运行作者方法。[DOI](https://doi.org/10.1109/LRA.2024.3389820) · [原文](https://arxiv.org/pdf/2312.07337) · [作者实现](https://github.com/ctu-mrs/RMS) |
| *An Accurate LiDAR-Inertial SLAM Based on Multi-Category Feature Extraction and Matching*，Remote Sensing 2025 §3–4 | 地面、墙、屋顶、柱、梁等不同结构，先验证类别对应，再贪心选择约束 | 前端引入分割与类别对应的成本，并在作者实验中验证。公开原文未确认可复用的完整实现 | 属于未来结构分组参考；M1 不使用语义筛选和类别匹配。[原文及 DOI](https://doi.org/10.3390/rs17142425) |

## 前序失败约束

- Q1/Q2 的成对掩码收益未推广到共享多候选，最大项反事实还能改变 DIRECT7 排名。M1 保留七叶累加，并用一个共享掩码评价整个剖面。
- T6/T7 的局部信息与动态粗细结构分数上升没有形成独立纠错收益。本轮只保持局部约束、源点覆盖及原生目标，细结构保护以可核验的代理单独审计。
- T11 说明优化迭代以及 ROS 桥接都可能主导耗时。M1 统计完整核心路径，另计 ROS I/O、吞吐及滞后。
- T13 说明弱轴和错误排序在真实隧道构成独立问题。M1 阶段不引入弱轴触发、候选生成、滤波降权或反射强度约束。
