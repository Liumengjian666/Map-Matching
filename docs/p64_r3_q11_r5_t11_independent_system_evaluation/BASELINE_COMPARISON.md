# 固定先验图下的成熟对照

所有实测臂使用同一选定扫描、固定 DIFF 先验点坐标、同一时标、同一初始 6DoF、同一 IMU/UKF、单线程和固定 OptiTrack 评价。参考只用于已知初姿和离线评分。受控扰动在同一初始滤波状态施加。无逐轨迹后对齐，也无通过当前扫描建图。

| 臂 | 实现和公平边界 |
| --- | --- |
| A | 原 1 m DIRECT7 NDT-OMP + IMU/UKF。研究轨迹校验使用冻结同一优化和停止规则。 |
| ICP | 冻结 T5 点面支路。由共同原生 NDT 初值开始，最多三次实际对应重查及点面更新，保留其法向接受条件和由此产生的查询成本。 |
| GICP | 系统 PCL 1.10 的官方 GeneralizedIterativeClosestPoint 实现直接在相同固定地图上注册，以 IMU/UKF 初姿为种子。局部协方差默认 k=20，最大对应距离 1.0 m、迭代 25、变换阈值 .001。不运行额外原生 NDT。无合法收敛时保留预测，单列地图更新率。 |
| MRNDT | 冻结 C6，以同一预测种子执行 2 m→1 m 的六维 NDT 与原来的 UKF 更新；共同因果框架先运行原生分支再校验，实测保留这部分成本。粗细串行用于对照，多栅格原理来自 NDT 文献。数值不可视为最优化独立工程实现的下界。 |
| D0 | 冻结完整候选搜索，每个弱槽完整五维强向剖面。 |
| E0 | 原细图退化即搜索，零槽强解共享。 |
| T10 | B2、C2、E0、点面、全源检查及 UKF 的完整冻结链。 |

GICP 使用源和图的局部协方差来构造各向异性误差。源码来自 PCL，算法论文由 RSS 归档。点面臂沿用陈–梅迪奥尼的点面目标。多分辨率 NDT 来源为 Magnusson 的 3D-NDT。 [Segal 等，RSS 2009](https://roboticsproceedings.org/rss05/p21.html) · [PCL GICP 源码](https://pointclouds.org/documentation/gicp_8hpp_source.html) · [Chen 和 Medioni 原文](https://www.graphics.stanford.edu/~smr/ICP/comparison/chen-medioni-align-rob91.pdf) · [Magnusson 2009](https://researchr.org/publication/se-783/bibtex) · [原 HDL 固定图接口](https://github.com/koide3/hdl_localization/blob/master/README.md)

## 进一步的退化感知对照

- SuperLoc 原文的固定地图定位实验引入额外里程计约束。可以在保留同一冻结地图及传感器约束的条件下做对照。项目页当前代码链接指向 SuperOdom，不能直接把其在线里程计输出当成本协议的 SuperLoc 固定地图结果。本轮未伪接额外里程计，标记 NOT_RUN。 [SuperLoc 原文 §III–IV](https://arxiv.org/html/2412.02901v2) · [项目代码链接](https://github.com/superxslam/SuperOdom)
- X-ICP 设计适合已知地图 scan-to-map 约束 ICP。需要公开实现的固定地图适配和等价初姿/惯性先验，直接使用其在线地图闭环轨迹超出本协议。本轮依据原文及代码公开资料完成可行性判断，标记 NOT_RUN。 [X-ICP 原文](https://arxiv.org/abs/2211.16335) · [作者后续可复现实验](https://arxiv.org/abs/2408.11809)
- DCReg 已发布可运行的配准求解库与示例。其库可以实现未来的 map-scan registration 控制，但完整定位系统和本版同等 UKF 接入尚未验证。其相对配准示例不能充当完整先验系统结果。标记 NOT_RUN。 [DCReg IJRR 原文](https://doi.org/10.1177/02783649261465040) · [公开源码](https://github.com/JokerJohn/DCReg)

每种算法地图初始化和运行过程内存由阶段 RSS 和峰值同时归档。第三方方法未运行条目不替代以上实际完成的四种成熟对照。
