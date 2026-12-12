## DIRECT7 局部导数与来源

[koide3/ndt_omp 固定版](https://github.com/koide3/ndt_omp/tree/5495fd9214945afcb4b35d5a1da385e405c52bf9) 的仓库许可为 BSD-2-Clause，PCL 派生头文件保留各自 BSD 三条款声明。实装含历史计时代码，以下行号按本机 `/home/jian/m1_r1_ws/run/m1-build/pclomp/ndt_omp_impl.hpp`，SHA-256 为 `d774f065f8bb0d1671a0f5609364a98e9e74e4e1590bf25906bd7e24ff33520a`。第51、89–92行按 Magnusson (2009) 式6.8 确定常数，第249–279行枚举中心及六个面邻格并累加，第497–552行实现式6.9–6.13 的指数奖励和导数。第119–145及789–902行执行原生 Newton/SVD 与 More–Thuente 试探。第991–995行另有带常数和邻居平均的评分接口，不能用来代替配准目标。

对格长 h、离群比例 ρ，定义 c₁=10(1−ρ)，c₂=ρ/h³，a=−d₁=ln(1+c₁/c₂)，b=d₂=−2 ln[ln(1+c₁ exp(−½)/c₂)/a]。ρ=0.55 时 1 m 层 (a,b)≈(2.217225244,0.433123005)，0.5 m 层 (0.704446736,0.756362730)。ndt_omp.h 第133–141行 setResolution 不重算核常数。独立计算需按当前层复核，不能依赖先运行完整精修的副作用。

设点 p 处于雷达坐标，T=(R,t) 将它变换到地图。对每个合法点叶对，e=Rp+t−μ，Q 为库的正则化逆协方差，r=exp(−b eᵀQe/2)。沿用 0≤br≤1 门控。原生最大化 Σar，以下最小化 F=−Σar。多叶均累积，但支撑按唯一源点计。[R6 终检](https://github.com/Liumengjian666/Map-Matching/blob/cdf52dd3d974f7e4c1780359ad2a9804ea735de0/docs/m4_r6/causal.cpp#L177-L191) 的物理距离条件另算。不同尺度仅比较各自同层前后变化。

在地图轴上以当前雷达原点为旋转中心，写 δ=(u,v)，R′=Exp([v/L]×)R，t′=t+u，L=5 m/rad。于是 J=[I,−[Rp]×/L]，使用 Rp 而非 Rp+t。该图表与[历史 M1 右扰动](https://github.com/Liumengjian666/Map-Matching/blob/cdf52dd3d974f7e4c1780359ad2a9804ea735de0/docs/m1_r1_information_preserving_ndt/THEORETICAL_DERIVATION.md)通过两块 Rᵀ 转换，原生 Euler 参数也需换图表。记 q=JᵀQe。固定对应时

- g=Σabr q。
- ∇²F=Σabr[JᵀQJ−bqqᵀ+Σₖ(Qe)ₖ∇²eₖ]。
- H=Σabr JᵀQJ 仅保留半正定项。对任意 w，wᵀHw=Σabr‖Q¹ᐟ²Jw‖²≥0。

在保留的正特征空间求 −H⁺g，缩短至预注册步长范围，只有一次试探。该方向一阶预测下降量为 gᵀH⁺g，不能推出动态关联时真实下降，也不保证摆脱重复几何中的错误模态。中心差分应保持叶身份和门控不变，按各列对 F 求导。谱截断、点池稀疏化和重关联均会改变完整 Newton 解。验证组虽与提议组不共点，仍共享地图、扫描和粗终值，不能作为独立传感器证据。两个层级的矩阵不直接相加。固定规模提议与验证只限制局部求解规模，分组与全源终检仍随扫描规模增长，均须计入计时。
## 三项补充前例与 E 的边界

- Ulaş 与 Temeltaş 在 [IFAC 2011 原文](https://skoge.folk.ntnu.no/prost/proceedings/ifac11-proceedings/data/html/papers/2865.pdf)（[DOI](https://doi.org/10.3182/20110828-6-IT-1002.02865)）第 3 节先按点云边界分层，从粗层逐级传递位姿。式 (6)–(7) 对 e=Rx+t−μ 累加 eᵀC⁻¹e，采用 Newton 或 LM 迭代。该目标没有 DIRECT7 指数因子。原文提到的抽样经验不能证明 512 个点保留完整更新。[2013 期刊扩展](https://doi.org/10.1007/s10846-012-9780-8) 仅核对书目信息，上述公式编号以会议原文为准。
- Xia、Liu、Liu，[Adaptive Resolution VGICP](https://www.mdpi.com/2072-4292/17/17/3056)，Remote Sensing 2025，DOI 10.3390/rs17173056。第 2.2 节式 (2)–(6) 由未命中点最近邻逐轴绝对距离的中位数 m 与 MAD 确定初始格宽 R₀=R预设+2 maxⱼ(mⱼ+k MADⱼ)。式 (7)–(8) 用半数源点对应的最近邻距离更新格宽 R′=2 mean(dᵢ)。它处理分辨率与初始错位的关系，不能直接判断给定细层试探是否改善真实位置。E 固定两种格宽，不动态重建地图。
- Renaut、Frei、Nüchter，[Smoothed NDT](https://elib.dlr.de/196292/1/smoothed_ndt.pdf)，VISIGRAPP 2023，[DOI](https://doi.org/10.5220/0011616300003417)。第 3.1 节式 (6)–(7) 将空间平滑权与观测点数结合并归一化，μ=Σwᵢμᵢ，C=Σwᵢ(Cᵢ+μᵢμᵢᵀ)−μμᵀ。第 3.2.2 节式 (13)–(15) 在可关联点上构造平均平方马氏距离与局部雅可比。该工作通过预处理减轻边界不连续，E 保留原冻结统计，必须分开检查固定对应和动态重关联。仅对剩余有效点取均值可能掩盖困难点消失。

以上三项未核实作者发布的相应代码、SHA 与软件许可，仅核对论文机制，未移植外部代码。局部二次近似、下采样、步长限制均已有先例。本次可检验的问题是同一扫描内互不共点的验证能否筛掉损害实际定位的增量。共享地图、位姿误差和重复几何可能让两组同时偏好错误局部极小值，不能凭目标下降推断定位获益。

## 继承范围及实际路径

[3D NDT §6](https://oru.diva-portal.org/smash/get/diva2%3A276162/FULLTEXT02.pdf) 及 [More–Thuente](https://doi.org/10.1145/192115.192132) 的原生搜索仅用于完整细层。E 设计限制在单一局部半径，未执行多步线搜索。[Koide 等](https://arxiv.org/abs/2307.02948) 的加权压缩保持给定线性化的二次统计，不能保证本方案无权抽样后依然精确，亦不保证换叶后下降。[X-ICP](https://arxiv.org/abs/2211.16335) 及 [DCReg](https://arxiv.org/abs/2509.06285) 继承已有 M2 可定位性与条件谱思路，不以单轴或预条件器作启动条件。本轮未移植这三项外部源码或核验其新版本许可。以下两项沿用 M4-R4 源码记录，仅列成熟机制。

| Stückler、Behnke，MRSMap，JVCIR 2014，DOI 10.1016/j.jvcir.2013.02.008 | §4.1 按八叉树分辨率关联。已有匹配的细子节点可避免重复粗匹配。目标使用对应 surfel 均值差和源目标统计，并考虑 RGB-D 视向及外观。 | 作者公开仓 5f1ffbc4d5c2540cf13759f67069b511723a7691，BSD。核查 multiresolution_surfel_registration.cpp 802–839 行 associateMapsBreadthFirstParallel 与 888–900 行子节点过滤。 [全文](https://www.ais.uni-bonn.de/papers/JVCI_13_RGB-D-SLAM.pdf) · [源码](https://github.com/jstueckler/mrsmap/blob/5f1ffbc4d5c2540cf13759f67069b511723a7691/src/registration/multiresolution_surfel_registration.cpp#L802) |
| Quenzel、Behnke，MARS，IROS 2021 | §III 的平面自适应表达及式 (14)–(22) 以邻域 surfel 对应构造混合分布。E-step 求对应并在 M-step 固定对应权重。局部近距离权重仍可能压低真实平移。 | 作者仓 e16a1c54f6e4adf55df406c64bd8333857047354，BSD 3-Clause。核查 MarsSplineRegistration.cxx 118–130 行 associate、MarsSplineRegistrationOMP.hpp 42–58 行 associateScenesToModel 及 MarsAssociator.hpp 的 91–117 行按层级邻域查询。 [全文](https://www.ais.uni-bonn.de/videos/iros2021_quenzel/iros2021_quenzel_final_submission.pdf) · [源码及许可](https://github.com/AIS-Bonn/lidar_mars_registration/tree/e16a1c54f6e4adf55df406c64bd8333857047354) |

[冻结入口](../m4_r6/causal.cpp) 164–192 行保留 Scale，371–376 行取原扫描池，958–986 行为原决策回调，991 行后记第一级位姿。本轮 build.sh 提取同一头部代码，terminal.cpp 仅读粗位姿、重建同一源池、重算探针，从该姿态仅一次 fine.align 及终检。未改滤波器。Gate A 未通过，E 的 GN、有限差分及试探仅为设计，未登记实测。实现时须从实际 outlier_ratio 和层宽计算核常数，不能依赖先运行完整细层来刷新缓存。
