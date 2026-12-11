# 论文与源码映射

| 方法 | 核查到的机制 | 版本及本轮边界 |
|---|---|---|
| Stückler、Behnke，MRSMap，JVCIR 2014，DOI 10.1016/j.jvcir.2013.02.008 | §4.1 按八叉树分辨率关联。已有匹配的细子节点可避免重复粗匹配。目标使用对应 surfel 均值差和源目标统计，并考虑 RGB-D 视向及外观。 | 作者公开仓 5f1ffbc4d5c2540cf13759f67069b511723a7691，BSD。核查 multiresolution_surfel_registration.cpp 802–839 行 associateMapsBreadthFirstParallel 与 888–900 行子节点过滤。本轮按同一实际 LiDAR 源点检查两个固定图层。 [全文](https://www.ais.uni-bonn.de/papers/JVCI_13_RGB-D-SLAM.pdf) · [源码](https://github.com/jstueckler/mrsmap/blob/5f1ffbc4d5c2540cf13759f67069b511723a7691/src/registration/multiresolution_surfel_registration.cpp#L802) |
| Quenzel、Behnke，MARS，IROS 2021 | §III 的平面自适应表达及式 (14)–(22) 以邻域 surfel 对应构造混合分布。E-step 求对应并在 M-step 固定对应权重。局部近距离权重仍可能压低真实平移。 | 作者仓 e16a1c54f6e4adf55df406c64bd8333857047354，BSD 3-Clause。核查 MarsSplineRegistration.cxx 118–130 行 associate、MarsSplineRegistrationOMP.hpp 42–58 行 associateScenesToModel 及 MarsAssociator.hpp 的 91–117 行按层级邻域查询。当前只接受单一合法粗叶。 [全文](https://www.ais.uni-bonn.de/videos/iros2021_quenzel/iros2021_quenzel_final_submission.pdf) · [源码及许可](https://github.com/AIS-Bonn/lidar_mars_registration/tree/e16a1c54f6e4adf55df406c64bd8333857047354) |
| AR-VGICP，Remote Sensing 2025，DOI 10.3390/rs17173056 | §2.2 式 (2)–(6) 用无对应点的轴向偏差与 MAD 初始化全局尺度，式 (7)–(12) 更新分辨率，式 (13) 为协方差加权目标。 | 原文可读，未取得作者可核验代码、SHA 或许可。该项改变目标网格尺度，本轮固定双图层。 [全文](https://www.mdpi.com/2072-4292/17/17/3056) |
| Variable Resolution NDT，Machines 2022，DOI 10.3390/machines10121200 | §3.2 式 (4)–(10) 使用 NDT 概率匹配，§3.3 用曲率及点数更新地图采样尺度。 | 原文可读，未取得作者可核验代码、SHA 或许可。本轮没有建图更新。 [全文](https://www.mdpi.com/2075-1702/10/12/1200) |
| BIEVR-LIO，RSS 2026 | §III-C 及附录 VI-C 的高度残差、像素掩码、切向梯度和最近图表回退。 | 实际继承作者 ccb78282786c3e191e7bb8a8069f751b42ef759e，BSD 3-Clause。逐点调用 ls_optimizer.h 64–151 行的 sampleValueAndGradient；原 F 求解保持 LsqRegistration。 [原文](https://arxiv.org/html/2604.14421v2) · [作者源码](https://github.com/ethz-asl/BIEVR-LIO/blob/ccb78282786c3e191e7bb8a8069f751b42ef759e/BIEVR/include/bievr_lio/ls_optimizer.h#L64) |
| Magnusson 3D NDT、NDT-OMP、DCReg、X-ICP | 高斯体素统计、离散邻域、条件信息和局部方向可定位性。 | 复用冻结原生 DIRECT7。运行环境 voxel_grid_covariance_omp_impl.hpp 329–359 行定义原始协方差及抬底，374–424 行定义查询。DCReg、X-ICP 按此前版本复用机理研究，本轮无需其方向资格。 [Magnusson 全文](https://oru.diva-portal.org/smash/get/diva2%3A276162/FULLTEXT02.pdf) · [历史公式与版本](../m2_r2_native/LITERATURE_AND_SOURCE_MAPPING.md) |
| DR-ICP；多分辨率流形 NDT | 两项均为相关前例，完整方法和原版源码未独立核实。 | 延续历史限制，不据摘要实现公式或登记复现。 [DR-ICP](https://doi.org/10.1002/rob.70362) · [流形 NDT](https://doi.org/10.1088/1361-6501/ae234b) |

细层优先与避免重复粗关联有直接成熟前例。本轮证据限于冻结粗高斯与细高度图，在同点同姿态下的真实覆盖核验。未达到联合配准准入。
