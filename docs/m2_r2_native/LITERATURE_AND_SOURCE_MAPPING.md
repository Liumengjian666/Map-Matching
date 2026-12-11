# 成熟机制与实现对应

| 来源 | 核查结果与本轮用途 | 源码及许可 |
|---|---|---|
| BIEVR-LIO，RSS 2026 | §III-C 的高度残差及稳健局部线性化，附录 §VI-C 的体素切向图像导数。本轮使用实际高度图残差、像素掩码、最近体素回退和 Huber 加权。 | 作者版本 `ccb78282786c3e191e7bb8a8069f751b42ef759e`，BSD 3-Clause。[论文](https://arxiv.org/html/2604.14421v2) · [源码及许可](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e) |
| X-ICP，IEEE T-RO 2024 | 局部可定位性由实际点面对应在脆弱方向的法向及力臂分量决定。它支持核查「方向由残差模型决定」的出发点。本轮只计算高度图方向、支撑和分组一致性。 | 沿用已核查的论文与项目页。可审计实现 SHA 和许可未核实。[论文](https://arxiv.org/abs/2211.16335) · [项目](https://sites.google.com/leggedrobotics.com/x-icp/home) |
| DCReg | 条件子问题和 Schur 补揭示了联合谱与消元后平移谱的区别。本轮用于只读分析，保留优化与滤波模型。 | 使用论文公式，未运行作者求解器。[论文第 4 节](https://arxiv.org/html/2509.06285v3#S4) |
| LP-ICP，arXiv v3，2025 | §IV-A 式 (9)–(12) 分析方向投影及跨对应汇总。点线、点面和高度图的实际雅可比得到各自的局部信息。 | 公开说明仓 SHA `e5169bb8bf8b16eedc821164ffc35d1e8e6e8106`，MIT，README 说明实现仍未公开。这里只核对公式。[论文](https://arxiv.org/html/2501.02580v3) · [作者仓](https://github.com/xuqingyuan2000/LP-ICP/tree/e5169bb8bf8b16eedc821164ffc35d1e8e6e8106) |
| DALIO，IEEE/ASME T-Mech 2026，DOI 10.1109/TMECH.2026.3743676 | §IV-B.1 Algorithm 1 的方向信息依赖当批在线对应。本轮记录上一帧已获得的量并检验其时间迁移，不调用 DALIO 动态采样。 | 公开展示仓 SHA `9d27f2f97ad00b98d657af3bdb4cf98611553bf2`；实现和许可未取得。[论文](https://arxiv.org/html/2611.40511v2) · [作者仓](https://github.com/hku-mars/DALIO/tree/9d27f2f97ad00b98d657af3bdb4cf98611553bf2) |

作者 `ls_optimizer.h` 64–151 行定义真实掩码和两轴中心差分，以及差分不可用时的零梯度约定。162–183 行 `Accumulator::add/merge` 汇总真实 Huber 加权的 H、b 和支撑计数。作者 `ls_optimizer.cpp` 18–51 行 `computeTransformation` 驱动外层迭代，55–135 行 `linearize` 由真实位姿、对应和实际像素导数建立 Jacobian，163–199 行 `stepLm` 在本次未阻尼 H 上构造 LM 求解系统、右乘增量并尝试代价下降。[作者头文件](https://github.com/ethz-asl/BIEVR-LIO/blob/ccb78282786c3e191e7bb8a8069f751b42ef759e/BIEVR/include/bievr_lio/ls_optimizer.h#L64) · [作者求解器](https://github.com/ethz-asl/BIEVR-LIO/blob/ccb78282786c3e191e7bb8a8069f751b42ef759e/BIEVR/src/ls_optimizer.cpp#L55)

已有研究覆盖 Schur 补、信息谱及方向投影。本轮的证据范围是工程复用、因果资格和固定地图覆盖诊断。
