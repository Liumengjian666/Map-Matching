# 成熟依据与实现界限
- Gelfand、Ikemoto、Rusinkiewicz、Levoy，[Geometrically Stable Sampling for the ICP Algorithm](https://graphics.stanford.edu/papers/stabicp/stabicp.pdf)，3DIM 2003，B2–B3。按六个方向的贡献建立排序并分配样本，针对不稳定变换。本实验只对一个已有资格的耦合方向排序，分配高度残差，不删除对应。未核实作者原版可执行代码及许可，不称源码复现。
- [LP-ICP全文](https://arxiv.org/html/2501.02580v3)，2025预印本，式7–12。逐对应分解正规矩阵并以平方投影计算贡献。这里的方向来自旋转消元后提升的耦合向量，不必是原六维矩阵的特征向量，因此总量是方向二次型，未必是其特征值。未确认可复用作者实现，不移植其软硬约束。
- [X-ICP](https://arxiv.org/abs/2211.16335)与DCReg的原文和版本继承[第78节源码档案](../m4_tproj/LITERATURE_AND_SOURCE_MAPPING.md)。复核本地xicp.pdf.txt与同作者后续ICP.cpp约2169行的逐方向贡献聚合。这里沿用M2-R2既有资格，非原作者求解器。BIEVR-LIO作者版本ccb78282786c3e191e7bb8a8069f751b42ef759e，BSD 3-Clause。图表坐标、权重掩码与实际Huber实现复用[第80节](../m3_hv/LITERATURE_AND_SOURCE_MAPPING.md)及ls_optimizer.h第158–175行。没有重新运行作者建图与整套里程计。
- 第80节西向全高度比同掩码平面沿轴误差低11.824%，提供本阶段的实际依据。已有方向排序不回答哪些高度可改善真实位姿。没有核实的DOI及分区不填，会议和预印本不作SCI分区。未找到相同实现不能证明原创。
