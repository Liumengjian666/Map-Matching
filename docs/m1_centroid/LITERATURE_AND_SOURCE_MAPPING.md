# 采用的前例与界限

复用已核查原文和项目记录，无新增作者复现。以下会议无中科院期刊分区。无可核实分区或版本时不补填。

- [Gelfand 等，Geometrically Stable Sampling for the ICP Algorithm，3DIM 2003](https://graphics.stanford.edu/papers/stabicp/stabicp.pdf)，[DOI](https://doi.org/10.1109/IM.2003.1240258)，§3–4。法向及力矩的弱向贡献见[早期适配](../m1_r1_information_preserving_ndt/LITERATURE_REVIEW.md)。这里保留空间分层，不计算该方法逐点方向贡献，不宣称保持六维约束。未使用其作者代码。
- [Grafström 等，Spatially Balanced Sampling Through the Pivotal Method，Biometrics 2012](https://doi.org/10.1111/j.1541-0420.2011.01699.x)。[第73节](../m1_pair/LITERATURE_AND_SOURCE_MAPPING.md)核实原文受限，替代公式及作者 BalancedSampling 396e86b399c8d3b74f7e807b855fa887702ee51f，AGPL-3，src/LpmClass.cc 332–371。两单元等概率可成对择一。本次按累计偏移确定性决策，无等包含概率保证，不复制作者代码。第73节为高度图ID后分池。
- [Koide 等，Exact Point Cloud Downsampling for Fast and Accurate Global Trajectory Optimization，IROS 2023](https://arxiv.org/html/2307.02948v3)，§III-B–D，[ICRA 2025扩展](https://arxiv.org/html/2505.01017v1)。沿用原机 m8_final_ws/docs/m8_final/LITERATURE_COMPARISON.md 理论对照。六维二次代价的28项固定线性化统计可由加权核心集保持。此处只控制三维源格一阶矩，使用未加权点，没有精确核心集保证。未使用作者源码。
- [第87节](../m7_radix/MATH_AND_SOURCE.md)既有两趟分箱和[历史配额](../m4_balance/balance.hpp)。第95节独立分支[均匀结果](https://github.com/Liumengjian666/Map-Matching/blob/88c8a517f6ff557162909ec2e4576d26aa2b6acc/docs/m7_natural/EXPERIMENT_RESULTS.csv)原样保存为UNIFORM95.csv。历史全点和分层见../m7_radix/EXPERIMENT_RESULTS.csv。
