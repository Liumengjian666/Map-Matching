# 成熟依据与复用范围

本阶段按第58节复用已验证内核，只开发控制实验驱动。[R8来源及作者版本](../m4_r8/LITERATURE_AND_SOURCE_MAPPING.md)、[R9统计模型](../m4_r9/COVARIANCE_SOURCE_AND_MATH.md)、[R6原生合同](../m4_r6/PREREGISTRATION.md)包含原文和实现限制。没有新增论文复现或原创算法声明。

- A 用 [NDT-OMP](https://github.com/koide3/ndt_omp/tree/5495fd9214945afcb4b35d5a1da385e405c52bf9) 的冻结项目派生版（上游 BSD-2-Clause），[causal.cpp](../m4_r6/causal.cpp#L164) Scale 类，原1米、DIRECT7、35次上限、250点支撑与收敛及有限姿态检查。未使用恢复或选点。
- H0c和H1c沿用[混合核](../m4_r9/mix9.cpp) build8、eval8、align8。[HGMR](https://www.ecva.net/papers/eccv_2018/papers_ECCV/papers/Benjamin_Eckart_Fast_and_Accurate_ECCV_2018_paper.pdf) §4.1的几何复杂度已有前例。项目采用规则嵌套格和截断混合代理，未宣称是HGMR作者实现。两臂仅改变活跃叶表达，保留共同物理源点、责任权重及统一求解器。A与它们还存在目标和优化器差异。
- [原驱动](../m4_r8/entry.inc) Mix8，实际UKF为本机 m1_r1_ws/run/m1-build/tracker.cpp，143–230行 correct，243–250行 research_translate_mean、covariance 和 logged_mean。用同一 tracker.o。驱动只切换历史前缀与实时计算的观测来源，不修改滤波模型。
