# 成熟机制到源码

|来源|核对的原文与实现用法|
|---|---|
|Park & Chung 2024 §2.2–2.3|局部 NDT 位姿直方图把连续状态离散成多个候选，计算分布后用于位姿不确定性及融合。R 只沿一个有证据的方向搜索，将固定图高度残差作为排序代价，不估计概率直方图。|
|Adurthi 2023 §2.4、§3–4|对传播后的多假设按激光似然更新，匹配协助重采样。R 采用短时已到达 IMU 传播和共享扫描评分，未实现随机粒子重采样、全局 BEV 检索或论文里程计。|
|作者 BIEVR-LIO §III-C、VI-C|冻结 ccb7828 的 LsqRegistration 和 sampleValueAndGradient 用于残差、匹配与重复终检。现行 H 的作者 MID 作为共享源池。|
|冻结 T10 及 E0|T10 风险状态、创新和支撑时间变化启发触发；E0 使用相同强解降低相邻候选计算量；保留 0.2 m 与 ±2.2 m 预算。R 将强解与目标切换到已被 H 选择的作者细图匹配。|

- [Park & Chung，JFR，DOI 10.1002/rob.22392](https://onlinelibrary.wiley.com/doi/full/10.1002/rob.22392) · [Adurthi，Sensors，DOI 10.3390/s23084010](https://www.mdpi.com/1424-8220/23/8/4010)
- [BIEVR-LIO 原文](https://arxiv.org/html/2604.14421v2) · [作者冻结源码](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e) · [T10冻结提交](https://github.com/Liumengjian666/Map-Matching/tree/38c81bb76437cd764dd535f7b9bd3964891c3d8e/docs/p64_r3_q11_r5_t10_event_driven_selective_profile)
- [R候选及因果历史](recovery.hpp) · [定位调用链及观测提交](../m4_state_handoff/localizer.cpp) · [IILABS共同入口](../m4_surface_ndt/normal_runner.hpp)
