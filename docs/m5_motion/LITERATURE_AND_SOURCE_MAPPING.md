# 直接继承的关键机制

|来源|源码或本轮实际接口|
|---|---|
|X-ICP 局部可定位性及方向约束|正交可用方向是成熟概念。X-ICP 在配准阶段施加控制更新，本研究保持前端最优化问题，将合法地图观测投影在 UKF 接口。|
|SuperLoc §III-C/D，式 9–11|方向相关风险量及惯性/相对运动先验。其方向标签比率与图优化权重不直接进入本地 UKF，实际噪声沿用冻结观测噪声。|
|DCReg §6.3|舒尔子空间预条件稳定 PCG，不改变原问题。K 使用实际联合六维观测坐标，不套用 DCReg 的 Schur 弱轴或预条件子。|
|BIEVR-LIO §III-C、VI-C，作者 ccb7828| `ls_optimizer.cpp:55–125` 和 `ls_optimizer.h:64–142` 的有效掩码、作者切向中央差分、Huber 权重。K 在终点用同一实际梯度重计正规信息。|
|冻结适配 UKF| `unscented_kalman_filter.hpp:141–187` 已有线性观测投影入口。原生预测、过程噪声、sigma 点及完整观测校正保持。T13 单轴增方差未重新引入。|

[X-ICP](https://arxiv.org/abs/2211.16335) · [SuperLoc 原文](https://arxiv.org/html/2412.02901v2) · [DCReg 原文](https://arxiv.org/html/2509.06285v3) · [BIEVR 论文](https://arxiv.org/html/2604.14421v2) · [BIEVR 冻结源码](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e)
