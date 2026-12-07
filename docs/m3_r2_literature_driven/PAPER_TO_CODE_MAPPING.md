# 原文与源码对应

源版本：BIEVR-LIO RSS 2026，arXiv v2（2026-07-02），作者 Git 提交 `ccb78282786c3e191e7bb8a8069f751b42ef759e`。下表行号均为该提交。作者默认配置来自 `config/params.yaml`，正式跑包时只修改日志、输出及诊断设置。 [原文](https://arxiv.org/html/2604.14421v2) · [作者源码](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e)

| 原文 | 数学及源码 | 固定图适配 |
| --- | --- | --- |
| III-A.1，式 (1)–(2) | 累积 \(n,s=\sum p,C=\sum pp^T\)。样本协方差 \((C-ss^T/n)/(n-1)\) 最小特征向量为主平面法向。法向与上次夹角按绝对点积判定 3°，从法向构造右手局部框架。至少 4 点。 `BIEVR/src/bievr_map.cpp:44–132,158–200`，`updateNormal`、`T_O_W_`、`outer_sum_`。 | 建图走航离线集成。保留固定图坐标，查询时只读。 |
| III-A.2，式 (3)–(8) | 投影体素八角确定 2D 图范围。50 mm 像素，\((u,v,z)=(x_C/r,y_C/r,z_C)\)，像素归属按四舍五入。\(W'=W+w, I'=(WI+wz)/W', w=\min(0.5,1/\|p_L\|)\)。\(W>0\) 是有效。法向变化后按旧图像实点重新投影。高斯核半径 1 pixel，只用已观察像素做权重重归一化。 `bievr_map.cpp:14–36,203–374`。 | 测量距离必须来自独立建图时实际回波，合并图没有原始距离时，只可用单位权重明确登记。 |
| III-B，式 (9) | \(MID=\sum_{W>0}|I_{smooth}|/N_{obs}\)。源码另将少于 5 个有效像素的分数置零。高分辨率先取 0.1 m 真实代表，在预测位姿变换到图；按 MID 取至多 300 个粗格并全部保留格内细采样，其他 0.5 m 格各保留一点。同格单点对细密预算无额外收益，源码将其评分置零。`bievr_map.cpp:376–395`，`preprocess.cpp:72–166`，`pipeline.cpp:236–252`，`sampleInformed`、`mean_img_dist_`。 | 原始采样规则用于作者基线。等点数实验单列原生 MID 排序裁至同预算，以免混入点数差异。两个运行目标不互代。 |
| III-C.1–3，式 (10)–(13)，附录式 (14)–(20) | 原生 IMU 时间传播和去畸变，10 s 窗惯性状态更新。\(r=z_C-I(u,v)\)，有效像素加权双线性，权重缺失不填充。图像平面的切向导数进入右扰动雅可比，\(J=(e_z^T-I_u e_x^T/r_p-I_v e_y^T/r_p)\,R_{CI}[-[p]_\times,I_3]\)，列顺序旋转、平移。对图格越界和缺像素按源码丢弃；作者 LM 使用 Huber 0.1 m。`ls_optimizer.h:27–126` 的 `getSubPixelValue/sampleValueAndGradient`，`ls_optimizer.cpp:62–132`，`pipeline.cpp:138,244`。 | 固定图诊断保留无图像梯度、带图像梯度两套同支撑局部曲率。保留原生 NDT 目标及 UKF。 |
| IV-A、IV-B、V | Table IV Shield1 0.256 m / 2.1%。Table VII 平面与有图像无切向雅可比在 Shield1 失败。保留切向项的 HR / RD / ID 为 0.401 / 0.604 / 0.256 m。Table III ENWIDE Tunnel 4.35 m / 10.8%。作者指出 Tunnel 纯几何不足，低密度、初值或动态图均可破坏对应。 | 里程计指标与独立先验地图指标单独记录。 |

## 其他核心原文

**DR-ICP，2026。** Wiley DOI 和出版信息已核对。公开落地页仅返回摘要、参考文献与元数据，全文 HTML、PDF 接口不可获取。公开源码未确认。全部公式、标准参数、复杂度和复现留 **BLOCKED**。摘要不补写算法。 [出版页](https://onlinelibrary.wiley.com/doi/10.1002/rob.70362?af=R)

**DeCOD，arXiv v1，2026-09-29。** III-A 将短时子图投影到 PCA 纵轴正交横截面。式 (1) 用重力的横向投影确定轮廓起点，拟合参考轮廓，以轴向 DoG 和 NMS 检测接缝。按 \(z=a^T(x-o)\)、横截面弧长 \(p\) 展开，只填有测量的格，存 \(s=n(p)^T(x-c(p))\)。III-B 式 (2) 以 \(\alpha(p)+\gamma(z)+z(\beta_1n_1+\beta_2n_2)\) 消除拟合一阶误差。以两种航向和共同有效 mask 比较局部块。III-C 用 mutual nearest neighbor、几何一致性与唯一 Top-1，\(S=2K/(N_i+N_j)\)。式 (3) 描述横截面位置和轴向残差，不约束绕轴旋转。§IV 中 DoG 尺度 2.5 cm / 0.3 m，查询与地图子图至少相隔 30 s 且不共扫描。重复接缝可产生假匹配，部分覆盖与最小内点数影响接收率。未确认作者源码，故不提供文件或行号。本轮不实施位姿图。 [原文](https://arxiv.org/html/2609.36753v1)

**FE-LOAM，Remote Sensing 2025。** §3.4 的扫描线邻域平滑度与 §3.5.1 的 20×1 单元一起使用。式 (6) 为 Shapiro–Wilk，分子为排序平滑度的系数加权平方，分母为去均值平方和。通过 \(S>\lambda\) 后保留 \(\mu\pm\sigma\) 的候选。§3.5.2 式 (7) 比较两帧对齐单元的平滑度直方图，以 JSD 阈值 \(\tau\) 判定时稳。§3.7 使用空间和时间标签提高对应的残差权重。实验 KITTI 与 M2DGR。重排 Ouster 有组织 ring/列有机会复用，Livox 非重复扫描及已经打散无 ring 的资产无法等价使用。未确认公开作者源码，未以最近邻排序冒充扫描线。 [期刊原文](https://www.mdpi.com/2072-4292/17/15/2656)
