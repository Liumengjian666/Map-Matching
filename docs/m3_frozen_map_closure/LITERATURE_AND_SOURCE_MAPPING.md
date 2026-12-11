# 成熟机制及源码对照

BIEVR-LIO 为 RSS 2026 会议论文，DOI 10.15607/RSS.2026.XXII.049。核对 arXiv v2 §III-A/B/C、§IV-B、§V 和 §VI-C。论文的 ENWIDE 隧道负例与 Shield1 正例限定了几何方法的适用范围。作者 Git 源版本为 `ccb78282786c3e191e7bb8a8069f751b42ef759e`，源码采用 BSD 3-Clause 许可。实验沿用已经构建的 Shield1 作者库，其中无切向消融用 `I_Jac=Zero()`，完整切向路径的值仍按作者代码逐项赋值。 [正式论文](https://roboticsproceedings.org/rss22/p049.html) · [原文](https://arxiv.org/html/2604.14421v2) · [源码](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e)

|机制|论文公式与数学量|已运行作者树位置|
|---|---|---|
|原始回波与前因果状态|每点时标、IMU 去畸变，建图回波独立去程|ROS1 `interfaces/ros_common/include/bievr_ros_common/conversions.h:224–283,623–626`；带冻结捕获的 `BIEVR/src/pipeline.cpp:148–212,297–322`|
|体素坐标系与充分统计量|体素 0.5 m，均值与协方差、最小特征向量定法向。平面变更时重投影高度图| `BIEVR/src/bievr_map.cpp:44–140,156–234,248–297`，`updateNormal`、`updateBumpImage`、`T_O_W_`、`T_C_W_`|
|像素表示|式 (8)，0.05 m 栅格，(h) 是有真实观测像素的加权高度均值。距离权重 `min(0.5,1/range)`，再掩码高斯平滑| `bievr_map.cpp:300–369`，`bump_img_`、`bump_weights_`、`bump_smoothed_`|
|MID|式 (9)，有效像素平滑高度绝对值的均值，作者令少于五个有效像素的 MID 为零| `bievr_map.cpp:374–396`，`computeScore`、`mean_img_dist_`|
|ID 保留规则|0.1 m 高密度前置采样。初值投到世界，排序出现过的体素。存在额外点的观测体素才用 MID。前 300 个保留全部，其他每粗体素保留一个。字面上的论文“粗采样”须以该代码细节为准| `preprocess.cpp:28–66,68–168`；`voxelDownsample`、`sampleInformed`、`voxel_has_extras`、`informed_voxels`|
|匹配|式 (10)–(12)、(15)–(19)。真实支撑掩码内 (r=z-h)。图梯度是像素中的中心差分，再乘逆像素尺寸。Huber 0.1 m，作者 LM| `ls_optimizer.h:17–148,160–183`；`ls_optimizer.cpp:18–39,52–134,160–196`；`sampleValueAndGradient`、`LsqRegistration::linearize`、`stepLm`|
|固定地图适配|恢复完整后验、IMU 历史与世界坐标重力变换，各臂每帧至多一次相同 UKF 校正|继承 `docs/m4_state_handoff` 交接实现与参考合同，本轮适配由 `adapt_runner.py` 生成，`diagnostics.hpp` 只评价同状态分叉|

右扰动、旋转在前的代码顺序下，设 (R_{CL}) 为雷达到局部图表的旋转，(p) 为雷达点，(s) 为像素尺寸。以 (
abla r_C=(-D_u h/s,-D_v h/s,1)) 得 (J=
abla r_C^\top[-R_{CL}[p]_\times, R_{CL}])。世界方向的投影为 (g_d=
abla r_C^\top R_{CW}d)。报告的 6×6 使用旋转列除以 5 m，方向统计使用 (w g_d^2)，其中 (w) 是真实 Huber 权重。横向平移迹与旋转列能量分别保留。该方向投影属于已有可定位性分析。

|最相关前例|年份与来源|直接关系和证据边界|
|---|---|---|
|X-ICP|IEEE T-RO 2024，DOI 10.1109/TRO.2023.3335691|点面法向及力矩投影到旋转/平移主方向，按贡献分类并限制优化。证明按方向选约束有先例。作者主文与历史 M2 对照可读，本轮未使用其运行器。 [原文](https://arxiv.org/abs/2211.16335)|
|LP-ICP|2025，核对 arXiv v3 §IV-A 式 (8)–(12)|已经显式写出逐对应项 ((J_i v_j)^2)，并指出绝对值形式与 X-ICP 的联系。本文 (g_d^2) 只是高度图残差的实例。版本 DOI/正式出版信息和可再现源码 SHA 未核实。 [原文](https://arxiv.org/html/2501.02580v3)|
|DCReg|2025/2026，arXiv 2509.06285 §4–6|Schur 条件化、子空间相对病态性与解算预条件。复用思想区分方向判据和几何残差，本轮保持历史 M2 判定及不确定标志。源码 SHA 与正式 DOI 本轮未作复现核验。 [原文](https://arxiv.org/html/2509.06285) · [源码](https://github.com/JokerJohn/DCReg)|
|DALIO|2026，arXiv v2 §IV-B.1 算法 1|按最弱方向信息增量决定在线批次预算，最近邻及拟合结果融合时复用。在线预算与多分辨率地图均有前例。该方法仍需当前对应，范围为更新中的 LIO 地图。未复现，未锁作者源码。 [原文](https://arxiv.org/html/2611.40511v2)|
|DeCOD|2026，arXiv 2609.36753 §III|横截面偏移描述、局部重复结构的匹配和轴向位姿图约束，区分局部梯度与竞争位置可辨性。公开版本及正式 DOI 未核实。 [原文](https://arxiv.org/html/2609.36753)|
|DR-ICP|Journal of Field Robotics 2026，DOI 10.1002/rob.70362|核实隧道法向、多尺度曲率及出版元数据，完整公式、阈值与源码仍 BLOCKED，延续 M3 文献档案。 [出版页](https://doi.org/10.1002/rob.70362)|
|RMS|IEEE RA-L 2024，DOI 10.1109/LRA.2024.3389820|扫描邻域几何直方图及冗余抑制，与冻结地图方向分数不同。M8 作者采样适配 SHA `d9a01440ff27f16dbd246819014b70e9ebfd2538`，本轮复用其既有对照结论。 [原文](https://arxiv.org/abs/2312.07337) · [源码](https://github.com/ctu-mrs/RMS/tree/d9a01440ff27f16dbd246819014b70e9ebfd2538)|
|Koide Exact Point Cloud Downsampling|IROS 2023；扩展 ICRA 2025|在固定线性化点用加权核心集保持局部二次项，重关联及条件几何不同于本轮稳定尺度图属性。延续 M8 原文核查；未锁统一冻结图版本。 [IROS](https://arxiv.org/abs/2307.02948) · [ICRA](https://arxiv.org/html/2505.01017v1)|
|M3C2 / M3C2-EP|ISPRS JPRS 2013 / 2021，DOI 10.1016/j.isprsjprs.2013.04.009 / 10.1016/j.isprsjprs.2021.06.011|多尺度沿法向比较局部距离，EP 明确传播测量和配准误差。共用图表的分组回波只支持重复性判断，法向误差传播与独立表面真值仍未闭合。未运行作者插件。 [M3C2](https://doi.org/10.1016/j.isprsjprs.2013.04.009) · [M3C2-EP](https://doi.org/10.1016/j.isprsjprs.2021.06.011)|
|EAMC / Lidar-only Localization with 3D Pose-Feature|IEEE TIE 2023 / ICRA 2021，EAMC DOI 10.1109/TIE.2022.3219077|预先压缩地图或学习定位特征已有前例。方向属性预计算本身不是新问题。Pose-Feature 为学习式表征，不能代替实际高度残差与扫描时支持。 [EAMC](https://doi.org/10.1109/TIE.2022.3219077) · [Pose-Feature](https://lcas.lincoln.ac.uk/wp/wp-content/uploads/2021/09/p28-tarsha2021paper42.pdf)|

会议和预印本不适用中科院期刊分区。上述期刊的对应年度官方分区表本轮未取得，保持未核实。公开原文无法验证的细节、源码许可和提交保持缺项。本轮不据文献检索给出绝对新颖性结论。
