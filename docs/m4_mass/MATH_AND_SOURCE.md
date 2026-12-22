# 格内点数守恒
复用[第83节源码和文献合同](../m4_idt/MATH_AND_SOURCE.md)及本机 m8_full_ws/docs/m8_final/LITERATURE_COMPARISON.md。Koide 等 [IROS 2023 §III](https://arxiv.org/abs/2307.02948)、[ICRA 2025 §III](https://arxiv.org/abs/2505.01017)的加权核心集保留定点二次统计，前者包含六维二次模型的28维统计，后者用于多扫描因子。本轮只保留每格点数，不复现其完整算法或声称相同保证。旧M1-R1保留未加权实际点，第65、66节改点分配，第83节迁移作者ID但未改变每点贡献，未发现同合同对照。

输入为历史全点运动补偿后的0.1米质心，n指这些输入的计数。adapter.cpp select83 复用 [BIEVR作者采样](https://github.com/ethz-asl/BIEVR-LIO/blob/ccb78282786c3e191e7bb8a8069f751b42ef759e/BIEVR/src/preprocess.cpp#L68-L166)的预测0.5米格、mean_img_dist_ 排名、300格及真实索引顺序。密集格全留，每点1。普通格首点携带n。两种情形均为w=n/k。系数在整次求解中冻结，第四浮点槽传入核，未改变地图叶样本数。每帧检查系数总和等于输入总数，终检使用未加权命中。

generate.py 对第64节引用的kernel.cpp加权。设 a_j=0.45 V π_j φ_j(x)，d=0.55+Σa_j，r_j=a_j/d，e_j=x−μ_j。Sum::add 以 −w log d 计入代价，q=wΣr_j Q_j，b=wΣr_j Q_j e_j。J=[I,−[Rp]×/5]，梯度Jᵀb，半正定近似JᵀqJ。旋转在世界轴左乘，仅旋转Rp，同原点平移独立相加。对应按当前位姿动态查找。相同权重用于真实试探。测量次数、UKF噪声与门槛原样。

若格内损失极差为R，原总和与选后加权总和差的绝对值为n倍两个均值之差，至多nR。该界不保证真实梯度或终值相同。首点不一定代表整格，格内跨表面或目标曲率变化都会放大误差。

verify.inc 在历史真实预测处用不跨界的点检查六维中心差分及逐点独立加权求和，排除规则只影响导数测试。固定帧包含额外核验，不能用于正式计时。adapter.cpp 沿用上轮日志列名，budget_ms 含ID和计数，random_ms 为两时标间隙，固定帧还含身份核对，本轮不执行随机抽样。score.py沿用同一参考和事件函数。连续表中fd和id_hash为未运行的固定帧诊断占位0。
