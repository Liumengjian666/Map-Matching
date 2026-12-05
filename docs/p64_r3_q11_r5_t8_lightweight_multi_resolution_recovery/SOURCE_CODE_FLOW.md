# 冻结 D 的数据流和实际候选机制

基准为 T7 远端 `85e1a02b9a83eed1c5aba7a7a72402af747a3d54`，从该提交和其确立的 T5、T4、T3 源码读取。以下行号对应基准版本。生成后的 `causal.cpp` 和 `tracker.cpp` 来自 T7 的真实研究构建，位置用 T7 生成后的文件行号标记。T8 对私有副本仅加计时和计数。

| 数据流／阶段 | 函数与源码 | 实际机制 |
| --- | --- | --- |
| 时间因果推进 | T7 `run/t7_adaptive/bin/causal.cpp:225–259` 的 `main`，T5 `run_recovery.py:22–37` | 时间戳不晚于 LiDAR 帧的 IMU 才进入 `tracker.predict`。同一预热阶段载入同始态。评测注入在预热完成时加到状态，不给搜索器提供偏移真值。 |
| 原生六自由度配准 | T7 `tracker.cpp:185–197` 的 `PoseEstimator::correct`，T7 `causal.cpp:259–270` 的 `decision_hook` | 从 IMU 预测位姿启动原生 NDT，在 UKF 校正之前取得 `base`。研究驱动还记录 `fixed`、`oracle`，另计诊断开销。 |
| 退化方向 | T5 `recovery.hpp:68–77` 的 `t5::decide` → T3 `fine_online.hpp:27–68` 的 `FineMap::pairs` 和 `geometry` | 20 cm 源体素、固定地图 KNN 点面门控。将旋转块消去得到平移 Schur，最小特征值比 <0.05 且对应至少 250 才触发；弱轴符号取 X 分量非负。单一平移弱轴。 |
| 源与强方向初始化 | T5 `recovery.hpp:77–98` → T4 `bias_fine.hpp:16–28,68–88` 的 `fine_source`、`coarse_pool` | 点面源在 0.42–8 m 内按约 3.5 cm 保留原始代表点，候选 NDT 从全源按 2 m 块固定种子 45101 抽约 25%。后者未换低分辨率 NDT 地图。 |
| 搜索半径与槽 | T5 `recovery.hpp:104–115,12–39` 的 `decide`、`search` | 原生 `base` 的一维邻域，初始半径由绝对弱向 IMU 创新量与因果速度决定，`clamp(0.50+3 innovation+4 speed·dt,0.50,2.0)` m。0.20 m 步长，格数上取整。边缘外向下降或满足原生奖励竞争判据时扩至 ±2.20 m，最多 23 槽。计算并记录预测弱向标准差；策略 H3 实际由经验半径驱动，标准差仅用于另一个未选策略。 |
| 强方向优化 | T3 `strong_ndt.hpp:28–45,56–119` 的 `Native::profile/evaluate` | 世界平移加 XYZ Euler 图，每槽固定弱平移偏移，优化两个正交平移与三个旋转。旋转使用 5 m/rad 归一化。1 m DIRECT7 NDT 平均负奖励，强变量硬盒 ±0.12，步范数限 0.05，最多 10 循环及五级回溯。每个试探仍计算梯度，接受后重新求 Hessian。每次代价重新变换和查询。候选既未运行完整六自由度 NDT，也未逐候选跑点面 ICP。 |
| 峰与排序 | T4 `bias_fine.hpp:245–255` 的 `modes`，T5 `recovery.hpp:41–54,112–131` 的 `peaks`、`decide` | 保留中心槽，非中心要求内部局部极小、与中心和其他保留峰至少 0.50 m、成本不高于 0.90 倍中心负成本。每个非中心峰尝试 ±0.10 m 局部槽且不越外界。D 在复评后的模式中取最小 NDT 代价。仅 E/F 开启射线几何排序。 |
| 最终弱向精修 | T5 `recovery.hpp:131–145` → T4 `bias_fine.hpp:35–66,152–199` 的 `refine`、`exact` | 只精修冠军。一维截断平方点面，有界 ±0.12 m，初次解析分段、一次更新对应、一次最终重查。共同支持、降代价及非零更新共同决定 `pass`。D 在精修失败时回到原生结果；E/F 的几何支持下 `ALREADY_CONVERGED` 分支不适用于 D。 |
| 保强及 UKF | T5 `recovery.hpp:158–170`，T7 `causal.cpp:267–319,735–755`，T7 `tracker.cpp:197–237` | 在同一个弱偏移用全源重做五维强剖面，校验强位移 ≤20 mm、旋转 ≤0.2°、代价差 ≤0.002，仅通过时替换原生观测。最后以位置 XYZ 与单位四元数 WXYZ 提交一次原生 UKF 更新。 |

关键源码入口。 [冻结 T5 D 决策](../p64_r3_q11_r5_t5_geometric_discrimination_recovery/recovery.hpp) · [T4 点面和候选](../p64_r3_q11_r5_t4_bias_aware_fine_localization/bias_fine.hpp) · [T3 强剖面](../p64_r3_q11_r5_t3_strong_fine_coupling/strong_ndt.hpp) · [T3 地图与 Schur](../p64_r3_q11_r5_t3_strong_fine_coupling/fine_online.hpp) · [T7 构建](../p64_r3_q11_r5_t7_adaptive_resolution_independent_accuracy/ACTUAL_COMMANDS.md)

## 被选中的候选为什么能恢复

T7 开发窗首次注入后帧索引 12，原生配准后产生 23 槽、三个模式。中心、负向和正向模式的弱向偏移为 0、−2.00、+0.90 m，候选平均负 NDT 代价约为 −2.689352、−2.828145、−2.722902。−2.00 m 模式靠近同 D 未扰动轨迹，由同帧同图同源的 NDT 代价当选，再通过点面和保强守门。源代码从不依据注入值生成 −1.90 m 正确候选。历史未扰动轨迹仅用于离线评价。数据支持一个因果受控恢复机制，无法证明自然失锁或独立 GT 精度。 [T7 真实连续结果](../p64_r3_q11_r5_t7_adaptive_resolution_independent_accuracy/ACTIVE_LOCALIZATION_RESULTS.csv)
