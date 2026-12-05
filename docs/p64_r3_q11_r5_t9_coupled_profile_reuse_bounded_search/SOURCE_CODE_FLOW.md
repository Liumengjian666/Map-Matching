# 代码及调用关系

`build.sh` 从 T8 的版本化 overlay 生成隔离构建，再应用 `overlay.py`。冻结原型 `variant=D0` 保留 T5 调用路径。

1. 生成的 `causal.cpp` 中主帧循环消费时序 LiDAR/IMU，执行预测与原生六维 NDT，之后调用 `t5::decide`。T8 的 [调用源码索引](../p64_r3_q11_r5_t8_lightweight_multi_resolution_recovery/SOURCE_CODE_FLOW.md) 给出继承部分。
2. `t5::decide_once` 通过 `FineMap::pairs` 和 `geometry` 计算 Schur 平移退化比，冻结门槛为比率 <0.05 且至少 250 个合法观测。25% 空间均衡点池负责五维强向匹配。
3. `search` 使用冻结 H3 范围及 0.2 m 齐次槽，直至 ±2.2 m。每槽 `Native::profile` 在同一 1 m DIRECT7 地图做有界强方向优化。`peaks` 使用相邻槽确定模式，对非零模式试探 ±0.10 m。D 以最小原生代价选模式。
4. `native_overlay.inc::scalar` 保持原生变换、固定源点序、体素检索、float 乘积、奖励门控和源点平均。D1 只传递 `computePointDerivatives` 的 Hessian 开关。原生全优化器线搜索仍保留梯度。D2 的纯代价路径只用于强向回溯和最终守卫的代价值。
5. `profile_overlay.inc::reuse` 实现 E0–E3。两条支路从零槽出发。E0 保留初始强解，E1 热启动，E2 用 Hss、Hsw 和梯度预测再做完整五维优化。E3 在触碰边界、每第三槽或试探代价改善时重建锚点。最终护栏失败后运行一次 D2 全剖面回退。
6. 胜者由 `t4::refine` 执行相同的点面精修。守卫在全源对同弱位置求条件强解；继续使用 20 mm、0.2°、0.002 冻结标准。UKF 初次校正仍是唯一地图更新。
7. `bound_overlay.inc` 和 `bound_probe.inc` 实现 F 的实际候选探针。候选轨迹使用完整 D2 结果，探针只检查排名、上界、假设淘汰和计算成本。
