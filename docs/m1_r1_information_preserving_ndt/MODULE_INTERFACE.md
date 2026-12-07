# 模块接口

C++ `m1::select(map, input, prediction, method, fraction, seed, enforce)` 在原有预处理后调用。`Matcher::moments()` 使用现有冻结 1 m 高斯地图的只读邻域接口。每条输入点具有原有点云数组索引。一个选择结果提供：

- `original` 与 `selected` 保持同一消息坐标和传感器时标。
- `retained` 与 `removed` 是预处理点云内的索引。对完整云回退，`selected==original`，下游按完整索引区间解释。原始雷达消息和预处理云继续由原通路保留。
- `full`、`subset` 为未按数量归一的 PSD 代理，`full_gradient`、`subset_gradient` 为同一个因果位姿下的梯度。分数、最差保留、弱轴保留、查询数、选点耗时与回退标记可用于诊断。
- 当前版本对实际 NDT 输入保持单位权重。后续可以增加代表点权重字段，此处无需改变优化器。
- 禁用时直接把原 `scan` 送入 `tracker.correct`。开启后若预测无效、信息不可用或可用子空间的最差归一信息低于 0.75，则实际输入回退到原云。正式预算按 `floor(fraction×n)` 取整。

M2 可独立读取完整和抽样的信息统计，M3 可按索引访问保留与删除的原云，M4 可在未来对未选中的点重新建立候选匹配。本轮没有调用这些后续模块。
