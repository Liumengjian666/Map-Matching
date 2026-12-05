# 自然失锁数据资格

**Gate A 为 BLOCKED。** 已取得并运行一段未参与历史开发的公开连续数据。原生 NDT 在该段的独立定位误差没有达到 T8 失锁门槛。合格自然事件为 0，正式验收要求至少 2 个来自不同物理区段或独立走航的事件。

## 一次冻结筛查

- 数据为 IILABS Nav A OMNI，冻结 UTC epoch 秒 [1738773103,1738773115]。历史 W1/W2/W3 中心分别位于约 1738773064、1738773123、1738773229。只取该冻结区间；从官方包获取头、尾索引和约 76.7 MB 的中间原始块，实际保留 130 条 LiDAR、2600 条 IMU（含窗口前保护）。各块 SHA-256 见 NATURAL_WINDOW_RECEIPT.json。 [IILABS 序列说明](https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/sequences/benchmark_sequences/)
- 独立先验地图采用历史封存的 DIFF 走航地图，查询为 OMNI 走航。用 OptiTrack 的 world→base 与封存的 T_map_world、T_base_lidar 外参获得 map→LiDAR 参考。不重估地图变换。初始姿态仅使用第一帧的外部参考，之后冻结原生 NDT/UKF 只读取雷达和 IMU，参考仅离线评估。IMU SI 换算、时间字段、0.20 m 近距离物理过滤沿用原有 Mid-360 合同。 [IILABS 真值说明](https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/ground_truth/)
- 完成 119 帧原生回放，固定地图坐标 APE RMSE 40.62 mm、P95 48.35 mm、最大 52.77 mm。最大三维误差已经显著小于任意方向失锁所需的 0.50 m，因此无需把任何这一段轴向波动判作失锁。结果适用范围仅为这一段真实走航。首轮转换因输入末尾保留了晚于最后扫描的 IMU 而触发结束断言；只裁掉扫描结束后的无用 IMU 后，使用同一区间正式复跑 119/119。

## 其他资产资格

| 资产 | 本轮判断 |
| --- | --- |
| IILABS 外部走廊 Loop | 官方说明动捕仅覆盖 Nav A 内部，外部走廊缺连续外部参考。 |
| FusionPortable corridor_day | 原有公共走廊机制窗和人工注入用于运行消融，地图相关参考及时标合同不足以支持自然失锁资格。 |
| SuperLoc Corridor01/02 | 官方页面列出传感器、地图和轨迹。当前已有资料未闭合走廊参考是否独立于定位估计及固定地图时标合同。未以其目录中的 GT 字样替代验证。 |
| 已有自有机器狗及手持资料 | 沿用历史资产索引，仅作资格确认。没有可核验的连续外部参考合同，未使用用户机器狗输入，稳定工作区未修改。 |
| GEODE 历史隧道片段 | 已有不同走航独立先验与同步外部参考合同不足，历史同次走航切分不计。 |

SuperLoc 只核查这一条补充公共方向，未追加重复下载或切换主要机制数据。 [SuperLoc 数据表](https://superodometry.com/superloc) · [论文原文入口](https://arxiv.org/abs/2412.02901)

T8 自然失锁定义保持：物理纵轴夹角不超过 20°、持续弱向至少 1 s，同时固定地图下纵向位置误差持续 1 s 超过 0.50 m。排除纯旋转、时间跳变、地图边界和设备丢帧。成功恢复需要纵向误差 ≤0.20 m、强向平移 ≤0.20 m、姿态误差 ≤2° 并连续五帧通过。受控开发窗使用单独的 100 mm、三帧代理标准。
