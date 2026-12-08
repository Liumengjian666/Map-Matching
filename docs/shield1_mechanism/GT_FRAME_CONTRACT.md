# Shield1 参考协议

GEODE 维护者于 2026-01-11 回复 BIEVR-LIO 作者，Shield 序列使用单独设备，估计轨迹可直接与公开参考相比。以作者输出的 IMU 原点位置、不额外应用 multi-device gamma 标定脚本、60 ms evo 位置关联、无尺度 SE(3) 作为本轮里程计优先口径。该口径由作者说明选定。来源未给出物理棱镜杆臂的精确测量。 [GEODE 作者回复](https://github.com/PengYu-Team/GEODE_dataset/issues/16#issuecomment-3734579578)

历史 ID 原版 Shield1 的 native ATE **0.295945 m**，论文为 **0.256 m**。全轨迹有 5,424 条输出，配对 1,391 条，参考末尾少约 22 s。工具逆变换分别假设输入为 IMU 或 LiDAR 的敏感性结果 **0.416444 m** 和 **0.417773 m** 保留于继承结果。公开 MS60 文件为位置参考；姿态不参与误差认证。10 m 名义距离与参考弦长作分母的指标均保留。 [Table IV](https://arxiv.org/html/2604.14421v2#S4.T4) · [历史评价](../m3_r2_reproduction_closure/SHIELD1_EVO_RESULTS.json)

固定图评价只在去程配对位置估计唯一参考变换。返程所有分支共用同一变换，原点歧义和长直行带来的方向可观测性限制记录在报告。配对参考只供离线评分，同一录包去返程为不共扫描的开发验证。
