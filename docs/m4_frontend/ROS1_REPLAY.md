# H 原速回放准入

Shield1 尾窗未达 F 的轴向标准，H 的完整 Shield1 返程及原速 ROS1 验收未准入。冻结的 F 已有实际原速 ROS1 和 RViz 记录。 [冻结 F 回放说明](../m4_state_handoff/ROS1_REPLAY.md)

H 真实代码已经连接 IMU 扫描、因果去畸变、选择、实际成熟配准和单次原生 UKF。现有显示代码可发布粗/细采样、实际轨迹、所选前端与 NO_RELIABLE_MAP 状态。本轮结果是实际离线连续回放，未计为 ROS1 或 10 Hz 部署验收。 [实际短窗复现](REPRODUCE.md)
