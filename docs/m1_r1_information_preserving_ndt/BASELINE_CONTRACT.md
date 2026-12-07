# M0 冻结入口

沿用 T13 的 `A` 运行臂。基于 T11 的 C++ 单线程原生 NDT-OMP，1 m 高斯网格、DIRECT7、终止阈值 0.01，原有 10 cm 预处理体素滤波。原始预测、初始化、UKF 和实际地图复用公开资产实验的冻结设置。无外部里程计融合，参考数据不进入定位进程。

原有回放将截止扫描时标的 IMU 逐条送入前向传播。保留 T12 的 Ouster 点时标解析、身体坐标转换、陀螺旋转补偿及已记载异常扫描回退。ENWIDE 平移去畸变保持冻结 M0 路径，不能用 T13 的诊断输入替代。ENWIDE 沿用 TunnelS 建图和 TunnelD 查询，使用辅助冻结图做连续定位；两次全站仪共框仍没有独立控制证据。报告共框不变的净位移，并将固定坐标误差标为条件性。IILABS 使用已归档独立地图与 OptiTrack 参考。FusionPortable 使用既有地图、回放窗口及因果锚点，绝对参考合同保持未闭合。

```bash
cd /home/jian/m1_r1_ws && docs/p64_r3_q11_r5_t13_tunnel_failure_prevention/build.sh run/m0-build
```

```bash
cd /home/jian/m1_r1_ws && docs/m1_r1_information_preserving_ndt/m0.sh /home/jian/p64_r3_q11_r5_t12_ws/run/enwide_full_input_v2 /home/jian/p64_r3_q11_r5_t12_ws/run/enwide_survey_aided/target run/runs/M0_ENWIDE
```
