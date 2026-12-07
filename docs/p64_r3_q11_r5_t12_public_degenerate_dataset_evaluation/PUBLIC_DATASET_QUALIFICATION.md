# 数据准入与实际取得

| 优先级 | 已核验或取得 | 正式准入结论 |
| --- | --- | --- |
| 1 ENWIDE TunnelS / TunnelD | ETH DOI 的网页入口错误，但 DSpace PID 接口可返回条目，该条目的 `ethz.libdrive.url` 指向可验字节的官方文件。两个完整 MS60 CSV、CAD 棱镜外参、Ouster 内参均已取得。两条独立公开录包分别为 14,983,936,757 和 7,485,669,675 B，完整录包现已到齐并校验长度、ROS1 索引和 SHA-256。前缀也单独归档供快速冒烟。官方公共目录未列全隧道先验地图。 | 优先延续。官方传输长连接提前关闭后，经断点续传完成。全量建图已执行，并保留原图和一次独立测量辅助图。仍缺跨走航测站共框证据，故绝对 ATE 及自然失锁只能按条件诊断。 [ETH 数据入口](https://projects.asl.ethz.ch/datasets/enwide/) · [官方文件端点](https://libdrive.ethz.ch/index.php/s/TaWP9QcSnR2Pz9Z) |
| 2 GEODE Shield 1–8 | 取得八个官方 Leica 文本，并核验记录、时间跨度和轨迹主轴。1–6 gamma，7–8 beta。时间段不同，公开目录及点图目录已检查，公开官方地图目录仅见楼梯 `stairs.las`。同类轨迹都以局部约 `(1000,2000,10)` 为基准，形状近似的 1/2/8 是后备可核验组合。 | 录制时间区分了这八条走航；局部坐标与轴向轨迹相似不足以证明同一物理管片、入口及其共同地图覆盖。仍须确认独立走航的重叠与参考之间刚体关系。旧压缩地图不具正式资格。 [官方序列表](https://thisparticle.github.io/geode/) · [作者外参及连续评价说明](https://github.com/PengYu-Team/GEODE_dataset#evaluation) |
| 3 Ulmberg | 作者公开目录实查列出 13.47 GB 袋、ROS bag 信息图片和一份位置参考。参考实取 9,408,508 B，SHA-256 与 TunnelS **完全一致**。启动脚本输入 `/cloud_registered_body` 与 `/Odometry`。论文的 BLK2GO 测图只用于非退化楼梯区域。 | 与 ENWIDE 对同一参考走航去重。现有公开目录没有覆盖整道隧道的独立先验地图，也没有第三条独立位置参考。 [作者公开目录](https://drive.google.com/drive/folders/1gjqJbWjUOy9wEN6bXiRI8wyaAtWJi6ft) · [原文 §V-C](https://arxiv.org/pdf/2408.11809) |
| 4 SuperLoc Corridor01/02 | Corridor01 有官方静态 PCD/外参/参考/初始化文件和既有 95 s 公共片段。作者固定地图为 FARO。复核 Q9/P38 具体阻塞，文件内初始注释 `# s 67` 与参考的时间零点、物理原点及地图—参考方向缺同期证据。同一锚点未经认证变换时约 166 m 数值差。Corridor02 历史有分发清单和配额回执。 | 固定地图有潜力。当前无可签署的位姿参考合同，保留历史事实。 [作者协议](https://arxiv.org/html/2412.02901v2#S4.SS2.SSS3) · [公开数据索引](https://superodometry.com/datasets) |
| 5 UrbanNav HK Tunnel 1 | 官方记录 398 s、3.15 km、17 GB。1 Hz SPAN-CPT + Inertial Explorer 原始参考与外参已实取。公开的 Tunnel map 是网页，当前下载端 TLS 中断，未获得点云、坐标或地图采集来源。 | 隧道 GNSS 失效期间的参考质量不能直接采用整套设备宣传的 RTK/INS 精度。缺独立冻结地图和隧道内部精度证据。 [原始资料与数据项](https://github.com/IPNL-POLYU/UrbanNavDataset#urbannav-hk-tunnel-1) |

同一数据集的论文失败率、前缀处理成功率、自然失锁发生率是三个不同指标。首先找到内在几何退化，然后在认证地图与参考上检验固定先验地图定位的实际自然失锁。
