# 论文与配置协议

| 来源 | 作者实际协议 | R5 评价边界 |
| --- | --- | --- |
| FusionPortable §III | 独立 Leica BLK360 多站扫描。室内轨迹由先验地图 NDT 生成。公开原始录包和预处理录包。表 III 的 corridor day 为572秒、669米。 | 正在确认官方归档的原始传感器内容。官方轨迹作为地图辅助参考。 |
| PALoc §III、VI、VIII-D及图5 | 因子图结合 LiDAR 里程计、退化感知点面地图因子及其他因子。走廊分析讨论 X 平移以及窄通道与路口的约束差别。PALoc 参考由作者单独公开。 | 发布参考与官方文件分别评价。定位入口同时启动 FAST-LIO 与 PGO。在线滑窗仍需作者文档所述的适配。 |
| DCReg §7.1、§7.3、§7.4、§7.5 | Schur 解耦旋转/平移及物理方向识别，再以结构感知预条件改善求解。图17为限距5 m，表9为限距10 m，表9完整 DCReg 的7.44 cm为作者 ATE。 | N 保留原始有效距离。R10和R5只作受控对照。论文 ATE 与固定地图坐标误差分别列出。 |
| LHMM | 作者仓库将 FusionPortable corridor_day 列为 fp_2，长度669 m，地图源为 Leica BLK360，类型为退化。仓库安装和运行代码仍标为待发布。 | 初值、参考版本和误差协议尚无完整公开材料佐证。 |

PALoc 核查版本 6dc6722d52499a69ff2ad39c438fa00cbf53ddf9。已读两份 corridor launch、对应 YAML 和 Tutorial/loc.md。定位配置启动 fastlio、pgo_localization，关闭回环，地图体素为0.5 m，启用全局先验，默认序列名带 _ref。普通配置打开回环。作者 DCReg 本地源码核对为 8ce8451b15491a4bbe17cf85ab02a8bed6696861。

[FusionPortable 原文](https://fusionportable.github.io/files/jiao2022fusionportable.pdf) · [PALoc 原文](https://arxiv.org/html/2401.17826) · [PALoc 配置](https://github.com/JokerJohn/PALoc/tree/6dc6722d52499a69ff2ad39c438fa00cbf53ddf9/paloc/launch) · [DCReg 原文](https://arxiv.org/html/2509.06285v2#S7) · [LHMM 作者仓库](https://github.com/ljy-zju/lhmm)
