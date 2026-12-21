# 文献与实现边界

- Pfreundschuh、Tuna、Le Gentil、Siegwart、Cadena、Oleynikova，2026年7月2日，[BIEVR-LIO: Robust LiDAR-Inertial Odometry through Bump-Image-Enhanced Voxel Maps](https://arxiv.org/abs/2604.14421v2)。沿用已读全文，复核第III节、附录C式14–17及表VII、VIII。按预印本记，未确认期刊DOI及分区。原文强调Shield1小起伏，Cloister对分辨率不那么敏感。原任务是在线里程计。本次验证冻结图同日车载双隧道，不能把论文里程计结果当定位对照。
- [作者代码](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e)，BSD 3-Clause。BIEVR/src/bievr_map.cpp 44–155分组、158起按最小特征向量定法向、205起图像更新、311按真实距离加权。src/preprocess.cpp 68起 sampleInformed 用预测变换分组评分，高密区优先保留，剩余格保留基础点。src/ls_optimizer.cpp 18–42外循环，55–132关联与雅可比，163起LM试探。include/bievr_lio/ls_optimizer.h 62起掩码与梯度。未复制整套作者后端。
- 第70节 9813bedf8 固定图消融已有Shield1实测。复用 m4_handoff_ws 的只读加载接口、shield1_mechanism_ws 的分支清零修复与共享库。生成 ls.cpp 只在修复版增加外循环计数。第64节 4bd5c30e6 的运动补偿、原生A及H0c均直接继承，未重跑。本轮新增的是跨场景受控验证，不主张作者机制原创。
