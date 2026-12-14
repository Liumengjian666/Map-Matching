# 成熟机制与复用
沿用[第58节来源索引](../m4_corridor/LITERATURE_AND_SOURCE_MAPPING.md)、[R8文献与许可](../m4_r8/LITERATURE_AND_SOURCE_MAPPING.md)、[R9统计](../m4_r9/COVARIANCE_SOURCE_AND_MATH.md)。多尺度顺序初始化已有R6串行实现，高斯分层已有HGMR前例。本轮只检验首次更新的作用，没有新增作者复现或原创性主张。采用第58节原驱动对象和原UKF，基于4463f7cb2中R9现有代码，未引入新依赖。与两层完整求解的区别为固定一次粗试探、余下混合优化，未实现在线退化检测。
