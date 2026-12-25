# 继承与查重

沿用[第90节源码映射](../m4_open/LITERATURE_AND_SOURCE_MAPPING.md)、[R8论文核验](../m4_r8/LITERATURE_AND_SOURCE_MAPPING.md)及[方向判据](../m4_geo/LITERATURE_AND_SOURCE_MAPPING.md)。Eckart、Kim、Kautz 的[HGMR](https://doi.org/10.1007/978-3-030-01267-0_43)（ECCV 2018）第4.1节及算法1、式4–6提供局部复杂度、后验分配和马氏距离更新的依据，原GPU作者源码与许可未核实。既有规则体素实现采用硬分格，没有重复运行原作者。X-ICP与DCReg的平面方向投影、旋转消元为资格机制前例。未认定会议分区或作者求解器等价。

对比第81节本机m3_hv_ws的Plane与Off，在真实像素支撑下移除高度值而保留法向行；第58节附近m4_height_ws的实验在另一高度残差与分组路径。两者都没有改变本次NDT体素高斯分量法向中心。第90节已具备Gate真实轨迹。第91节改动条件密度，与这里保持高斯权重和协方差不变的投影消融不同。这里沿用成熟正交投影，未提出原创机制。

第90节冻结kernel.cpp摘要56f9a9abd0281235719c3fb443c7f89ec398836a4bf203c3c36b17257e123399。build.sh核验含历史driver.o，generate.py派生的源码见kernel.cpp，编译摘要在BUILD.sha256。原始地图、激光惯性时标与第64节保持一致。
