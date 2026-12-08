# 论文与实现核对

|机制|实际源码|
|---|---|
|NDT 指数核，Magnusson §6.2|冻结 `pclomp/ndt_omp_impl.hpp:64–93` 计算 (d_1,d_2)，238–269 取 DIRECT7 叶，485–533 累加实际核及导数。|
|粗叶特征值| `pclomp/voxel_grid_covariance_omp_impl.hpp:335–357` 正则化高斯特征值与逆协方差。|
|高度图与切向梯度|作者 `BIEVR/src/ls_optimizer.cpp:55–130`，`BIEVR/include/bievr_lio/ls_optimizer.h:27–140`。G 的双线性同单元值与作者兼容，使用精确局部梯度。|
|MID| `BIEVR/src/preprocess.cpp` 的 `sampleInformed`，由 D/F/G 共同使用。|
|CPU VGICP|官方 `include/fast_gicp/gicp/impl/fast_vgicp_impl.hpp:73–166` 的对应、协方差逆和线性化。|
|HGMR|原文 §4 的树及自适应关联提供前例对照，实验未用 HGMR 代替 G。|

[作者冻结源码](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e) · [官方 VGICP CPU 源码](https://github.com/koide3/fast_gicp/blob/0e7ec1441c99f7be453db2ea216d5de029387417/include/fast_gicp/gicp/impl/fast_vgicp_impl.hpp)
