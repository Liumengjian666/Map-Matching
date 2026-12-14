# 继承来源

- [BIEVR-LIO 原文](https://arxiv.org/html/2604.14421v2) III-A 至 C、VI-C。冻结[作者预处理](https://github.com/ethz-asl/BIEVR-LIO/blob/ccb78282786c3e191e7bb8a8069f751b42ef759e/BIEVR/src/preprocess.cpp#L28) 的 voxelDownsample、sampleInformed，沿用原高度图及 ls_optimizer.cpp 匹配。BSD 三条款许可见 BIEVR_LICENSE。A是作者采样在本项目冻结图前端的应用。B、C是本项目对照，均非作者原版系统。
- [已归档 X-ICP、DCReg 及作者实现依据](../m2_r2_native/LITERATURE_AND_SOURCE_MAPPING.md)。复用 direction.hpp 26–84、136–157 的信息消元、资格及因果传递，instrument.py 生成真实匹配观测接口。仅继承方向分析，不宣称复现完整原作者定位系统。平方投影本身不作创新主张。
- [此前固定地图对照](../m3_frozen_map_closure/REPORT.md)提供原采样及真实早窗依据。新增研究仅为普通格等量代表点替换。算法与实现对应见 MATH_AND_SOURCE.md。
