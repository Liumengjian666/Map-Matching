# 真实调用链

1. ROS1 Live::observe_scan / observe_imu 接受真实 PointCloud2/IMU。磁盘与内存都使用已验证的同一个 XYZI 序列化和 PCL 读入。离线 C++ 从同一格式的源文件读取，参考文件位于输入目录之外。
2. causal.cpp::main 按扫描时间先呼叫 PoseEstimator::predict，再调用 PoseEstimator::correct。后者以上述预测启动原 NDT-OMP，以回调将候选仲裁挂接于 UKF 地图观测之前。
3. t10.hpp::native_spectrum 读原配准终止 Hessian，按尺度构造平移 Schur。recovery.hpp::decide_once 继续 B2 二级检查；t10.hpp::Risk::detect_event 用当前和过去消息确定 S0、S1、S2。
4. 冻结 T9::reuse 以唯一零槽强向解生成 E0 槽，DIRECT7 标量代价与模式细查沿用原接口。若主动探测无合法竞争则只记录探测。存在候选时 t4::refine 与全源 strong profile 验收。
5. PoseEstimator::correct 的观测向量保留三维平移与四元数，再进行一次 UKF 校正。轨迹、风险、搜索、实际提交与路径计时写入不同 CSV。离线 evaluate.py 读取官方同步参考，绝不反馈给定位。
6. GICP 通过 PCL 原注册接口成为独立基线，输入终止状态与 UKF 一致，未收敛则保留惯性传播。T10 代码编译自父提交冻结文件，不替换其选择条件。

完整图例见 flow.png 和可编辑的 flow.dot。
