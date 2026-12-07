# 作者原版复现

完整原版位于独立目录 run/BIEVR-LIO，工作树无改动。固定为 ccb78282786c3e191e7bb8a8069f751b42ef759e，BSD-3-Clause。Ceres 2.2.0 固定为 85331393dc0dff09f6fb9903ab0c4bfa3e134b01。使用 Noetic、GCC 9 与 TBB，在隔离安装前缀构建。 [作者源码](https://github.com/ethz-asl/BIEVR-LIO/tree/ccb78282786c3e191e7bb8a8069f751b42ef759e)

作者 process_bag 读取完整 TunnelD 原始袋、原有 enwide.yaml 和算法 defaults。运行只关闭 dashboard、打开点云发布并增加轨迹路径。没有先验地图或参考校正。记录 1186/1189 条轨迹，日志出现两次点云时间倒序剔除，起始还有初始化窗口。

完整处理用时 34.79 s，峰值 RSS 179264 KiB。此吞吐为离线文件处理并包含诊断发布。位置评价对 1183 个时间合法 MS60 样本做全程三维刚体对齐，不作缩放。论文表 III 报告 4.35 m，本轮为 55.41 m，未复现作者数值。作者表格所用评估轨迹和对应实验源码提交尚未取得，差异未归因。20.004–33.007 s 里程计净位移 23.902 m，MS60 为 25.112 m。

原版 GEODE Shield1 未取得可读录包，标记 BLOCKED。数值和点云见 [原版结果](ORIGINAL_METHOD_REPRODUCTION_RESULTS.csv)、[轨迹图](AUTHOR_ENWIDE_ODOMETRY.png) 和 [作者采样可视化](AUTHOR_MID_SAMPLING_ENWIDE.png)。
