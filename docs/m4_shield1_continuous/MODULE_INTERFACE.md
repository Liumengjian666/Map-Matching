# 模块入口

localizer 接收原始 ROS1 bag 或 live 标志、冻结 NDT PCD、作者高度图二进制、去程质心回执、去程锚点、输出路径、臂、最大返程帧数与线程数。

每臂输出 CSV 包括实际扫描扫尾时标、连续 UKF 后验、匹配器位姿、候选实际观测计数、预处理点数、匹配点数、粗细点预分配、优化耗时和探针统计。正式比较置臂为 ABCDEF，D 在 C 前执行只为给出同帧点数。当 C 单独指定时内部也运行 D，只有 C 发布 ROS 轨迹。M2 不参与任何下采样、配准或滤波分支。

输出单次地图观测由历史 PoseEstimator::correct 执行。REF/GNSS 输入不存在。冻结高度图导入只填充已观测图像和 measured centroids。无测试地图更新 API。运行模式均使用同一去程部署锚点。

## 实验入口

以下从独立工作区根目录执行。历史工作区路径固定在构建脚本及 ROS1 launch 的默认值里。先生成只读地图质心索引和去程锚点，随后运行六臂。原始袋及两张冻结大地图留在本地，哈希登记在 ASSET_SHA256.txt。

```bash
python3 docs/m4_shield1_continuous/reference_protocol.py "$PWD"
docs/m4_shield1_continuous/build.sh
docs/m4_shield1_continuous/run_case.sh continuous ABCDEF 0
M4_QUERY_TRACE=1 docs/m4_shield1_continuous/run_case.sh queries ABCDEF 64
source /opt/ros/noetic/setup.bash && /usr/bin/python3 docs/m4_shield1_continuous/raw_coverage.py /home/jian/shield1_mechanism_ws/run/shield1_cached.bag run/raw_return_stamps.csv
python3 docs/m4_shield1_continuous/evaluate.py "$PWD"
docs/m4_shield1_continuous/ros_replay.sh
```

如重建独立作者源码目录，使用 BIEVR-LIO 提交 ccb78282786c3e191e7bb8a8069f751b42ef759e，再将 frozen_map_import.patch 应用到独立 checkout。补丁仅加导入接口，链接前轮作者共享库。离线完整对照执行时的可执行文件 SHA 与带可选查表探针的构建 SHA 分别保存。打开探针后只在采样帧记录查表时间。短窗对照确认探针没有改变输出。
