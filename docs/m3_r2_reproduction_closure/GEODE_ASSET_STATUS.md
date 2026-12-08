# GEODE Shield1 资产恢复

HIKVISION 接入后，exFAT 分区挂载于 `/media/jian/HIKVISION`。历史链接 `/home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag` 解析至外置盘中的 `dataset_archive_2026-12-02/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag`。录包字节数 4,500,527,001，逐字节 SHA-256 与历史记录一致。

```text
162ed09ab6b262f89ac46c45bac36ad2335a6f869b360b80d80ddf59d0b22091
```

`rosbag info` 可读索引，录制 542.740904 s。包含 5,427 条 `/livox/lidar`（`livox_ros_driver/CustomMsg`，MD5 `e4d6829bdfe657cb6c21a746c86b21a6`）与 109,966 条 `/livox/imu`。作者 gamma 配置使用这两个话题，不使用外部 `/imu/data`。ROS1 独立编译复用系统已有原始 Livox 消息定义。未迁移或重写录包。官方 Drive 的范围请求返回 ROSBAG 文件头，启用本地录包后停止重复下载。 [GEODE 官方主页](https://thisparticle.github.io/geode/) · [作者配置](https://github.com/ethz-asl/BIEVR-LIO/blob/ccb78282786c3e191e7bb8a8069f751b42ef759e/config/sensor_configs/gamma.yaml)

公开 `Shield_tunnel1.txt` 有 1,561 条位置参考，时间戳 1706671253.34–1706671810.04。录包到 1706671832.10 结束。官方工具 `gamma2GT_leica.py` 使用输入姿态右乘给定外参的逆，但未在脚本内指定输入是 LiDAR 还是 IMU 原点。两个解释和不做杆臂换算的控制值独立保留。 [GEODE 官方工具](https://github.com/PengYu-Team/GEODE_dataset/tree/c6e930623d4fed450d7fc50e16e3ffe0288b692b)

```bash
findmnt --target /media/jian/HIKVISION
readlink -f /home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag
sha256sum /home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag
source /opt/ros/noetic/setup.bash && rosbag info /home/jian/geode/Shield_tunnel1_gamma/Shield_tunnel1_gamma.bag
```
