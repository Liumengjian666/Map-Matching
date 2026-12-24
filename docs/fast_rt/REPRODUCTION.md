# 复核及原机复现
原目录 /home/jian/classic_fast_ws/docs/fast_rt，分支 research/classic-fast。依赖 Ubuntu 本机 ROS1 Noetic、PCL1.10、Eigen、GCC9、Open3D 0.19、SciPy、NumPy、pandas、matplotlib，及 ~/fastlio_localization_ws/devel/include/fast_lio_localization/Pose6D.h 消息头。复用 §62/63 数据，见 INPUT.sha256、../hdl_rt/INPUT.sha256 与 ../m4_deskew/REPRODUCTION.md。只在全新副本运行，切勿覆盖历史输出。以下不下载数据集。

    git -C ~/classic_fast_ws worktree add --detach ~/fast_rt_replay research/classic-fast
    cd ~/fast_rt_replay/docs/fast_rt
    mkdir -p ../../run
    git clone https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION ../../run/author
    git -C ../../run/author checkout --detach 2bc274ed0b36d14a5c34ada5e1473d52aa1db0d2
    git -C ../../run/author submodule update --init --recursive
    bash build.sh
    bash run.sh smoke
    bash run.sh full
    bash pack.sh
    python3 -B score.py
    python3 -B exposure.py
    python3 -B inspect_fixes.py

正式前检查每洞首20帧、真实 IMU、首次地图匹配比例>0.95；不能据误差重新运行。初始冒烟用 b2a05277b，日志表头原漏 down，解析仅补列名，不改行。当前代码已补。全程 c33e099b9，按记录时间1倍供数，异步调度、点树重建与 CPU 竞争会使修正帧序列不同；回读归档可精确复算，无需再跑。原始运行无ROS通信、可视化与传感器硬件。

仅从归档复核时在独立空副本 docs/fast_rt 下执行（无须下载作者代码）：

    sha256sum -c ARCHIVE.sha256
    mkdir -p ../../run
    cp -r archive/full ../../run/
    gzip -dk ../../run/full/*/frames.csv.gz
    python3 -B score.py
    python3 -B exposure.py
    python3 -B inspect_fixes.py

对照轨迹取同分支 ../hdl_rt/archive；真值仅读取本机旧数据，未入 replay.py。frames.csv 中 o0–o15 为局部状态、m0–m15 为本次输出可用的全局变换（行主序），localized=0 时不可直接使用。fixes.csv 是每轮真实试探，accepted 为是否发布。archive 下 east/west.csv.gz 带共同误差与原始末端位置；原始扫描 PCD 与点时不上传。
