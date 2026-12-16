# 复现及数学源码对应

工作树 /home/jian/m4_deskew_ws，分支 research/m4-rt-deskew。规划b123e85df，起点4310d870f，GitHub预注册6514c6f98，执行75e8fe6f4，轨迹de680c65a。工作站提交086a256fe、87ddbb786、8c915bf63与上传提交按相同文件树核对。

## 文献和实现边界
Vizzo、Guadagnino、Mersch、Wiesmann、Behley、Stachniss，[KISS-ICP](https://arxiv.org/pdf/2209.15397)，IEEE Robotics and Automation Letters 2023，[DOI](https://doi.org/10.1109/LRA.2023.3236571)，未核中科院分区。核对原文第III-A节式4及[作者Preprocessing.cpp第56至80行](https://github.com/PRBonn/kiss-icp/blob/1ffa7d7512f10bfc8b1185095011fa31184019e3/cpp/kiss_icp/core/Preprocessing.cpp#L56-L80)，该提交MIT。论文恒速旋转和平移分开，当前源码用相对位姿对数与归一化采样时刻指数映射到扫描末端。只独立适配论文运动学，不复现整套里程计。数据源和许可见[上一阶段](../m4_rt/REPRODUCTION.md)，官方[点时与DMU](https://github.com/utiasASRL/pyboreas/blob/8e100ff82ecd4992511da61b016398dbd230f205/DATA_RT_REFERENCE.md)。

motion.hpp 应用 p0=Exp([ω]×τ)p+τ R_WLᵀ v_W，τ为实际相对中点秒数，旋转为雷达轴角速度减陀螺零偏，v为雷达原点世界速度。取扫描中点完成IMU传播后、地图校正前状态。冻结pose_system.hpp第10、62–78行的状态索引3至5、6至9（wxyz）、13至15。times.py 按原2–40米掩码逐点核对原始PCD并恢复原始下标，传感器转轴后只保留不晚于中点的最近角速度。正时差外推，不使用未来状态。离线准备侧文件相当于传感器字段解码，不含匹配、预测或去畸变。deskew.inc 先按原PCL 0.1米分组（范围内804进制保持原排序），组内逐点补偿后取均值，不将新位置重新分箱。此控制会保留原有跨表面混组风险。工程前20帧额外核对原PCL质心，正式计时不做二次滤波。静止、正负匀速和旋转见test.cpp。build.sh只替换原driver输入调用，原混合核对象哈希不变。选区及联合配准同[§61](../m4_geo/MATH_AND_SOURCE.md)。记录的front_ms包括原有分组工作。核心和离线总成本均计时点文件读取，未计入原始数据格式转换或ROS传输。

## 已有依赖的新空副本
沿用上一轮完整本地缓存、编译器、8线程显式并行、原生对象与脚本。不得覆盖现有run。首个命令核对冻结PCD和状态文件。命令逐行执行。

    cd /home/jian/m4_rt_ws/run && sha256sum -c --quiet inputs.sha256
    cd /home/jian/m4_deskew_ws/docs/m4_deskew && mkdir -p ../../run/build
    OPENBLAS_NUM_THREADS=1 python3 -Bu times.py >../../run/times.log
    bash build.sh >../../run/build.log 2>&1
    bash serial.sh >../../run/serial.log 2>&1
    python3 -B compare.py
    bash receipt.sh

archive 的八组轨迹和对应_motion表通过纳秒时标连接。RESULTS含全部指标，INTERVALS含严重事件，PAIRED含补偿前后变化，SUPPORT含方向与细命中，RUNTIME含分段耗时，MOTION为补偿量。receipts.tar.gz含状态、点时摘要、最近DMU时标、抽查和运行日志。已有数据只读查看可执行以下命令。

    cd /home/jian/m4_deskew_ws/docs/m4_deskew && cat archive/RESULTS.csv
    xdg-open /home/jian/m4_deskew_ws/docs/m4_deskew/archive/before_after.png
