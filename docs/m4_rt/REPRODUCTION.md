# 真实执行与数据边界

独立工作树 /home/jian/m4_rt_ws，研究分支 research/m4-boreas-rt。规划2fc6fce3a，起点b56c6dbe5。GitHub预注册、数据、运行提交分别见 git log，运行版本0edc77fd0e227f0179828c8fbb2ccddd6ad1fd15，轨迹225621b014192b3ffe46a98fc26f3c6a821d2137。对应本机59997eae4与4a9d7e498，上传重建提交，以文件树一致为准。

数据来自 University of Toronto ASRL [Boreas Road Trip](https://arxiv.org/abs/2602.16870)，[许可与署名](https://github.com/utiasASRL/pyboreas/blob/master/DATA_LICENSE.md)，[数据合同](https://github.com/utiasASRL/pyboreas/blob/8e100ff82ecd4992511da61b016398dbd230f205/DATA_RT_REFERENCE.md)。按[2Fast-2Lamaa](https://doi.org/10.1177/02783649261451003)表17同洞配对。使用Velodyne点时与独立DMU41，参考及建图姿态使用官方lidar_poses。地图与轨迹为本组派生，原始数据不随仓库上传。东14-28每10帧取一共275帧建1792880点，查14-38。西14-44取163帧建1509900点，查14-34。地图收据winter_frames是复用M8的字段名，均为同日。查询文件名微秒转纳秒精确对齐。每向首时刻之后程序仅读取点云、时标与惯性，不读取参考位置。传感器至地图最近点距离仅作离线位置覆盖提示。

按 DEPENDENCIES.sha256 复用本机M8与第61节二进制。构建见 ../m4_geo/REPRODUCTION.md，数学检查沿用 ../m4_geo/TEST.txt，实际驱动 ../m4_corridor/driver.inc，选区 ../m4_geo/geometry.inc，匹配 ../m4_r8/mix.cpp 结合R9协方差。零偏移全窗口无历史前缀。准备接口见 prepare_rt.py。DMU转至雷达原点加角加速度叉乘及向心项。时间间隔大于20毫秒东4西3个，见合同。工程检查验证首状态全协方差相同、首20帧与正式前缀相同、无细选前Geo等于H0c、输入点数及时间一致。运行总时间含载入、预测、前处理与更新，核心扣读盘，进程频率另计。固定8线程显式配置优先于默认线程环境。

仅在空副本、已有依赖及足够磁盘时复现。官方网络中断时待原进程退出后运行resume.sh，按尺寸断点重试并核MD5。已完成目录不覆盖。首次执行实际在下载期间完成inputs，resume.sh 349077等下载结束，余64个网络缺失后再次运行resume.sh完成。严禁并行计时。

    cd /home/jian/m4_rt_ws/docs/m4_rt
    bash fetch.sh
    OPENBLAS_NUM_THREADS=1 python3 -B prepare_rt.py inputs
    bash resume.sh
    bash pack.sh

只回读已有实验可用下列命令，不启动定位。

    cd /home/jian/m4_rt_ws/docs/m4_rt
    tar -tzf archive/receipts.tar.gz
    cat archive/RESULTS.csv
    gzip -cd archive/west_Geo.csv.gz | head

archive下八份压缩表含预测、终值位置、后验四元数、逐帧参考误差、耗时和选区。收据包包括原始下载清单、输入摘要、地图哈希、完整首状态、冒烟帧、时间日志与执行记录。原始输入、输出保存在本地run，禁止覆盖。选择验证不是额外独立观测。
