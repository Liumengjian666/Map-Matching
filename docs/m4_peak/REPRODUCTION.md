# 实际复现
在新副本的 docs/m4_peak 下运行，每行独立执行。实际根目录 /home/jian/m4_peak_ws。只读依赖 /home/jian/m4_geo_ws/docs/m4_r9/mix9.cpp、同树m4_first历史比较、/home/jian/m4_corridor_ws 的第58节资产。需原始TLS地图、走廊扫描、IMU、锚点及参考，主机配置见 [走廊复现](../m4_corridor/REPRODUCTION.md)。Git归档不含外部数据。构建脚本核对原对象、输入及前缀哈希。运行前避免同机争用，输出已存在将拒绝覆盖。

    cd /home/jian/m4_peak_ws/docs/m4_peak
    bash build.sh
    bash test.sh > TEST.txt
    bash replay.sh
    python3 score.py
    python3 attribution.py
    python3 plot.py

历史驱动参数H1c用于构造双层索引。环境变量GEOMETRY未设复原原内核，Peak和Shuffle才启用选区。每偏移先Peak后Shuffle，单进程串行，求解器内部固定8线程。首窗之前状态无额外定位或真值输入。cmp逐偏移比对真实初态及协方差。test.cpp关断与旧对象比较、梯度差分、平顶及边界、无支撑试验。score.py复用原逐窗评分和事件函数，校验两臂各窗首次选区前探针一致、粗层前缀和输入时标。TRAJECTORIES给出每帧预测、配准、后验及误差。LINK为选区曝光。PAIRED及COMPARISON中Lead仅为历史记录。RECEIPTS含初态、运行及时间记录。核心为帧总时间减载入，含前处理、预测、选区、求解、校正，不含一次性建表。完整进程另含前缀及启动。历史耗时受系统负载和缓存影响。

FIRST_FRAME 是事后描述，检验峰位与已知平移干预的反向量相差多少，不用于门槛判定。所有首帧即选中非空，正式轨迹无未激活初始连续段，前缀逐帧比较样本为零。实际验证通过的是原状态收据与同状态首帧、关断合成对照。DEPENDENCIES 中论文路径仅供核对本机下载哈希。
