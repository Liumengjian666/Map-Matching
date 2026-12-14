# 重现
独立工作树 /home/jian/m4_geo_ws，分支 research/m4-geometry-link。仅在新副本执行，需第58节真实资产、前缀、H1c各组states、driver.o、mix.o、桥接头与链接脚本，依赖见 ../m4_corridor/REPRODUCTION.md。地图、锚点、时标、IMU、历史轨迹、前缀及编译对象均核查摘要。实际命令逐行执行，异常即停。

    cd docs/m4_geo
    bash build.sh
    bash test.sh > TEST.txt
    bash replay.sh
    python3 score.py
    python3 plot.py

GEOMETRY取消时退回原内核，Geo启用真实选区，Shuffle为同规则数量对照。顺序为每个偏移0、1、−1依次运行两臂。匹配固定8线程，其他默认1。核验每臂历史状态与协方差逐字节一致。继承原5毫秒时间配对和严重事件（连续三维误差>0.5米至少1秒，配对间断>0.2秒分段）。图及CSV窗口从0计。LINK为每窗统计，TRAJECTORIES包含位置、后验姿态、误差与方向，RECEIPTS包含进程和初态。score.py复用冻结score.py评价主体和历史比较数据，校验未激活前缀与原H0c逐元素相等。单元测试中关断比较原对象，数值差分只在局部固定邻域检查梯度；开启合成点无单轴时检查粗层和空支撑，另验单轴与符号不变。历史耗时只作参照。
