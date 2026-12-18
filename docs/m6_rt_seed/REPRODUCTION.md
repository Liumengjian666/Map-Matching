# 实验归档复现
预注册参见本目录 PREREGISTRATION.md。原提交只读依赖包括 /home/jian/m4_deskew_ws 的 run/build、run/east、run/west、run/14-34、run/14-38、smoke、full 及 docs 下冻结程序与归档。原始扫描和地图还需 /home/jian/m4_rt_ws/run。初始准备见[第64节](../m4_deskew/REPRODUCTION.md)；依赖未迁移的主机需先还原历史环境，不在本轮下载。输入侧文件复用同一物理路径。run.py逐项核对历史清单、地图、锚点、扫描及惯性序列、各扫描文件存在、时标和侧文件统计；不声称重新逐字节哈希了所有激光扫描。

在新的独立科研副本、没有既有run输出时，按行执行。第一次构建时驱动和查表编译并行，初次链接等待对象未齐而退出。驱动完成后原样链接成功；未改算法，未重跑轨迹。下列顺序已串行化。

    cd /home/jian/m6_rt_seed_ws/docs/m6_rt_seed
    mkdir -p ../../run
    ln -s /home/jian/m4_deskew_ws/run/east ../../run/east
    ln -s /home/jian/m4_deskew_ws/run/west ../../run/west
    ln -s /home/jian/m4_deskew_ws/run/14-34 ../../run/14-34
    ln -s /home/jian/m4_deskew_ws/run/14-38 ../../run/14-38
    bash build.sh
    bash link.sh
    bash serial.sh
    python3 -B score.py
    python3 -B timeline.py

生成源码为原对象对应causal.cpp及generate.py从上阶段源码生成的guide.cpp，摘要见BUILD.sha256。launch.py写入全段窗口，零平移干预。PEAK_SEED存在启用，未设置关闭；严禁覆盖已有输出。正式每洞每臂一次，单进程串行，匹配及运动补偿沿用8线程。smoke为原样前20帧额外验证，另核对正式前缀。每帧用原始编号、合法中点状态和点时补偿，IMU中断不重置。
score.py在全部轨迹终止后沿用evaluate_rt.py的同名计算段，原生A和H0c指引导后的各自底座，表格kind区分历史与本次。官方时标逐帧精确配对；三维位置误差>0.5米连续≥1秒，间隔>0.2秒断开。1秒相对平移以各自姿态旋回局部系，目标时间允许60毫秒偏差。误差与触发关系只在离线评价。核心扣除PCD载入，含补偿、点时文件读取及全部匹配。历史对照是跨批次同底座，不能直接归因细小成本差异。RECEIPTS保存状态、窗口、表载荷、进程用时和冒烟记录；archive压缩轨迹合并每帧源计数、预测、引导、终值、校正、时间、误差和原事件。跨批分数、位置及轨迹比较都不用后验对齐。

两脚本只处理已有结果，沿用第64节历史全段。保留原时间间隔切分，因此两个严重段之间的短时间断开本身不构成恢复证据。TIMELINE定位每组第一个严重段、首末触发和拒收等时刻。TRIGGERS列出全部真实干预帧，TRIGGER_STATS中worse_seed、worse_endpoint及worse_post分别表示相对该帧预测误差数值增加的次数，非独立试验且不设显著性含义。运行日志第一列PRE记录第一次引导前逐帧完全相同的长度。GATES中的opportunity仅表示有时间机会，不代表成功。
