# 第58节复现

独立工作树 /home/jian/m4_corridor_ws，分支 research/m4-corridor。规划 c646c33f278262edfeecfec761edee0d4d94eb17；代码起点 f7a80a79cb00219ab391a1db2c4c49b3c42b52b4。预注册 d42e554f，窗口与驱动 47b0611a，验证及运行脚本 ba113366。只在有历史外部依赖的全新副本执行。inputs.json 给出原地图、输入清单、IMU、锚点、历史H0c轨迹哈希。另需 M8 原始 PCD、官方参考文件与 evaluate.py、R8编译链接脚本和R9原编译对象，路径见 prepare.py、build.sh、replay.sh、score.py。禁止覆盖已有 run 目录。全部命令从仓库根目录依次执行，每步不通过即停。

    mkdir run
    cd docs/m4_corridor
    python3 prepare.py
    bash build.sh
    bash replay.sh zero && python3 verify.py zero
    bash replay.sh test && python3 verify.py test
    python3 score.py && python3 plot.py

build.sh 取原R6类和R8入口生成独立驱动，比较R9源码再链接冻结对象。零偏移验证通过才写入 verified。每个干预顺序H0c、H1c、A，依次0、+1、−1，显式8线程匹配，环境默认线程1。真实历史参考及计算限制见 MATH_AND_SOURCE.md。

WINDOWS 采用零基编号，stop不包含，图中编号从1起。CHECKS 为复核记录。RECEIPTS.txt.gz 包含进程日志、状态及时间，states顺序为窗口号、时标、最近IMU、最近更新、更新次数、16维均值、256项列优先协方差及扰动后位置。TRAJECTORIES.csv.gz 含每帧预测、匹配、后验、支撑、时间和离线误差。OUTCOMES 按每窗记录，EVENTS 记录每段事件，EXPERIMENT_RESULTS 的both只合并正负两组。RUNTIME_RESULTS每组不同计时范围共享进程级RSS与墙钟。缺配对保留为空。若只重绘图表可在本目录副本执行下行，无需定位资产。

    python3 plot.py
