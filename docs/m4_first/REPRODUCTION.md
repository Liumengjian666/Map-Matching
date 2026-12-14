# 第59节复现
独立工作树 /home/jian/m4_first_ws，research/m4-first-step。起点4463f7cb2，规划48c0d61a9。复用第58节仓库目录及外部原始资产，见 ../m4_corridor/REPRODUCTION.md。需保留 ~/m4_corridor_ws/run 中的 prefix、H1c各偏移的states、build下的driver.o、mix.o、link、bridge.h，原tracker.o与数据路径同上。构建会核对输入摘要及历史对象。只在具备依赖且无run的独立副本执行，不覆盖现有实验。逐条执行，失败停止。
    
    cd docs/m4_first
    bash build.sh
    bash test.sh > TEST.txt
    bash replay.sh
    python3 score.py
    python3 plot.py

历史H1c作为驱动参数，GUIDE_FIRST=1启用本阶段，输出Lead目录。每组607帧，8线程匹配。窗口、全部对照、严重事件及参考合同见 ../m4_corridor。PAIRED按窗口零基编号，COMPARISON含历史汇总。RECEIPTS.txt.gz保存起点状态、进程日志及时间。运行时间以实际硬件和系统负载为准。图中12段互相独立，不在窗口间连续传播。
