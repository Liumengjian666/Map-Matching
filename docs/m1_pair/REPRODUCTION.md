# 复现
独立工作树 /home/jian/m1_pair_ws，research/m1-id-pairs。起点54db5fc1d，远端预注册0f43af228，代码0528c0378，工程检查e6b88a65c，实测归档c2ed2e1b5。对应本地cb9a33bc9、d69ca36bb、6c87cae93、d82ffe7a3。运行器 SHA256 33472ca2d42203a858e5488252f6fcf39e6e167bfb82263dfd3d73852b714a7a。需要原机已冻结外部数据和依赖，详见 build.sh、replay.sh、../m4_keep/REPRODUCTION.md。未附原始数据集。仅复核结果请在无run目录的干净副本根目录运行

    tar xzf docs/m1_pair/logs.tgz
    python3 -B docs/m1_pair/check.py fixed
    python3 -B docs/m1_pair/check.py smoke
    python3 -B docs/m1_pair/evaluate.py
    (cd docs/m1_pair && python3 -B details.py)

重新运行仅在另一无输出副本。先核验输入、单元及工程检查，通过后才运行正式窗口。正式A为同运行器计时分母，固定X不参与计时。

    (cd /home/jian/m4_split_ws && sha256sum -c -) < docs/m4_keep/inputs.sha256
    mkdir run
    g++ -std=c++17 -O2 docs/m1_pair/unit.cpp -o run/unit && run/unit
    bash docs/m1_pair/build.sh
    bash docs/m1_pair/replay.sh fixed && python3 -B docs/m1_pair/check.py fixed
    bash docs/m1_pair/replay.sh smoke && python3 -B docs/m1_pair/check.py smoke
    bash docs/m1_pair/replay.sh main
    python3 -B docs/m1_pair/evaluate.py
    (cd docs/m1_pair && python3 -B details.py)

单元覆盖负坐标位交织、0至5点两池全部组合各20000帧，最大经验边际偏差0.0082。check.py 核对预算、A指纹、固定终值与首帧选择摘要。门槛逐行见GATES.csv和RANDOM_CONTROL.csv。预算日志记录完整池大小、密集数、所选点编号摘要、额外耗时，固定组另存输入坐标指纹和终值。归档合并表部分摘要因空值可能浮点化，精确整数以日志包原始CSV为准。
