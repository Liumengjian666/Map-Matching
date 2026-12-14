# 复核与复现

研究分支 research/m3-representative，工作树 /home/jian/m3_rep_ws，起点 0cabbf8dd72974950a04aecaa540fccec0564e07。远端预注册 b813f8611fcf4062d3d919b4e4dc1d3079ed54a7，代码 285e5968565628d61d1af3057bd980cdfd2d0167，实测归档 228329541669ba68e957916c59c4c66fd86152f5。分支含前置脚本。仅复核归档表时在副本根目录运行下行，重算 results.json。

    python3 docs/m3_rep/verdict.py

原始复现依赖本机现存外部资产。build.sh 列出作者库、工具链和项目路径，replay.sh 固定地图、录包、交接、IILABS 输入和线程。check.py 需要 m2_native_ws 历史F。eval.py 继承 m3_frozen_map_closure/evaluate.py 的去程变换及严格配对。仅在新独立副本的空 run 目录复现，勿覆盖原始实验。以下每行为一条命令。

    mkdir -p run
    bash docs/m3_rep/build.sh >run/build.log 2>&1
    python3 docs/m3_rep/check.py math
    bash docs/m3_rep/replay.sh fixed && python3 docs/m3_rep/check.py fixed
    bash docs/m3_rep/replay.sh smoke && python3 docs/m3_rep/check.py smoke
    bash docs/m3_rep/replay.sh main
    python3 docs/m3_rep/eval.py
    python3 docs/m3_rep/verdict.py

固定帧X走历史轨迹，额外终值不送入滤波。正式每库按A/B/C串行，OMP_NUM_THREADS=8。各臂独立递推，严禁共享评价位置或向另一臂借用点数。硬件及后台负载影响时间，不要求毫秒逐值相同。
