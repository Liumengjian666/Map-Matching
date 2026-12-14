# 数据和复现

工作树 /home/jian/m4_split_ws，research/m4-split，起点a6693d6e3ef79b31d28323900211cb0321ed500e。远端预注册7ebc6ecb、密集接口34f1286f、编译修复af0406cf、方向验收3df52fdf、联合实现adbe4700、结果a03e0722。实际提交以前后树和远端日志为准。仅复核已归档结果在副本根目录运行以下命令。

    python3 docs/m4_split/verdict.py

完全复现须在独立副本，保留本机既有依赖及外部冻结资产。详见 build.sh、gate.sh、replay.sh 与 [F合同](../m3_rep/REPRODUCTION.md)。不覆盖已有run目录。方向前提验收时只运行原F，固定对照的X回放使用原F主路径，另行计算不提交的终值。所有联合试验仅在方向资格通过时执行。

    mkdir run
    bash docs/m4_split/build.sh >run/build.log 2>&1
    bash docs/m4_split/gate.sh
    python3 docs/m4_split/check.py
    python3 -c "import json; assert json.load(open('docs/m4_split/gate.json'))['direction_pass']"
    bash docs/m4_split/build_joint.sh >run/joint.log 2>&1
    python3 docs/m4_split/test.py math
    bash docs/m4_split/replay.sh fixed && python3 docs/m4_split/test.py fixed
    bash docs/m4_split/replay.sh smoke && python3 docs/m4_split/test.py smoke
    bash docs/m4_split/replay.sh main
    python3 docs/m4_split/eval.py
    python3 docs/m4_split/verdict.py

每步非零退出或前提未通过立即停止。F.csv.gz、DIRECTION.csv、DENSE_H.csv.gz 为密集子集前提验收，SIX.csv 为对应六帧。FIXED.csv 为同状态匹配终值，TRAJECTORIES.csv.gz 为正式三臂逐帧输出，联合调用详情见 LOGS.txt.gz。EXPERIMENT_RESULTS.csv 中 accepted_steps 是求解接受步数，updates 才是校正次数。RUNTIME_RESULTS.csv 的进程列按进程重复，不跨窗相加。原F回退时迭代占位值−1不用于统计。核心计时在同机8线程顺序执行，记录写出及系统负载影响不可忽略。
