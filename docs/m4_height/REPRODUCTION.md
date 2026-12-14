# 复现

独立工作树 /home/jian/m4_height_ws，分支 research/m4-height-control。规划 0ee4c218e280f8a0d1f782b9e842e7e2c5c16116，起点 9d50e3ee1ed8f451ccf28dcc259464d5066f029f。远端预注册 cc26fdac、生成及运行 03dc0f1c、核验 d62fdc0d、数据 d9e766f8。原外部依赖、去程参考共框、交接、原始录包、冻结地图路径见 build.sh、replay.sh 及[上轮复现合同](../m4_split/REPRODUCTION.md)。历史臂取 ../m4_split/TRAJECTORIES.csv.gz 和 RUNTIME_RESULTS.csv。仅在保有这些资产的全新独立副本中从根目录按行运行，每步失败即停止。X是取六帧同状态的历史F观察回放，T是唯一新臂，八线程，严格串行。

    mkdir run
    bash docs/m4_height/build.sh >run/build.log 2>&1
    bash docs/m4_height/replay.sh fixed && python3 docs/m4_height/verify.py fixed
    bash docs/m4_height/replay.sh smoke && python3 docs/m4_height/verify.py smoke
    bash docs/m4_height/replay.sh main && python3 docs/m4_height/verify.py main
    python3 docs/m4_height/eval.py

原始联合试探及进程记录见 LOGS.txt.gz，正式轨迹中x/y/z为滤波输出，fit_x等为联合匹配终点，首次回退无联合字段。EXPERIMENT_RESULTS.csv的平均、中位、95分位及最大为三维位置误差，轴向指标独立。无后验对齐或参考重置。
