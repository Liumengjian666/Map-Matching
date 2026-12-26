# 第101节复现

2026-12-27，独立树 /home/jian/m4_prior_ws，research/m4-prior。起点 ebee1edb1，规划 8a99942ad。仅在空运行目录复建。保留第89节 m4_resp_ws/run/build 中的原驱动、生成源码与链接脚本，先按其 REPRODUCTION.md 的 build.sh 建立依赖，勿重跑旧完整定位。原机 m4_deskew_ws/run 及其原数据依赖不变。进入 docs/m4_prior 后每行分别执行。

    sha256sum -c ARCHIVE.sha256
    bash build.sh
    python3 -Bu run.py fixed smoke >../../run/check.log 2>&1
    python3 -Bu run.py full >../../run/serial.log 2>&1
    python3 -B score.py

固定检查原终值16元素、两臂先验和与分箱内差分，表头沿用原驱动，字段按第89节说明。全程每洞独立启动，首20帧与短窗矩阵前缀逐字节比对。若存在输出则只核验。单进程串行，OMP_NUM_THREADS=1，内核沿用原分块。A和H0c重评对照原表误差、持续时长和核心中位，容差1e−8。补偿HDL沿用第99节表。参考为已接触的同日不同走航融合参考，已知初姿。1秒相对对时间容差60毫秒。全程所有时刻保留。历史事件段仅解释。实际运行耗时不能字节复现。
