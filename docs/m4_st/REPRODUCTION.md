# 独立工作区内复现
保留第78节依赖及其全部历史文件。先进入研究分支的新副本根目录，按行执行。不得将旧run目录当成新实验。时间对比沿用历史跨批限制。新臂名为S，F与Off取历史。只有固定检查及短窗准入通过才进入全程。

    cd docs/m4_st
    mkdir -p ../../run/build
    sha256sum -c ../m4_tproj/DEPENDENCIES.sha256
    bash build.sh
    source ../m3_tangent_rt/config.sh
    set -o pipefail
    g++ -I. -I"$b" unit.cpp "${opts[@]}" -o "$b/unit" && "$b/unit" | tee UNIT.txt
    python3 -Bu execute.py fixed | tee FIXED.log
    python3 -Bu check.py fixed | tee MULTI.log
    python3 -Bu execute.py short | tee SHORT.log
    python3 -B score.py short
    python3 -Bu execute.py full | tee FULL.log
    python3 -B score.py full
    python3 -B check.py full
    python3 -B archive.py

只读复查时直接使用短窗和全程压缩表，无需重新运行配准。首次多向之前的等价包括姿态、位置、初始支持、修正点数、输入选择数和更新决定，具体字段见check.py。所有事件及相对误差口径见上阶段复现文件。运行日志含峰值内存和进程总时间，实际离线吞吐不代表实时。

运行下列命令生成历史P对照和图。灰线只标历史P多向时刻，不用于选段评分。

    python3 -B compare.py

    python3 -B feedback.py
