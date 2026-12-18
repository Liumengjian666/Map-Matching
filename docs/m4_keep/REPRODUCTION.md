# 复现
工作树 /home/jian/m4_keep_ws，research/m4-weak-retain。远端起点见预注册，远端预注册 238089b6058fe21f3c6dd96273466874f1e8edb3，源码 176ef9bef2b9c05d8b47ca185e15f190692eaa11，数据 be26f2c711fb89632388ae95281ab96a59f9de57。对应本机 1c90fe131、63cc114d6、79b649dfc。提交树一致性以回读为准。需保留§57本机依赖 /home/jian/m4_split_ws 4793c6af384a041193d7d2351ae17413137d25b0 及其 build_joint.sh 已生成的源文件，编译库和数据绝对路径见 build.sh、replay.sh。不是独立数据包。仅复核在新副本仓库根运行

    tar xzf docs/m4_keep/logs.tgz
    python3 -B docs/m4_keep/evaluate.py

从头运行仅在另一无 run 输出的新副本，禁止覆盖旧输出。固定帧X中仅原F驱动状态，B/C为影子，正式试验不额外执行另一求解器。

    (cd /home/jian/m4_split_ws && sha256sum -c -) < docs/m4_keep/inputs.sha256
    bash docs/m4_keep/build.sh
    bash docs/m4_keep/replay.sh fixed
    python3 -B docs/m4_keep/check.py fixed
    bash docs/m4_keep/replay.sh smoke
    python3 -B docs/m4_keep/check.py smoke
    bash docs/m4_keep/replay.sh main
    python3 -B docs/m4_keep/evaluate.py
