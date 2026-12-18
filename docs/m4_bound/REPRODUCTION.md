# 复现与回读
独立工作树 /home/jian/m4_71_theory_ws，分支 research/m4-bounded-support，起点471e0fb539156ec160a73a581f5aa4ad653bc869。远程预注册20034ba44、初版4fff2c45d、工程修复46c75bc4c、离线读取核对2e677031b、结果313f41b3b。对应本地96d749f94、569068646、f288225e5、482d8c943、f9327f347。输入版本和外部依赖见[原复现合同](../m4_keep/REPRODUCTION.md)，需同机本地完整资产及原清零库。运行器SHA256为1650c4823d17e467723bd7d42dd1a4ff95598280c8d4e21a7928d35ff1b708c1。只复核已存结果，在干净副本根目录执行

    tar xzf docs/m4_bound/logs.tgz
    python3 -B docs/m4_bound/check.py fixed
    python3 -B docs/m4_bound/gate.py
    python3 -B docs/m4_bound/check.py smoke
    python3 -B docs/m4_bound/evaluate.py
    (cd docs/m4_bound && python3 -B verdict.py)

完全重现实验仅在另一无run目录副本根目录。不得覆盖历史实验。固定驱动200帧中只在原六帧额外求解，不提交影子终值。试探明细只写固定帧。若固定或工程检查未过立即停止。

    (cd /home/jian/m4_split_ws && sha256sum -c -) < docs/m4_keep/inputs.sha256
    mkdir run
    g++ -std=c++17 docs/m4_bound/unit.cpp -o run/unit && run/unit
    bash docs/m4_bound/build.sh
    bash docs/m4_bound/replay.sh fixed
    python3 -B docs/m4_bound/check.py fixed && python3 -B docs/m4_bound/gate.py && test -f run/fixed.pass
    bash docs/m4_bound/replay.sh smoke && python3 -B docs/m4_bound/check.py smoke
    bash docs/m4_bound/replay.sh main
    python3 -B docs/m4_bound/evaluate.py
    (cd docs/m4_bound && python3 -B verdict.py)
