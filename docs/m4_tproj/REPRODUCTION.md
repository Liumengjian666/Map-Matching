# 本机复现
在独立新副本，从项目根目录逐行执行。保留历史工作区，外部依赖按第70、71、77节及M2-R2还原，主要为 /home/jian/m4_tangent_ws、m3_tangent_rt_ws、m4_keep_ws、m4_handoff_ws、m2_native_ws、m4_deskew_ws、shield1_mechanism_ws。Boreas RT冻结图直接读第77节快照，未重建。首次构建遗漏生成头搜索路径，已在build.sh加入，未产生轨迹或修改数值实现。

    cd docs/m4_tproj
    mkdir -p ../../run/build
    sha256sum -c DEPENDENCIES.sha256
    bash build.sh
    source ../m3_tangent_rt/config.sh
    set -o pipefail
    g++ -I. -I"$b" unit.cpp "${opts[@]}" -o "$b/unit" && "$b/unit" | tee UNIT.txt
    python3 -Bu execute.py fixed short | tee RUN.log
    python3 -B score.py short
    python3 -Bu execute.py full | tee FULL.log
    python3 -B score.py full
    python3 -B archive.py

full受results.json准入限制。运行器只顺序执行新候选，Shield由历史完整交接开始。固定状态为了重建原选点和运动历史，前200帧仅由历史F驱动，六次影子解不反馈，逐帧核查历史后验、选择数、有效数、更新及探针有序点号对应坐标摘要。双洞固定由第77节同一H0c历史驱动，六帧核对摘要和有效数。正式输出目录里的F.csv与H0c命令参数沿用历史接口名，实际接入新臂P。对照全取历史压缩表。连续正式轨迹各从共同状态起跑，未用固定帧预测、参考重置或事后对齐。

score.py 只离线用原参考。Shield去程固定变换，轴向>2米持续≥2秒，配对断开阈值0.65秒，10米参考路程相对误差容差0.5米。双洞精确配对，三维>0.5米持续≥1秒，间隙>0.2秒断开，1秒相对位移用各自姿态转回局部系，时差容差60毫秒。短窗不越界取未来配对。各自核心包含补偿、资格、匹配和滤波，双洞扣除扫描载入，Shield继承原口径。历史跨批，资源表的进程吞吐含启动，分组行重复同一全程吞吐和峰值。压缩轨迹、事件、日志、矩阵及对照曲线见short和full。没有硬件实时验收。
