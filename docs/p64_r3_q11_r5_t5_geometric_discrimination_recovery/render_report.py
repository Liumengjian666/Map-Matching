"""Render the T5 audit from actual results and retained negative cases."""
import csv
import json
from pathlib import Path
import statistics as st
import sys

d=Path(sys.argv[1])
def read(n):
    with (d/n).open() as f:return list(csv.DictReader(f))
result=json.loads((d/"results.json").read_text())
rec=read("CONTROLLED_RECOVERY_RESULTS.csv")
active=read("ACTIVE_LOCALIZATION_RESULTS.csv")
coverage=read("CANDIDATE_COVERAGE_RESULTS.csv")
selection=read("DISCRIMINATIVE_SELECTION_ABLATION.csv")
geom=read("MULTIRESOLUTION_GEOMETRY_RESULTS.csv")
runtime=read("RUNTIME_BREAKDOWN.csv")
pairs=read("MODE_ADMISSION_RESULTS.csv")
lines=["# T5 有限几何判别与连续弱向恢复","",
       "## 科研结论","",
       "共享状态开发回放证明多候选搜索可以恢复特定米级错误。两段持出中原生和成熟对照也恢复，尚未观察到几何判别或裕度选点的独立连续收益。共同波束的分辨率对照中，更密的地图没有系统性降低局部恢复误差。正式参考合同仍开放。",
       "",
       "## 候选覆盖与物理判别",""]
case=[r for r in coverage if r["frame"]=="4215"]
for r in case:
    lines.append(f"- {r['policy']} 搜索半径 {float(r['search_radius_m']):.2f} m、UKF 预测弱向标准差 {float(r['sigma_m']):.3f} m。针对历史 +1.90 m 的结果为 {r['failure']}。")
lines+=["","在第 4215 帧，±2.2 m 已覆盖目标区域。0.20 m 槽中的粗剖面呈缓变，在 0.05 m 窗口加密后，+1.85 m 的稀疏目标奖励约为基础 93.9%，存在局部极值。该峰并未被原生 90% 奖励阈值淘汰。完整点集在相同位置也有弱峰，限制来自步长与条件曲面形状，不能归因于单一采样策略。有限加密是开发诊断，主连续对照保持原设。 [覆盖](CANDIDATE_COVERAGE_RESULTS.csv) · [密采样](DENSE_PEAK_DIAGNOSTICS.csv) · [有限修补](BOUNDED_DENSIFICATION_RESULTS.csv)",
       "", "通过六种理论控制检查共同平面、凸起、重复门框、噪声、无可辨信息与地图空缺。数据上的预测由局部拟合、入射角及实测切面支撑约束。尚未获得全射线路径可见性证书，实际误差裕度只作排序。当前只有 Leica 合并扫描可用，分站级几何真实性未独立核实。 [理论](THEORETICAL_DERIVATION.md) · [数值控制](NUMERICAL_CONTROLS.csv)",
       "",
       "| 分辨率 | 每帧共同合法波束中位数 | 共同交集的二侧局部剩余误差中位数 mm |",
       "|---|---:|---:|"]
for layer in ("NDT_TARGET_POINT_SUPPORT","10CM","35MM","RAW"):
    groups=[r for r in geom if r["map"]==layer]
    if not groups:continue
    own=[int(r["common"]) for r in groups if r["geometry_pool"]=="NATIVE_COMMON"]
    common=[float(r[k]) for r in groups if r["geometry_pool"]=="ALL_RESOLUTION_INTERSECTION" for k in ("finite_recovery_a_mm","finite_recovery_b_mm")]
    lines.append(f"| {layer} | {st.median(own):.0f} | {st.median(common):.2f} |")
lines+=["","共同交集的局部一维恢复使用相同真实波束。所有层共享原生 NDT 姿态和对比候选，独立标明各层可合法建立的支撑。默认模式的毫米级结果仍与表面拟合邻域和邻居数上限相关。另以相同 0.24 m 半径且取消邻居上限检查 1350、4215 的分辨率敏感性。合并图原始点密度不能代替分站支撑。主要贡献块反映墙带和局部几何的混合观测。 [原始数据](MULTIRESOLUTION_GEOMETRY_RESULTS.csv) · [相同半径控制](MATCHED_RADIUS_GEOMETRY_RESULTS.csv) · [物理几何](physical_candidate_evidence.png)",
        ""]
for method in ("F0","F1","F2","F3","F4","F5"):
    v=[r for r in selection if r["map"]=="35MM" and r["method"]==method]
    if not v:continue
    decisive=sum(int(r["decisive"]) for r in v)
    lines.append(f"- {method} 的 3.5 cm 对照达成 {decisive}/{len(v)} 次满足共同证据、方向一致和去最高贡献组要求的候选分差。此数表示分差成立，缺少真值正确率。")
lines+=["","F1 至 F5 的块内保留预算相同。F2 使用三个固定种子。F4 是共同波束表面坐标中复现的 T4 相容差值对照，G 是保留的完整 T4 在线实现。F5 经验裕度目前应按同窗实际恢复和错误提交对照判断。 [选点消融](DISCRIMINATIVE_SELECTION_ABLATION.csv) · [结构支撑](PHYSICAL_STRUCTURE_SUPPORT.csv)",
        "",
        "## 连续弱向恢复",
        "",
        f"初值与状态注入、两个 60 帧持出窗、正常对照及补偿前后对照共运行 {result['runs']} 组真实 LiDAR＋IMU 回放，累计 {result['scanned']} 个扫描和 {result['updates']} 次地图观测。每扫描至多一次。所有扰动在前 12 帧之后分叉，同一窗口注入前 UKF 均值和完整协方差哈希一致。 [+/- 注入记录](INJECTION_STATE_RECEIPT.csv)",
        "",
        "| 窗口与扰动 | A 原生 | B ICP | C 粗精 | D 搜索 | E 几何 | F 裕度 | G T4 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
for window in ("dev1347","test1910","test2420"):
    for protocol in ("STATE_1.9","STATE_0.1","STATE_-1.9","OPTIMIZER_1.9"):
        group={r["arm"]:r for r in rec if r["window"]==window and r["protocol"]==protocol}
        if not group:continue
        def entry(name):
            row=group.get(name)
            if not row:return "未运行"
            if row["recovery_frames_from_injection"]=="":return f"未恢复 ({float(row['final_weak_error_m'])*1000:.0f} mm)"
            return f"{row['recovery_frames_from_injection']} 帧"
        lines.append("| "+window+" "+protocol+" | "+" | ".join(entry(arm) for arm in "ABCDEFG")+" |")
eligible=[r for r in active if r["arm"]=="F"]
lines+=["",
        f"F 累计提交 {sum(int(r['switched']) for r in eligible)} 次跨模式位置。正常窗增强触发 {sum(int(r['triggered']) for r in eligible if r['window']=='normal')} 次。全程区分局部修正、跨模式提案、回退和实际提交。模式仲裁对所有竞争模式比较，最终位姿重新评分和同弱位移的全量条件强解检查。状态注入修改位置均值，初值注入只移动一次 NDT seed。表中 0 帧表示第一注入帧已进入阈值且随后连续五帧保持。",
        "", f"实际事件中 ALREADY_CONVERGED 进入验收 {sum(r.get('status')=='ALREADY_CONVERGED' for r in pairs)} 次。该机制允许合格模式收敛后直接验证，运行记录仍分别保留几何拒绝与强向拒绝。 [恢复表](CONTROLLED_RECOVERY_RESULTS.csv) · [在线验收](MODE_ADMISSION_RESULTS.csv) · [轨迹](causal_recovery.png)",
        "", "## 运行成本与评价合同",""]
for window in ("dev1347","test1910","test2420"):
    r=next((q for q in runtime if q["window"]==window and q["arm"]=="F" and q["protocol"]=="STATE_1.9" and q["stage"]=="end_to_end_s"),None)
    if r:
        lines.append(f"- {window} 的 F 米级注入端到端中位数 {float(r['median_s']):.2f} s，P95 {float(r['p95_s']):.2f} s，最大 {float(r['max_s']):.2f} s。包含真实候选和全部最终检查。")
lines+=["","边界扩展复用原条件槽，最终比较缓存未移动候选的几何预测。同开发事件的缓存对照位姿矩阵逐项一致，几何阶段由 0.349/0.404 s 降至 0.226/0.222 s。该计时在共享主机测得。端到端仍超过 10 Hz 预算。采集时钟、参考原点及固定图变换只有条件性证据。所有参考解释均保留在独立敏感性结果中。24 帧 Ouster 动作补偿含真实射线起点和标定杆臂。两段主要持出窗仍沿用原始扫描协议。在补偿侧与原始侧的 A–G 公平对照中，原生相对两侧轨迹的 X 差 RMS 为 51.5 mm，结果仅表征时标和运动处理敏感性。",
        "",
        "ROS1 实际处理 24 帧公开回放并提交一次地图观测。文件式重算与 ROS1 的 24 个实际矩阵逐项一致。图形 RViz 仅交付配置。自有机器狗数据未使用，稳定工程未改动。 [同输入运行时间](RUNTIME_BREAKDOWN.csv) · [重复预测缓存](CACHE_EQUIVALENCE_AND_RUNTIME.csv) · [评价合同](SENSOR_AND_FRAME_CONTRACT.md) · [ROS1 验收](ROS1_REPLAY_RECEIPT.json) · [复现](ACTUAL_COMMANDS.md)"]
(d/"REPORT.md").write_text("\n".join(lines)+"\n")
