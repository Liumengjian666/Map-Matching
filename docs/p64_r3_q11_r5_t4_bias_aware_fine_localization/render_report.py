"""Render the paper-oriented T4 receipt from the completed result tables."""
import csv
import json
from pathlib import Path
import statistics as stat
import sys

d=Path(sys.argv[1])
def read(name):
    with (d/name).open() as f:return list(csv.DictReader(f))
def med(group,key):
    return stat.median(float(r[key]) for r in group)
def err(group):
    return 1000*stat.median(abs(float(r["signed_anchor_error_m"])) for r in group)
def rms(v):
    return sum(x*x for x in v)**.5/len(v)**.5
lines=["# T4 偏差感知高分辨率几何定位",
       "",
       "## 科研结论",
       "",
       "固定对应推导解释了为何曲率增大仍可能恶化位姿。FusionPortable 上有限重关联改善了受控扰动恢复，可靠性排序的独立收益仍须通过同预算对照。在线现在实际生成分离弱向模式并比较共同几何。正式绝对精度受真实扫描时刻、参考原点和固定坐标证据限制。"]
rows=read("CORRESPONDENCE_STABILITY_RESULTS.csv")
lines+=["","## 局部几何与估计风险","",
        "用真实高精地图、同一批 3.5 cm 源体素内的实测代表回波进行比较。第 3720 帧远距离离群点曾使全云 3.5 cm PCL 体素索引溢出，开发后将真实测距范围过滤提前，再以同一规则复跑全部表中数据。F1–F7 在每个 24 cm 源块内保留相同点数，F2 有三个固定种子。L3/L4 的可靠性权重用于同组各选择臂；变化主要来自候选对应稳定性评分和排序。偏差项未从参考真值获得。",
        "",
        "| 实验臂 | T3 已见八次中位残差 mm | T4 新帧中位残差 mm | 说明 |",
        "|---|---:|---:|---|"]
methods=[(0,0,"L0 冻结 T3 局部步进，外层统一重新关联资格"),
         (1,0,"L1 固定对应截断平方精确求解"),(2,0,"L2 完整点面有限重关联"),
         (3,0,"L3 完整可靠性加权"),(4,0,"F0 完整观测"),(4,1,"F1 普通体素"),(4,2,"F2 三种子空间配额随机"),
         (4,3,"F3 单弱向曲率"),(4,4,"F4 局部地图差异对照"),(4,5,"F5 局部差异和曲率对照"),
         (4,6,"F6 方向与对应可靠性"),(4,7,"F7 加可支持局部差异")]
old={"1500","1620","1740","3720"}
new={"2040","4215"}
for level,method,name in methods:
    input=[r for r in rows if (int(r["level"]),int(r["selection"]))==(level,method)]
    groups=[[r for r in input if r["frame"] in fs] for fs in (old,new)]
    scores=[f"{err(x):.2f}" if x else "NOT_RUN" for x in groups]
    lines.append(f"| {name} | {scores[0]} | {scores[1]} | {len(groups[0])}/{len(groups[1])} 次 |")
lines+=["","误差相对于同一粗定位锚点。失败保留初值。重关联阶段用相同源 ID 和冻结权重重算共同代价。L0/L1 包含初始及验收查询，L2 额外一次重关联，L3/L4 再加两次对应稳定性查询。F4/F5 是同目标的 C++ 局部差异对照；冻结 R4 的差异生成和采样另在同候选和相同回波规则上实际复跑。 [局部数据](CORRESPONDENCE_STABILITY_RESULTS.csv) · [冻结 R4 对照](FROZEN_R4_CANDIDATE_ABLATION.csv)",
        "", "### 偏差机制核查",""]
groups=read("BILATERAL_BLOCK_DIAGNOSTICS.csv")
for name,m in (("F0",0),("F3",3),("F6",6)):
    cur=[r for r in groups if r["frame"] in old and r["level"]=="4" and int(r["selection"])==m]
    hm=stat.median(float(r[k]) for r in cur for k in ("negative_H_per_active_mass","positive_H_per_active_mass"))
    avg=1000*stat.median(abs(float(r["bilateral_midpoint_m"])) for r in cur)
    spread=1000*stat.median(abs(float(r["final_span_m"])) for r in cur)
    pct=med(cur,"gradient_share_top_five_blocks_percent")
    lines.append(f"- {name} 的有效权重归一化曲率中位数为 {hm:.5f}。正负扰动终值中点相对粗锚偏移中位数 {avg:.2f} mm，两个终值间距中位数 {spread:.2f} mm，梯度绝对量最高五块中位占比 {pct:.1f}%。")
lines+=["","正负终值存在间距、共同观测发生变动，同时精确截断求解通过 200 个数值控制和端点测试。由此可见，局部代价位置及对应稳定性均影响恢复，单次迭代不足无法单独解释差异。粗锚缺独立误差真值，残差的系统偏差无法从这个实验中独立识别。 [块梯度诊断](BILATERAL_BLOCK_DIAGNOSTICS.csv) · [精确求解验证](EXACT_REFINEMENT_VALIDATION.txt)",
        "", "## 强方向公平性",""]
coarse=read("EQUAL_BUDGET_COARSE_RESULTS.csv")
for name,title in (("U","完整"),("V","组内体素"),("S","空间均匀随机三种子"),("R","快速 P2")):
    g=[r for r in coarse if r["method"]==name]
    passed=sum(float(r["strong_m"])<=.02 and float(r["rotation_deg"])<=.2 for r in g)
    pace=1000*stat.median(float(r["selection_s"])+float(r["optimize_s"]) for r in g)
    lines.append(f"- {title}通过 {passed}/{len(g)}，选点与五维局部优化合计中位数 {pace:.1f} ms。")
lines+=["","以上使用相同源初始化、1 m 图、空间组配额及终止条件，完整臂作为无删点参考。各消融的短程计时是在共享主机测得。在线与离线的强向判定另有同 u 全量原生代价门槛。条件路径对照实际重求一次五维解，并保留与固定强向的共同点面损失变化。 [等预算表](EQUAL_BUDGET_COARSE_RESULTS.csv) · [条件路径](CONDITIONAL_PATH_RESULTS.csv)",
         "", "## 跨模式几何",""]
pairs=read("HISTORICAL_PEAK_PAIR_REPLAY.csv")
for r in pairs:
    lines.append(f"- 第 {r['frame']} 帧在历史偏移 {float(r['offset_m']):+.2f} m 处重算条件强姿态。共同源观测 {r['common']}，可靠差异块 {r['diff_blocks']}，细结构目标比较偏向基础候选。")
lines+=["","俯视模式图的共同支撑集中在纵向长墙与间隔的横向结构。三个网格代表分别有 76.9%、63.5%、86.6% 的差异筛选点位于地图 Y 大于 22 m 的同侧墙带，对应表面投影差中位数为 34.5、45.8、75.9 mm。它们同时覆盖墙带和局部结构，独立扫描支持不足以把整个增益归因于门框、凸起或其他单一微结构。"]
lines+=["","候选搜索的规则网格做 0.50 m 模式抑制，重复局部峰归为同一模式。第 1350 帧该模式的最优粗网格代表为 −1.50 m；原 −1.85 m 上的独立复验保留。现场只用因果历史速度与预测创新确定半径。两个候选的共同激光回波都需有真实地图匹配支持；缺失保持未知。已发布物理点表记录了不同地图站位和有限观察，不存在独立正确峰标签。 [竞争覆盖](MULTI_HYPOTHESIS_COVERAGE.csv) · [实际物理差异](physical_mode_geometry.png)",
        "", "## 在真实定位链中的作用",""]
active=read("ACTIVE_LOCALIZATION_RESULTS.csv")
head=json.loads((d/"results.json").read_text())
lines.append(f"最终回放累计 {head['total_scans']} 个扫描和 {head['total_updates']} 次地图观测，同一扫描至多一次。正常路径不启用增强。G 是每帧执行成熟完整点面 ICP 的对照。各臂几何和 UKF 原始消息相同，窗口起点只复用历史位姿。")
lines+=["","| 窗口 | F 启动/提交 | 实际替代模式提交 | 同窗原生 YZ 差 RMS mm |",
        "|---|---:|---:|---:|"]
for r in active:
    if r["arm"]=="F":
        lines.append(f"| {r['window'].replace('causal_roi_','')} | {r['triggered']}/{r['admitted']} | {r['mode_submissions']} | {1000*float(r['relative_map_yz_rms_m']):.2f} |")
runtime=[r for r in read("RUNTIME_BREAKDOWN.csv") if r["arm"]=="F" and r["stage"]=="total_s" and r["subset"]=="triggered"]
if runtime:
    lines+=["", "F 触发帧的中位单帧时间为 "+" / ".join(f"{float(x['median_s']):.3f}" for x in runtime)+" s，按上表退化窗顺序。离 10 Hz 在线预算仍有差距。"]
lines+=["","第 4215 帧离线 ±2 m 剖面得到约 +1.90 m 的分离候选，窗口在线搜索最大约 1.34 m，不能覆盖该候选。第 1347 窗有两次实际分离候选评分，均保留基础模式。该结果分别记录候选覆盖和几何排序的限制。"]
lines+=["","线上分别报告局部验收、强向拒绝、回退、可比较竞争模式及实际提交。模式真实正确率和相对公开参考的绝对误差均为 NOT_RUN。各增强臂使用同一 UKF 结构和单次地图观测语义。正常窗无增强，但 Schur 检测仍增加地图查询。 [连续结果](ACTIVE_LOCALIZATION_RESULTS.csv) · [实际候选比较](ONLINE_MODE_COMPARISONS.csv) · [轨迹图](causal_trajectories.png) · [耗时明细](RUNTIME_BREAKDOWN.csv)",
        "", "## 时标、参考与工程验收","",
        "已核对同期 Ouster 首有效列时标实现、PALoc 时间与轨迹保存路径，并以真实两套 IMU 得到约 73–82 ms 的有效时差证据。两帧完整外参和时差敏感性对照实际运行。两份公开参考在原文件尺度上仍有约 107.6 mm 的纵向 RMS 差异。公开参考具体生成文件、固定图变换和真实采集的时标来源缺证，故未用这些差异确定时钟或优化定位器。",
        "",
        "ROS1 回放实际进程处理 24 帧。首帧保留 20 条前置 IMU，24 帧位姿矩阵与同模式文件式回放逐项一致。候选位置和实际几何观测产物已生成，RViz 图形界面本轮无头验收未启动。没有使用自有机器狗数据或修改稳定工程。 [数据合同](SENSOR_AND_FRAME_CONTRACT.md) · [ROS1 验收](ROS1_RECEIPT.json) · [一键运行](ROS1_REPLAY.md) · [命令](ACTUAL_COMMANDS.md)"]
(d/"REPORT.md").write_text("\n".join(lines)+"\n")
