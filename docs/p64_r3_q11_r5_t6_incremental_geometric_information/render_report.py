"""Render the acceptance report from archived measurements."""
import argparse
import json
from pathlib import Path
from statistics import median

from collect import HELDOUT, read


def show(x):
    return f"{1000*x:.2f}" if x is not None else "NA"


def report(path):
    result=json.loads((path/"results.json").read_text())
    local=result["local_remaining_median_m_heldout"]
    selection=result["adaptive_relative_remaining_median_m_heldout"]
    info=read(path/"INCREMENTAL_GEOMETRY_INFORMATION.csv")
    rang=read(path/"RANGE_SUPPORT_ABLATION.csv")
    source=read(path/"SOURCE_RESOLUTION_ABLATION.csv")
    equiv=read(path/"CORRESPONDENCE_MECHANISM_RESULTS.csv")
    independent=read(path/"IILABS_INDEPENDENT_REFERENCE_RESULTS.csv")
    choices=read(path/"CANDIDATE_FAILURE_CLASSIFICATION.csv")
    four=sorted(HELDOUT)
    fine_info=[r for r in info if r["layer"]=="35MM" and r["pool"]=="A_SHARED" and r["range"]=="8"]
    trial=[r for r in fine_info if int(r["frame"]) in HELDOUT]
    local_table="\n".join(f"| {k} | "+" | ".join(show(v) for v in z.values())+" |" for k,z in local.items())
    arms="\n".join(f"| {k} | {show(v)} |" for k,v in selection.items())
    causal="\n".join(
        f'| {r["frame"]} | {r["alternate_kind"]} | {r["candidates"]} | '
        f'{show(float(r["closest_to_unperturbed_m"]))} | {show(float(r["native_selected_distance_to_unperturbed_m"]))} | '
        f'{r["native_proxy_class"]} |' for r in choices)
    paired="\n".join(
        f'| {r["frame"]} | {int(r["count"]):,} | {int(r["positive"]):,} | {float(r["I_delta"]):.4f} |'
        for r in fine_info)
    counted={int(r["frame"]):int(r["pair_common"]) for r in rang if r["layer"]=="35MM" and r["range"]=="8M"}
    ranges={k:sum(int(r["pair_common"])-counted[int(r["frame"])] for r in rang if r["layer"]=="35MM" and r["range"]==k)
            for k in ("15M","MAP_COVERAGE")}
    block=next(r for r in read(path/"PHYSICAL_STRUCTURE_LOSS_TRACE.csv")
               if r["frame"]=="1350" and r["block"]=="2" and r["source"]=="RAW")
    blockcounts=[r["source_voxel_kept"] for r in read(path/"PHYSICAL_STRUCTURE_LOSS_TRACE.csv")
                 if r["frame"]=="1350" and r["block"]=="2"]
    srow=[next(r for r in source if r["frame"]=="1350" and r["layer"]=="TARGET" and r["range"]=="8M" and r["source"]==x)
          for x in ("RAW","35MM","50MM","10CM","12CM")]
    endpoints=sum(int(r["endpoint_legal"]) for r in equiv)
    visible=sum(int(r["independent_legal"]) for r in equiv)
    changed=sum(int(r["changed_prediction_gt_30mm"]) for r in equiv)
    uncert=sum(int(r["ambiguity"]) for r in equiv)
    wall=list(result["audit_seconds_per_frame"].values())
    independent_perturbed=lambda layer:median(abs(float(r["final_weak_signed_m"]))*1000 for r in independent
                 if r["layer"]==layer and float(r["controlled_seed_m"])!=0)
    independent_natural=lambda layer:median(abs(float(r["final_weak_signed_m"]))*1000 for r in independent
                 if r["layer"]==layer and float(r["controlled_seed_m"])==0)
    old=path.parent/"p64_r3_q11_r5_t5_geometric_discrimination_recovery"
    gain_neg=sum(float(r["I_delta"])<0 for r in trial)
    text=f"""# T6 高分辨率地图的增量几何信息

**科研判断　细图增加了实测几何支撑。新样本的共同池没有验证 3.5 cm 地图的稳定判别增量，局部精修也没有跨参考和表达一致的改善。** 本轮完成两帧开发回归和四帧新结构实验，均用真实 FusionPortable LiDAR 回波。原生恢复候选已被排序到首位的案例属于搜索收益。T6 在线 Gate D 为 **{'REPLAY_REQUIRED' if result['gate_d'] else 'NOT_RUN_GATE_C'}**。此前 T5 真实连续结果和可执行 ROS1 回放仍可复核。 [冻结采样协议](FROZEN_PROTOCOL.md) · [T5 连续恢复](../{old.name}/CONTROLLED_RECOVERY_RESULTS.csv) · [T5 ROS1](../{old.name}/ROS1_REPLAY.md)

## Gate A　哪些观测被丢失

六个确定性数值例验证正、零、负增量。增大有限深度差可以同时增大噪声，并降低条件高斯可分离度。同一真实返回同时用于粗细层，残差相关。实测采用粗糙度和入射角形成的经验噪声尺度，并单列同一候选周围点面曲率代理。 [数学推导](THEORETICAL_DERIVATION.md) · [数值控制](NUMERICAL_CONTROLS.csv) · [配对残差协方差与经验噪声尺度](EMPIRICAL_RISK_AND_SHARED_RESIDUAL.csv)

以 1350 帧为例，原生图的两候选合法回波随 RAW、3.5、5、10、12 cm 源采样依次为 **{', '.join(r['pair_common'] for r in srow)}**。这五列沿用相同回波 ID。高差异证据块在原始扫描中有 {block['original_returns']} 条实测返回，按同序保留 {', '.join(blockcounts)} 条。未降采样时该块 A 单候选合法 {block['supported_A']} 条，双候选合法 {block['common_B']} 条，S5 判别最终选中 {block['actual_S5_selected']} 条。该区域在 Leica 合并图中有空间实点支撑，未用独立分站认证结构身份或细节尺度。六帧合计 3.5 cm 图从 8 m 扩到 15 m 只新增 {ranges['15M']} 条双候选合法回波，扩到该地图有效覆盖新增 {ranges['MAP_COVERAGE']} 条。实际地图索引包含全走廊，额外回波未通过端点、邻域、有限面片或双候选共同支撑条件。 [原始丢失](GEOMETRY_INFORMATION_LOSS.csv) · [源分辨率](SOURCE_RESOLUTION_ABLATION.csv) · [距离变化](RANGE_SUPPORT_ABLATION.csv) · [块级淘汰](PHYSICAL_STRUCTURE_LOSS_TRACE.csv)

## Gate B　公平分辨率与对应机制

物理拟合半径和邻居上限固定后仍出现不同分辨率排序。开发预检时以 0.16 m 半径和 10 cm 源池得到原生图双候选支撑为 0。已登记的 0.24 m 回归有 1,089 条，故先冻结 0.24 m 为主对照后再运行新样本。较小半径、相同半径 48 邻居、等空间支撑对照及 T5 参数移植均保留。T5 移植版仍使用本轮有限面片检查。 [开发支撑记录](PREFLIGHT_SUPPORT_BASELINE.json) · [共同物理拟合对照](MATCHED_PHYSICAL_SUPPORT_RESULTS.csv)

以原生目标对 3.5 cm 地图，8 m 共同合法原始回波上的配对信息代理见下表。新样本 {gain_neg}/{len(trial)} 帧的平均增量为负，仍有部分回波为正。各层自己的合法集合单独留存。细层独占集合既含高密度修复的真实局部支撑，也含粗层失败而无法配对的未知区域。

| 帧 | 共同回波 | 正增量回波 | 平均 ΔI |
| --- | ---: | ---: | ---: |
{paired}

从候选中的射线路径提议有限面片，再与实际测距比较。这一小规模对照有 {visible} 条独立提议合法和 {endpoints} 条端点提议合法，{uncert} 条因深度竞争标为未知，双方合法的预测中 {changed} 条相差超过 30 mm。计数按帧和地图层统计，同一回波可重复。两种局部机制不能由合并 PCD 重建经认证的第一表面。独占集合只分层抽查，不能用支撑数量替代真实新增判别能力。 [增量明细](INCREMENTAL_GEOMETRY_INFORMATION.csv) · [独占支撑](HIGH_RESOLUTION_EXCLUSIVE_SUPPORT.csv) · [对应机制](CORRESPONDENCE_MECHANISM_RESULTS.csv)

四个新样本双侧 ±100 mm 干预后，共同求解器各层剩余偏差中位数如下，单位 mm。评价目标是回到历史粗锚。点面和测距各自用相同初始回波、相同截断和一次有限重关联，两者分开记账。终点余留支撑和同点目标的改善分别报告。强向试验包括固定姿态、真实原生条件剖面和线性小范围有界正则，条件剖面是离散候选优化，保留实际姿态及横向变化。 [同求解器明细](COMMON_SOLVER_MULTIRESOLUTION_RESULTS.csv) · [强方向扰动](STRONG_ERROR_PROPAGATION.csv)

| 损失 | 原生目标 | 10 cm | 3.5 cm | 原始图 |
| --- | ---: | ---: | ---: | ---: |
{local_table}

10 cm 在两种损失上的中位数最低。第 2485 帧由 +100 mm 启动时，点面与测距仍分别向外更新 45.8 和 39.4 mm。多个试验触及 ±120 mm 约束边界。这些失败表明较低中位数与单帧稳定恢复是不同的结论。

独立 IILABS OptiTrack 参考用已曝光的三个不同采集查询块，保持固定 DIFF 地图坐标。两图相同源点、同一 24 cm 半径、同一精确截断点面优化加一次有限重关联。±100 mm 初值干预的弱投影绝对误差中位数从 15 cm 图的 **{independent_perturbed('LOW015'):.2f} mm** 变为 5.5 cm 图的 **{independent_perturbed('DENSE055'):.2f} mm**。未加扰动时为 **{independent_natural('LOW015'):.2f} mm** 和 **{independent_natural('DENSE055'):.2f} mm**。这些少量独立物理测量只支持局部核对。 [动捕对照](IILABS_INDEPENDENT_REFERENCE_RESULTS.csv) · [评价合同](SENSOR_AND_FRAME_CONTRACT.md)

## Gate C　增量选点与候选恢复

S1 用逼近目标预算的真实普通体素代表，S2 用三个冻结种子，S3 用单弱向曲率，S4 用固定空间配额的 T5 裕度，S5 按粗细层正增量跨物理组分配。各部位落在同一物理面上仍可能相关，组分配、去掉最高贡献组的分差和保留／删除点云均可查。S0 给出完整共同池，S1–S5 精确同点数。按新帧内双侧恢复误差中位数再跨帧汇总。S5 在 {len(result['adaptive_best_all_controls_heldout'])}/{len(four)} 帧优于全部列出的对照。 第 2485 帧 S5 将选中池平均增量从 −0.8355 提升到 +0.6963，单弱向方法的恢复误差仍更小。该帧的 312 个源空间格中实际省略 71 个。 [选点与判别](ADAPTIVE_BUDGET_SELECTION_RESULTS.csv) · [实际空间分配](ADAPTIVE_SPATIAL_ALLOCATION.csv)

| 方案 | 相对粗锚剩余偏差中位数，mm |
| --- | ---: |
{arms}

+1.90 m 施加于原生优化器初值，搜索在优化器输出后沿冻结 H3 检查。没有改写实际 UKF 状态。候选覆盖阈值使用距离未扰动粗锚不超过 0.20 m。B 在无单独高峰时为预定受控点。各回归实际搜索结论如下。

| 帧 | 实验对候选 B | 搜索模式数 | 最接近粗锚，mm | 原生首位剩余，mm | 分类 |
| --- | --- | ---: | ---: | ---: | --- |
{causal}

由于未观察到通过几何验收的原生误排恢复代理，T6 保留现有原生回退路径与 T5 已完成的因果重放。未扩大连续试验，未生成 T6 在线 ROS1 包，未报告 FusionPortable 绝对误差。独立参考仍不能为这些走廊竞争峰判真。源预处理、有限面片、对应切换以及参考缺口已分别留下证据，当前证据不足以认定真实微小结构不可观测。 [候选明细](CANDIDATE_FAILURE_CLASSIFICATION.csv) · [恢复状态](CONTROLLED_RECOVERY_RESULTS.csv) · [候选位姿](NATIVE_CANDIDATE_POSES.csv)

## 工程交付

离线流程从补偿点云落盘到汇总完成的时长中位数 {median(wall):.1f} s，最大 {max(wall):.1f} s，期间与解包或其他帧实验有时间重叠。各层索引、全回波查询及实际原生剖面计时单列。这次是全量离线审计，不使用该时长声称在线可部署。全分辨率扫描和逐返回点对应保留于工作区并有散列，提交附带两开发帧物理点云及六帧候选图。作者技术问题仅形成草稿。 [运行时](RUNTIME_BREAKDOWN.csv) · [高分辨率资产](FULL_RESOLUTION_ASSET_RECEIPT.csv) · [创新边界](ORIGINALITY_MATRIX.md) · [命令](ACTUAL_COMMANDS.md)

![真实粗细层物理支撑与候选位姿](physical_candidate_evidence.png)

![原生与细层目标曲线](native_and_fine_objectives.png)

![同一回波的粗细局部面片](physical_resolution_detail.png)
"""
    (path/"REPORT.md").write_text(text)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",type=Path)
    report(p.parse_args().path)
