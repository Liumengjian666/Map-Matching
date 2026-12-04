"""Archive finite public-scene results, retaining failed attempts and fallbacks."""
import argparse
import csv
import gzip
import hashlib
import io
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

def records(path):
    if not path.is_file():return []
    with path.open() as f:return list(csv.DictReader(f))

def write(path,rows):
    with path.open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader();writer.writerows(rows)

def pose(row,name):
    return np.array([float(row[f"{name}{i}{j}"]) for i in range(4) for j in range(4)]).reshape(4,4)

p=argparse.ArgumentParser(description=__doc__)
p.add_argument("run",type=Path)
p.add_argument("out",type=Path)
a=p.parse_args()
probe=a.run/"probes_final"
def merged(suffix):
    return [r for f in sorted(probe.glob(f"*_{suffix}.csv")) if f.name.split("_",1)[-1]==suffix+".csv" for r in records(f)]

local=merged("local")
stability=[]
ablation=[]
failure=[]
for r in local:
    x={**r,"protocol":"SAME_MODE_RELATIVE_COARSE_ANCHOR"}
    stability.append(x)
    if r["level"]=="4":ablation.append(x)
    else:failure.append(x)
write(a.out/"FINE_GEOMETRY_FAILURE_ANALYSIS.csv",failure)
write(a.out/"CORRESPONDENCE_STABILITY_RESULTS.csv",stability)
write(a.out/"RELIABILITY_SELECTION_ABLATION.csv",ablation)
coarse=merged("coarse")
write(a.out/"EQUAL_BUDGET_COARSE_RESULTS.csv",coarse)
guard=merged("guard")
write(a.out/"STRONG_WEAK_REFINEMENT_RESULTS.csv",guard)
write(a.out/"CONDITIONAL_PATH_RESULTS.csv",merged("path"))
write(a.out/"CROSS_MODE_DISCRIMINATION_RESULTS.csv",merged("cross"))
write(a.out/"MULTI_HYPOTHESIS_COVERAGE.csv",merged("bank"))
viz=merged("viz")
if viz:write(a.out/"PHYSICAL_SUPPORT_POINT_PAIRS.csv",viz)
mode_geom=merged("mode_viz")
if mode_geom:write(a.out/"PHYSICAL_MODE_GEOMETRY.csv",mode_geom)
block_dir=a.out/"block_gradients"
block_dir.mkdir(exist_ok=True)
for path in sorted(probe.glob("*_blocks.csv")):
    data=records(path)
    for sign in ("-0.1","0.1"):
        subset=[r for r in data if r["perturb_m"]==sign]
        if not subset:continue
        f=block_dir/(path.name.split("_")[0]+("_negative" if sign.startswith("-") else "_positive")+".csv.gz")
        with f.open("wb") as dst:
            with gzip.GzipFile(fileobj=dst,mode="wb",mtime=0) as compressed:
                with io.TextIOWrapper(compressed) as text:
                    writer=csv.DictWriter(text,fieldnames=list(subset[0]),lineterminator="\n")
                    writer.writeheader();writer.writerows(subset)
frozen=merged("r4_pair")
if frozen:write(a.out/"FROZEN_R4_CANDIDATE_ABLATION.csv",frozen)

active=[];timings=[];trajectories=[];events_all=[];online_grid=[];online_cross=[]
for window in sorted(a.run.glob("causal_roi_*")):
    base=records(window/"A"/"trajectory.csv")
    if not base:continue
    for arm in "ABCDEFG":
        trajectory=records(window/arm/"trajectory.csv")
        receipt=window/f"{arm}.json"
        if not receipt.is_file() or not trajectory:continue
        receipt_data=json.loads(receipt.read_text())
        if len(trajectory)!=len(base) or receipt_data["exit"]!=0:continue
        assert all(r["stamp_ns"]==s["stamp_ns"] for r,s in zip(trajectory,base))
        assert max(int(r["updates"]) for r in trajectory)<=1
        events=records(window/arm/"t4_events.csv")
        tail=records(window/arm/"t4_filter_tail.csv")
        if not tail and window.name in ("causal_roi_1347","causal_roi_1467"):
            timed=a.run/("timed_"+window.name.split("_")[-1])/arm
            tail=records(timed/"t4_filter_tail.csv")
            matched=records(timed/"trajectory.csv")
            if len(matched)!=len(trajectory) or any(not np.array_equal(pose(x,"state"),pose(y,"state")) for x,y in zip(matched,trajectory)):
                tail=[]
        tail={int(r["frame"]):float(r["backend_tail_s"]) for r in tail}

        for row in trajectory:trajectories.append(dict(window=window.name,arm=arm,**row))
        for r in events:events_all.append(dict(window=window.name,arm=arm,**r))
        candidates=records(window/arm/"t4_candidates.csv")
        for r in candidates:online_grid.append(dict(window=window.name,arm=arm,**r))
        radii={}
        for r in candidates:
            radii[r["frame"]]=max(radii.get(r["frame"],0.),abs(float(r["u_m"])))
        for r in records(window/arm/"t4_comparison.csv"):online_cross.append(dict(window=window.name,arm=arm,**r))
        u=np.array([pose(r,"state") for r in trajectory])
        v=np.array([pose(r,"state") for r in base])
        delta=u[:,:3,3]-v[:,:3,3]
        deg=Rotation.from_matrix(np.transpose(v[:,:3,:3],(0,2,1))@u[:,:3,:3]).magnitude()*180/np.pi
        changed=sum(float(r["total_s"])>0 for r in trajectory)
        def total(field):
            return sum(int(r[field]) for r in events)
        active.append(dict(window=window.name,arm=arm,scans=len(u),map_updates=sum(int(r["updates"]) for r in trajectory),
                           triggered=total("trigger"),admitted=total("admitted"),fallbacks=sum(int(r["trigger"]) and not int(r["admitted"]) for r in events),
                           local_gate_pass=total("local_pass"),strong_gate_pass=total("guard"),mode_proposals=total("switched"),
                           mode_submissions=total("submitted_switch"),total_candidate_slots=total("candidates"),
                           alternative_modes=sum(max(0,int(r["modes"])-1) for r in events),timed_scans=changed,
                           median_bank_radius_m=np.median(list(radii.values())) if radii else "",
                           largest_bank_radius_m=max(radii.values()) if radii else "",
                           relative_map_x_rms_m=np.sqrt(np.mean(delta[:,0]**2)),
                           relative_map_yz_rms_m=np.sqrt(np.mean((delta[:,1:]**2).sum(1))),relative_rotation_rms_deg=np.sqrt(np.mean(deg**2)),
                           absolute_ape="NOT_RUN_TIME_ORIGIN_CONTRACT",reference_rpe="NOT_RUN_TIME_ORIGIN_CONTRACT"))
        outside=max(0.,receipt_data["whole_runner_s"]-sum(float(r["total_s"]) for r in trajectory))
        timings.append(dict(window=window.name,arm=arm,subset="whole_process",stage="outside_per_frame_including_cold_load",count=1,
                            first_s=outside,median_s=outside,p95_s=outside,max_s=outside))
        for mask,check in (("all",lambda r:True),("triggered",lambda r:r["trigger"]=="1")):
            ev=[r for r in events if check(r)]
            if mask=="triggered" and not ev:continue
            indexes=[int(r["frame"]) for r in ev] if mask=="triggered" else list(range(len(trajectory)))
            for metric in ("normal_s","total_s","detect_s","selection_s","profile_s","bank_s","compare_s","fine_s","guard_s","backend_tail_s"):
                if metric=="backend_tail_s":
                    vals=[tail[i] for i in indexes if i in tail]
                else:
                    vals=[float(trajectory[i][metric]) for i in indexes] if metric in ("normal_s","total_s") else [float(r[metric]) for r in ev]
                if vals:timings.append(dict(window=window.name,arm=arm,subset=mask,stage=metric,count=len(vals),
                    first_s=vals[0],median_s=np.median(vals),p95_s=np.percentile(vals,95),max_s=max(vals)))
write(a.out/"ACTIVE_LOCALIZATION_RESULTS.csv",active)
write(a.out/"RUNTIME_BREAKDOWN.csv",timings)
write(a.out/"CONTINUOUS_DECISIONS.csv",events_all)
write(a.out/"ONLINE_CANDIDATE_BANK.csv",online_grid)
if online_cross:write(a.out/"ONLINE_MODE_COMPARISONS.csv",online_cross)
else:(a.out/"ONLINE_MODE_COMPARISONS.csv").write_text("status\nNO_COMPETITOR_PASSED_NATIVE_GATE\n")
with (a.out/"CAUSAL_TRAJECTORIES.csv.gz").open("wb") as dst:
    with gzip.GzipFile(fileobj=dst,mode="wb",mtime=0) as compressed:
        with io.TextIOWrapper(compressed) as f:
            writer=csv.DictWriter(f,fieldnames=trajectories[0],lineterminator="\n");writer.writeheader();writer.writerows(trajectories)

summary=dict(task="P64-R3-Q11-R5-T4-BIAS-AWARE-FINE-GEOMETRIC-LOCALIZATION",
             total_scans=len(trajectories),total_updates=sum(int(r["updates"]) for r in trajectories),
             coarse_checks=len(coarse),fixed_scene_frames=sorted(set(r["frame"] for r in local),key=int),
             absolute_contract="OPEN",online_comparisons=len(online_cross),active=active)
(a.out/"results.json").write_text(json.dumps(summary,indent=2,ensure_ascii=False)+"\n")
