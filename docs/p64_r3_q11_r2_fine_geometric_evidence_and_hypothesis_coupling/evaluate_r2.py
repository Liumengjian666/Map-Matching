"""Read references after matching and score actual UKF outputs."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from fine import PRIOR, pcd, read_pcd, rows, write, vector, transform
from assets import Q10, Q10B, R1, HOME, matrix, public_cases
from evaluate import reference, metrics
from run import digest

sys.path.insert(0,str(Q10/"docs/p64_r3_q10_a_r1_complete_hilti"))
from reference_checks import read_reference, poses, interpolate

sys.path.insert(0,str(HOME/"p64_r3_q9_ws/docs/p64_r2_q1_candidate_search"))
from prepare_inputs import read_omni_reference, interpolate as omni


def matrix_from(r,key):
    return np.array([[float(r[f"{key}{i}{j}"]) for j in range(4)] for i in range(4)])


def evaluate_causal(run, out):
    t, g=read_reference(Q10/"run/assets/exp18_corridor_lower_gallery_2_imu.txt")
    g=poses(g)
    ext=np.array(json.loads((R1/"qualified/input_full/input_summary.json").read_text())["T_I_L"])
    W=rows(run/"W1_B"/"trajectory.csv")
    tm, pg=read_omni_reference(max(int(r["stamp_ns"]) for r in W))
    comparisons, trajectory, fine, events, modes = [], [], [], [], []
    for case,prefix,ref in [("Hilti_exp18","causal",lambda n: (lambda p: None if p is None else p@ext)(interpolate(t,g,n))),
                            ("IILABS_W1_controlled","W1",lambda n: omni(tm,pg,n,True))]:
        for arm in ("B","R2_NATIVE","R2_FINE"):
            root=run/f"{prefix}_{arm}"
            track=rows(root/"trajectory.csv")
            ev=rows(root/"r2_events.csv")
            decisions={int(r["frame"]):r for r in ev}
            estimates={}
            errors=[]
            for i,r in enumerate(track):
                stamp=int(r["stamp_ns"])
                p=matrix_from(r,"state")
                q=ref(stamp)
                row=dict(case=case,arm=arm,frame=i,stamp_ns=stamp,estimate=vector(p),reference=vector(q) if q is not None else "",
                         map_updates=int(r["updates"]),total_s=float(r["total_s"]),
                         decision=decisions.get(i,{}).get("actual","NATIVE"))
                if q is not None:
                    dp=np.linalg.norm(p[:3,3]-q[:3,3])
                    dr=np.rad2deg(Rotation.from_matrix(q[:3,:3].T@p[:3,:3]).magnitude())
                    errors.append([dp,dr])
                    row.update(position_error_m=dp,rotation_error_deg=dr)
                    estimates[i]=(p,q)
                trajectory.append(row)
            rpe=[]
            for i,(p0,q0) in estimates.items():
                if i+10 in estimates:
                    p1,q1=estimates[i+10]
                    rd=np.linalg.solve(np.linalg.solve(q0,q1),np.linalg.solve(p0,p1))
                    rpe.append(np.linalg.norm(rd[:3,3]))
            ee=np.array(errors)
            assert len(ee)>0 and max(int(r["updates"]) for r in track)==1
            secs=[float(r["total_s"]) for r in track]
            wall_log=(run/f"{prefix}_{arm}.log").read_text()
            rss=next((int(line.split(":")[-1]) for line in wall_log.splitlines() if "Maximum resident" in line),0)
            comparisons.append(dict(case=case,arm=arm,frames=len(track),reference_frames=len(errors),
                  pose_rmse_m=np.sqrt(np.mean(ee[:,0]**2)),rotation_rmse_deg=np.sqrt(np.mean(ee[:,1]**2)),
                  p95_position_m=np.percentile(ee[:,0],95),rpe10_rmse_m=np.sqrt(np.mean(np.square(rpe))),
                  subspace_updates=sum(r["actual"]=="R2_SUBSPACE" for r in ev),
                  fine_updates=sum(r["actual"]=="R2_FINE" for r in ev),
                  total_updates=sum(int(r["updates"]) for r in track),max_updates_per_frame=1,
                  frame_p95_s=np.percentile(secs,95),frame_max_s=max(secs),peak_kib=rss))
            for r in ev:
                idx=int(r["frame"])
                events.append(dict(case=case,arm=arm,**r))
                folder=root/f"r2_{idx}"
                g0=ref(int(track[idx]["stamp_ns"]))
                if (folder/"slots.tsv").exists():
                    bank=np.loadtxt(folder/"slots.tsv",ndmin=2)
                    for j,x in enumerate(bank):
                        pose=x[4:].reshape(4,4)
                        v=dict(case=case,arm=arm,frame=idx,index=j,mode=int(x[0]),weak_slot=x[1],
                               native_reward=x[2],support=int(x[3]),pose=vector(pose))
                        if g0 is not None:
                            v.update(position_error_m=np.linalg.norm(pose[:3,3]-g0[:3,3]),
                                     rotation_error_deg=np.rad2deg(Rotation.from_matrix(g0[:3,:3].T@pose[:3,:3]).magnitude()))
                        modes.append(v)
                if (folder/"fine_ranking.csv").exists():
                    for w in rows(folder/"fine_ranking.csv"):
                        w0=matrix(w["pose"])
                        if g0 is not None:
                            w.update(position_error_m=np.linalg.norm(w0[:3,3]-g0[:3,3]),
                                     rotation_error_deg=np.rad2deg(Rotation.from_matrix(g0[:3,:3].T@w0[:3,:3]).magnitude()))
                        fine.append(dict(case=case,frame=idx,**w))
    write(out/"ACTIVE_LOCALIZATION_RESULTS.csv",comparisons)
    write(out/"CAUSAL_TRAJECTORIES.csv",trajectory)
    write(out/"INTERVENTIONS.csv",events)
    write(out/"CAUSAL_FINE_RANKING.csv",fine)
    write(out/"HYPOTHESIS_MODES.csv",modes)
    return comparisons, trajectory


def evaluate_fixed(run,out):
    fixed=run/"fixed"
    seal=json.loads((fixed/"seal.json").read_text())
    assert all(digest(fixed/p)==h for p,h in seal.items())
    cfg=json.loads((PRIOR/"protocol.json").read_text())
    gt=reference(cfg)
    base=Path("/home/jian/p64_r3_q11_ws/run/q11")
    orig=rows(base/"eval/REDUNDANCY_SUPPRESSION_RESULTS.csv")
    ranking=[]
    for c in public_cases(cfg):
        folder=fixed/c.name
        axis=np.loadtxt(folder/"axis.tsv")
        slots=np.loadtxt(folder/"slots.tsv",ndmin=2)
        for v in rows(folder/"fine_ranking.csv"):
            initial=metrics(slots[int(v["index"]),4:].reshape(4,4),gt[c.name],axis,c.origin,cfg)
            op=metrics(matrix(v["pose"]),gt[c.name],axis,c.origin,cfg)
            ranking.append(dict(case=c.name,**v,**op,initial_slot_correct=initial["correct"],
                                initial_slot_weak_m=initial["weak_translation_m"]))
    write(out/"FIXED_FINE_RANKING.csv",ranking)
    ablated=[]
    for method in ("FULL","VOXEL","SPACE_RANDOM","WEAK","MODE_DIFF"):
        x=[r for r in ranking if r["case"].startswith("W") and r["arm"]==method and r["rank"]=="1"]
        if x:
            chosen=[r for r in x if r["selected"]=="True"]
            ablated.append(dict(arm=method,n=len(x),top1=sum(q["correct"] for q in x),accepted=len(chosen),
                                accepted_correct=sum(q["correct"] for q in chosen),
                                initial_slot_weak_mm=1000*np.sqrt(np.mean([float(r["initial_slot_weak_m"])**2 for r in x])),
                                candidate_output_weak_mm=1000*np.sqrt(np.mean([float(r["weak_translation_m"])**2 for r in x])),
                                evaluation="R2_POSITIVE_SCORES_BEFORE_OR_WITH_MODE_ADMISSION"))
    for label in ("B0","FULL_PLANE","B1","B2","B3"):
        x=[r for r in orig if r["case"].startswith("W") and r["arm"]==label and r["status"]=="EVALUATED"]
        ablated.append(dict(arm=label,n=len(x),top1=sum(r["top_1_correct"]=="True" for r in x),
                            candidate_output_weak_mm=1000*np.sqrt(np.mean([float(r["weak_translation_m"])**2 for r in x])),
                            evaluation="Q11_FROZEN_COMPARATOR"))
    write(out/"REDUNDANCY_ABLATION.csv",ablated)
    write(out/"STRUCTURE_EXTRACTION.csv",rows(fixed/"fixed_summary.csv"))
    return ablated


def figure(out,track):
    fig, axes=plt.subplots(1,2,figsize=(12,5),constrained_layout=True)
    for ax,case in zip(axes,("Hilti_exp18","IILABS_W1_controlled")):
        for label,color in (("B","tab:gray"),("R2_NATIVE","tab:blue"),("R2_FINE","tab:orange")):
            t=[r for r in track if r["case"]==case and r["arm"]==label]
            xy=np.array([matrix(r["estimate"])[:3,3] for r in t])
            ax.plot(xy[:,0],xy[:,1],label=label,color=color)
            if label=="B":
                ref=np.array([matrix(r["reference"])[:3,3] for r in t if r["reference"]])
                ax.plot(ref[:,0],ref[:,1],label="Reference",color="tab:green",alpha=.7)
        ax.set(title=case,xlabel="Map X (m)",ylabel="Map Y (m)",aspect="equal")
        ax.legend(fontsize=8)
    fig.savefig(out/"causal_trajectories.png",dpi=125)
    plt.close(fig)


def main(run,out):
    c,track=evaluate_causal(run,out)
    fixed=evaluate_fixed(run,out)
    figure(out,track)
    (out/"results.json").write_text(json.dumps(dict(continuous=c,fixed=fixed),indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    main(a.run,a.out)
