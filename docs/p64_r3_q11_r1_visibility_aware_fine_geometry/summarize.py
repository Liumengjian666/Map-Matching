"""Seal checked evaluations and research review artifacts."""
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

from inherited import (CONFIG, HERE, PRIOR, PARENT, Q10, R1, public_cases, rows,
                       matrix, pcd, read_pcd, digest, vector, write, transform)
from evaluate import metrics, reference
from real_replay import local_map
from strong_benchmark import setup,masks
from ray_model import State

sys.path.insert(0,str(Q10/"docs/p64_r3_q10_a_r1_complete_hilti"))
from reference_checks import read_reference, poses, interpolate


def csvfile(root,name):
    return rows(root/(name+".csv"))


def matrow(r,tag):
    return np.array([[float(r[f"{tag}{i}{j}"]) for j in range(4)] for i in range(4)])


def causal(run,ref_t,ref_poses,extrinsic):
    summary=[]
    traj=[]
    for arm,mode in (("A","B"),("H","Q10B_ICP_CONTROL")):
        base=run/f"causal_{mode}"
        d=csvfile(base,"trajectory")
        intercept=csvfile(base,"interventions")
        y=[]
        for i,r in enumerate(d):
            ns=int(r["stamp_ns"])
            t=matrow(r,"state")
            g=interpolate(ref_t,ref_poses,ns)
            traj.append(dict(arm=arm,frame=i,stamp_ns=ns,pose=vector(t),updates=r["updates"]))
            if g is not None:
                ref=g@extrinsic
                y.append([np.linalg.norm(t[:3,3]-ref[:3,3]),
                          np.degrees(Rotation.from_matrix(ref[:3,:3].T@t[:3,:3]).magnitude())])
        assert max(int(r["updates"]) for r in d)<=1
        scores=np.asarray(y)
        summary.append(dict(arm=arm,scope="EXECUTED_CAUSAL_Q11_R1_100_FRAMES",scans=len(d),evaluated=len(y),
                            position_rmse_m=np.sqrt(np.mean(scores[:,0]**2)),
                            rotation_rmse_deg=np.sqrt(np.mean(scores[:,1]**2)),
                            position_p95_m=np.percentile(scores[:,0],95),
                            position_max_m=np.max(scores[:,0]),
                            replacements=sum(r["result"]=="ICP_CONTROL" for r in intercept),
                            maps_per_scan_max=max(int(r["updates"]) for r in d)))
    for arm in "BCDEFG":
        summary.append(dict(arm=arm,scope="NOT_RUN_CONTINUOUS",reason="No qualified real visibility or structure replacement; fixed-frame diagnostics are separate"))
    return summary,traj


def comparable(row):
    return row.get("selected")=="True" or row.get("given_top")=="True"


def create_figures(run,out):
    out.mkdir(exist_ok=True)
    fig,ax=plt.subplots(1,2,figsize=(12,5),constrained_layout=True)
    real=run/"real_final"/"vis"
    h=np.load(real/"Hilti_55_beams.npz")
    index=len(h["pose"])//2
    pose=h["pose"][index]
    start=transform(h["origin"],pose)
    end=transform(h["origin"]+h["direction"]*h["range"][:,None],pose)
    control=np.loadtxt(run/"holdout/vis/C1_rays.tsv",delimiter="\t")
    s=control[:,1:4]
    e=s+control[:,4:7]*control[:,7,None]
    palette={State.UNKNOWN:"0.6",State.MATCH:"tab:green",State.CONFLICT:"tab:red",State.OCCLUDED:"tab:orange"}
    for a,s_,e_,z,title in ((ax[0],start,end,h["state"][index],"Hilti Exp18 f55 measured rays"),
                            (ax[1],s,e,control[:,8+3],"C1 held-out beams at the +0.25 m hypothesis")):
        for state in State:
            where=np.flatnonzero(z==state)
            if not len(where):
                continue
            a.scatter(e_[where,0],e_[where,1],s=3,alpha=.55,c=palette[state],label=f"{state.name} ({len(where)})")
            for idx in where[::max(1,len(where)//14)]:
                p=np.vstack((s_[idx],e_[idx]))
                a.plot(p[:,0],p[:,1],c=palette[state],alpha=.22,linewidth=.55)
        a.set(title=title,aspect="equal",xlabel="X (m)",ylabel="Y (m)")
        a.legend(fontsize=7)
    fig.savefig(out/"beam_states.png",dpi=125)
    plt.close(fig)


def main(run,out):
    cfg=json.loads((PRIOR/"protocol.json").read_text())
    cases={x.name:x for x in public_cases(cfg)}
    # Only evaluation accesses reference trajectories. Verify candidate scores first.
    real=run/"real_final"
    r=real/"CANDIDATE_RANKING_BLIND.csv"
    assert digest(r)==(real/"ranking.sha256").read_text().strip()
    old=run/"regression"/"SUPPORT_FACTORIAL_BLIND.csv"
    assert digest(old)==digest(PARENT/"support"/old.name)
    refs=reference(cfg)
    times, data=read_reference(Q10/"run/assets/exp18_corridor_lower_gallery_2_imu.txt")
    tt=poses(data)
    extr=np.array(json.loads((R1/"qualified/input_full/input_summary.json").read_text())["T_I_L"])
    traj=csvfile(R1/"qualified/replay_full/b","trajectory")
    for i in CONFIG["heldout_hilti_frames"]:
        r_=interpolate(times,tt,int(traj[i]["stamp_ns"]))
        refs[f"Hilti_{i}"]=r_@extr if r_ is not None else None
    basis={x["case"]:np.fromstring(x["axis_scaled"],sep=";") for x in csvfile(PARENT/"final","DEGENERACY_EVENT_MANIFEST")}
    def evaluate(r_):
        case=r_["case"]
        if r_.get("pose") and refs.get(case) is not None:
            t=matrix(r_["pose"])
            if case in cases:
                r_.update(metrics(t,refs[case],basis[case],cases[case].origin,cfg))
            else:
                g=refs[case]
                tr=np.linalg.norm(t[:3,3]-g[:3,3])
                rot=np.degrees(Rotation.from_matrix(g[:3,:3].T@t[:3,:3]).magnitude())
                r_.update(translation_m=tr,rotation_deg=rot,correct=tr<=.15 and rot<=5.)
        return r_

    # Baseline regressions are evaluated under their original frozen candidate list.
    structure=csvfile(run/"regression","SUPPORT_INTERSECTION_FORENSICS")
    regression=[]
    legacy_map={"F2_COMMON":"V0","F2_COMMON_SURFACE_CAPPED":"V1"}
    for rr in csvfile(run/"regression","SUPPORT_FACTORIAL_BLIND"):
        if rr["arm"] not in legacy_map or rr["rank"]!="1":
            continue
        table=dict(rr,arm=legacy_map[rr["arm"]],comparison="BYTE_IDENTICAL_Q11_ALGORITHM_REPLAY")
        ref=refs[rr["case"]]
        if rr["case"] in cases:
            evaluate(table)
        else:
            t=matrix(rr["pose"])
            table.update(weak_translation_m=t[0,3],translation_m=np.linalg.norm(t[:3,3]))
        regression.append(table)
    write(out/"SHARED_SUPPORT_REGRESSION.csv",regression)
    new=[evaluate(r_) for r_ in rows(r)]
    borrowed=[]
    for rr in csvfile(PARENT/"eval","CANDIDATE_RANKING_COMPARISON"):
        if rr["arm"]!="B0":
            continue
        rr.update(arm="B_DIRECT7",selected=rr["rank"]=="1",scope="FROZEN_Q11_H1")
        borrowed.append(rr)
    write(out/"CANDIDATE_RANKING_COMPARISON.csv",new+borrowed+
          [dict(r_,scope="ANALYTIC_SYNTHETIC_HOLDOUT") for r_ in csvfile(run/"holdout","SYNTHETIC_RANKING")])
    write(out/"NEGATIVE_CONTROL_RESULTS.csv",csvfile(run/"dev","NEGATIVE_CONTROL_RESULTS")+csvfile(run/"holdout","NEGATIVE_CONTROL_RESULTS"))
    rays=csvfile(real,"RAY_VISIBILITY_VALIDATION")
    write(out/"RAY_VISIBILITY_VALIDATION.csv",rays+csvfile(run/"dev","SYNTHETIC_RAY_VALIDATION")+
          csvfile(run/"holdout","SYNTHETIC_RAY_VALIDATION"))
    write(out/"PHYSICAL_FINE_STRUCTURE_EVIDENCE.csv",csvfile(real,"PHYSICAL_FINE_STRUCTURE_EVIDENCE")+
          csvfile(run/"geode","geometry")+structure)
    red=csvfile(real,"REDUNDANCY_ABLATION")
    for r_ in red:
        selected=next((q for q in new if q["case"]==r_["case"] and q["arm"]==r_["arm"] and comparable(q)),None)
        if selected:
            r_.update(correct=selected.get("correct",""),weak_m=selected.get("weak_translation_m",""))
    red.append(dict(case="REAL_PUBLIC",arm="CANDIDATE_DIFFERENCE_AND_JOINT_SELECTION",status="NOT_RUN_NO_PHYSICALLY_CERTIFIED_CONFLICTS"))
    write(out/"REDUNDANCY_ABLATION.csv",red)
    controls=csvfile(run,"refinement")
    old_ref=csvfile(PARENT/"eval","MODE_PRESERVING_REFINEMENT")
    for k in old_ref:
        k.update(arm=k["arm"].replace("O","R",1),status="FROZEN_Q11_COMPARATOR")
    controls.extend(dict(case=c,arm="R4",status="NOT_RUN_REAL_VISIBILITY_UNQUALIFIED") for c in cases)
    write(out/"REFINEMENT_RESULTS.csv",controls+old_ref)
    active,track=causal(run,times,tt,extr)
    write(out/"ACTIVE_LOCALIZATION_RESULTS.csv",active)
    write(out/"CAUSAL_TRAJECTORIES.csv",track)
    strong=csvfile(run/"strong","STRONG_DIRECTION_BLIND")
    terminals=[evaluate(r_) for r_ in csvfile(run/"strong","STRONG_CANDIDATES_BLIND")]
    for r_ in strong:
        m=[q for q in terminals if (q["case"],q["arm"])==(r_["case"],r_["arm"])]
        r_["correct_candidates"]=sum(q.get("correct") in (True,"True") for q in m if q["kind"]=="candidate")
        s=next((o for o in m if o["kind"]=="strong"),None)
        if s is not None:
            r_.update(strong_pose_err_m=s.get("strong_scaled_m",""),
                       orthogonal_translation_m=s.get("strong_translation_m",""),
                       strong_solution_wall_s=s["elapsed_s"])
    write(out/"STRONG_DIRECTION_PRESERVATION.csv",strong)
    wall=[evaluate(r_) for r_ in csvfile(run/"strong","EQUAL_WALL_CLOCK_BLIND")]
    for r_ in wall:
        if r_["kind"]=="summary":
            g=[q for q in wall if (q["case"],q["arm"],q["phase"])==(r_["case"],r_["arm"],r_["phase"]) and q["kind"]=="candidate"]
            r_["correct_count_in_deadline"]=sum(q.get("correct") in (True,"True") for q in g)
            r_["with_common_online_preprocessing_s"]=float(r_["main_process_wall_s"])+float(r_["common_basis_selection_s"])
    write(out/"EQUAL_WALL_CLOCK_COMPARISON.csv",wall)
    runtime=csvfile(real,"runtime_breakdown")+csvfile(run/"regression","SUPPORT_RUNTIME")
    for r_ in active[:2]:
        d=csvfile(run/("causal_B" if r_["arm"]=="A" else "causal_Q10B_ICP_CONTROL"),"trajectory")
        elapsed=[float(x["total_s"]) for x in d]
        runtime.append(dict(case="Hilti_causal_100",stage=r_["arm"],total_s=sum(elapsed),
                            p95_frame_s=np.percentile(elapsed,95),worst_frame_s=max(elapsed)))
    write(out/"runtime_breakdown.csv",runtime)

    charts=out/"figures"
    create_figures(run,charts)
    sample=cases["Hilti_55"]
    p=read_pcd(sample.scan)
    banks,_,_=masks(*setup(sample,p,local_map(sample,p),cfg))
    kept=banks["S2_EAMC_DIRECTION"]
    vis=real/"vis"
    pcd(vis/"Hilti_55_S2_strong.pcd",transform(p[kept],sample.origin))
    pcd(vis/"Hilti_55_S2_removed.pcd",transform(p[np.setdiff1d(np.arange(len(p)),kept)],sample.origin))

    old_summary={}
    for arm in ("V0","V1"):
        g=[q for q in regression if q["arm"]==arm and q["case"].startswith("W")]
        old_summary[arm]=dict(correct=sum(q["correct"] is True for q in g),cases=len(g),
                               weak_rmse_m=np.sqrt(np.mean([q["weak_scaled_m"]**2 for q in g])))
    summary=dict(start=CONFIG["base"],status="NEED_FIRST_SURFACE_COVERAGE_QUALIFICATION",
        legacy=old_summary,real_ray_acceptances={k:sum(comparable(r_) for r_ in new if r_["arm"]==k) for k in ("V2","V3","V5")},
        real_confirmed_conflicts=sum(int(q["conflict_confirmed"]) for q in rays),
        heldout=CONFIG["heldout_hilti_frames"],synthetic_positive_and_negative=csvfile(run/"holdout","NEGATIVE_CONTROL_RESULTS"),
        causal=active,real_max_rss_kib=max(int(q["peak_kib"]) for q in runtime if q.get("peak_kib")))
    (out/"results.json").write_text(json.dumps(summary,indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    main(a.run,a.out)
