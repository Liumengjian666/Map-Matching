"""Assemble sealed-pose metrics, actual per-scan commits and performance evidence."""
import argparse
import json
from pathlib import Path
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from model import HERE,rows,write,read_pcd,pcd,transform
from assets import Q10,R1,HOME,public_cases,matrix
from core import chart
from evaluate import reference,metrics
from evaluate_r2 import interpolate,poses,read_reference,read_omni_reference,omni,matrix_from


def err(p,g):
    return np.linalg.norm(p[:3,3]-g[:3,3]),np.rad2deg(Rotation.from_matrix(g[:3,:3].T@p[:3,:3]).magnitude())


def report(run,out):
    previous=Path("/home/jian/p64_r3_q11_r2_ws/run/r2")
    cfg=json.loads((HERE.parent/"p64_r3_q11_strong_subspace_fine_geometric_discrimination/protocol.json").read_text())
    refs=reference(cfg)
    t,g=read_reference(Q10/"run/assets/exp18_corridor_lower_gallery_2_imu.txt")
    g=poses(g)
    ext=np.array(json.loads((R1/"qualified/input_full/input_summary.json").read_text())["T_I_L"])
    w1track=rows(previous/"W1_B/trajectory.csv")
    ts,wg=read_omni_reference(max(int(r["stamp_ns"]) for r in w1track))
    def hilti(stamp):
        f=interpolate(t,g,stamp)
        return None if f is None else f@ext

    runs=[]
    for a,mode in (("A","B"),("B","R2_NATIVE"),("C","R2_FINE"),("I","Q10B_ICP_CONTROL")):
        runs.append(("Hilti100",a,run/"reproduce"/mode,hilti))
    for arm in ("H0","H1","H2","D","E","F","G","H"):
        runs.append(("Hilti100",arm,run/"hilti"/arm,hilti))
    for arm in ("H0","H1","H"):
        runs.append(("Hilti160",arm,run/"heldout"/arm,hilti))
        if (run/"full"/arm/"trajectory.csv").is_file():
            runs.append(("Hilti1093",arm,run/"full"/arm,hilti))
    for arm,tag in (("A","B"),("B","R2_NATIVE"),("C","R2_FINE")):
        runs.append(("W1",arm,previous/f"W1_{tag}",lambda n:omni(ts,wg,n,True)))
    for arm in ("H0","D","E","F","G","H"):
        runs.append(("W1",arm,run/"w1"/arm,lambda n:omni(ts,wg,n,True)))
    for arm in "DEFGH":
        runs.append(("W1_broad_fallback",arm,run/"w1_fallback"/arm,lambda n:omni(ts,wg,n,True)))
    if (run/"live_verified/track/trajectory.csv").is_file():
        runs.append(("Hilti_ROS1","R3_H",run/"live_verified/track",hilti))
    chart_rows=[]
    traj=[];summary=[]; coverage=[];ranking=[];time_rows=[];bench=[]
    for case,arm,root,ref in runs:
        native=rows(root/"trajectory.csv")
        ev={int(r["frame"]):r for r in rows(root/"r2_events.csv")}
        hfile=root/"interventions.csv"
        icp=rows(hfile) if hfile.exists() else []
        icp_frames={int(r["frame"]) for r in icp if r.get("result")=="ICP_CONTROL"}
        assert all(int(r["updates"])==1 for r in native)
        samples=[]
        for r in native:
            i=int(r["frame"])
            ns=int(r["stamp_ns"])
            p=matrix_from(r,"state")
            gt=ref(ns)
            actual=ev.get(i,{}).get("actual","ICP_CONTROL" if i in icp_frames else "NATIVE")
            row=dict(case=case,arm=arm,frame=i,stamp_ns=ns,pose=";".join(map(str,p.ravel())),
                     reference=";".join(map(str,gt.ravel())) if gt is not None else "",
                     map_updates=int(r["updates"]),runtime_s=float(r["total_s"]),actual=actual)
            if gt is not None:
                e=err(p,gt)
                row.update(position_m=e[0],rotation_deg=e[1])
                samples.append((i,*e,p,gt))
            traj.append(row)
            if i not in ev:
                continue
            event=root/f"r2_{i}"
            by={int(x["rank"]):x for x in rows(event/"ranking.csv")} if (event/"ranking.csv").is_file() else {}
            cf=root/f"r2_{i}/fallback_receipt.csv"
            live=rows(cf)[0] if cf.is_file() else None
            summary_=rows(event/"summary.csv")[0] if (event/"summary.csv").is_file() else {}
            time_rows.append(dict(case=case,arm=arm,frame=i,stage="TRIGGER",end_to_end_s=float(ev[i]["elapsed_s"]),**summary_))
            votes=event/"slots.tsv"
            if not votes.exists():
                continue
            slot=np.loadtxt(votes,ndmin=2)
            reward_best=int(np.argmax(slot[:,2]))
            if gt is not None:
                fine_best=by.get(1)
                errors=[err(z[4:].reshape(4,4),gt) for z in slot]
                a=np.array(errors)
                win=err(matrix(ev[i]["pose"]),gt)
                coverage.append(dict(case=case,arm=arm,frame=i,candidates=len(slot),modes=len(set(slot[:,0])),
                         min_angle_deg=np.min(a[:,1]),min_position_m=np.min(a[:,0]),
                         qualified_15cm_5deg=sum((a[:,0]<=.15)&(a[:,1]<=5.)),
                         native_pick_angle_deg=a[reward_best,1],submitted_angle_deg=win[1],submitted_position_m=win[0],
                         fine_pick_angle_deg=err(matrix(fine_best["pose"]),gt)[1] if fine_best is not None else "",
                         evidence="R2_BROAD_CACHE" if live else "PHYSICAL_OR_NATIVE"))
            else:
                coverage.append(dict(case=case,arm=arm,frame=i,candidates=len(slot),modes=len(set(slot[:,0])),
                                     evidence="NO_REFERENCE"))
            if by:
                ranking.extend(dict(case=case,run_arm=arm,frame=i,**rr) for rr in rows(event/"ranking.csv"))
            if live:
                ranking.append(dict(case=case,run_arm=arm,frame=i,**live,
                                    pose=ev[i]["pose"],status="R2_BROAD_CACHE_ADMITTED"))
            bench.append(dict(case=case,arm=arm,frame=i,calls=ev[i]["calls"],qualified=len(slot),
                             bank_budget_s=3 if case.startswith("W1") else 1.5,
                             end_to_end_s=ev[i]["elapsed_s"],actual=ev[i]["actual"]))
        groups=[("ALL",samples)]
        if case=="Hilti160":
            groups.append(("TEMPORAL_100_159",[x for x in samples if x[0]>=100]))
        for scope,chunk in groups:
            error=np.array([[x[1],x[2]] for x in chunk])
            refidx={x[0]:x for x in samples}
            rel=[]
            for i,_,_,t0,h0 in chunk:
                if i-10 not in refidx:continue
                _,_,_,t1,h1=refidx[i-10]
                rel.append(np.linalg.norm(np.linalg.solve(np.linalg.solve(h1,h0),np.linalg.solve(t1,t0))[:3,3]))
            evaluated=len(error)
            summary.append(dict(case=case,arm=arm,scope=scope,frames=len(native),evaluated=evaluated,
                  position_rmse_m=np.sqrt(np.mean(error[:,0]**2)) if evaluated else "",
                  angle_rmse_deg=np.sqrt(np.mean(error[:,1]**2)) if evaluated else "",
                  p95_position_m=np.percentile(error[:,0],95) if evaluated else "",
                  max_position_m=np.max(error[:,0]) if evaluated else "",
                  rpe10_m=np.sqrt(np.mean(np.square(rel))) if rel else "",
                  native_subspace_updates=sum(x["actual"]=="R2_SUBSPACE" for x in ev.values()),
                  geometry_updates=sum(x["actual"].startswith("R3_") or x["actual"]=="R2_FINE" for x in ev.values()),
                  icp_updates=len(icp_frames),max_map_updates=1,
                  frame_p95_s=np.percentile([float(x["total_s"]) for x in native],95),
                  frame_max_s=max(float(x["total_s"]) for x in native)))
    write(out/"ACTIVE_LOCALIZATION_RESULTS.csv",summary)
    write(out/"CAUSAL_TRAJECTORIES.csv",traj)
    write(out/"TRIGGER_TIMINGS.csv",time_rows)

    official=rows(run/"hilti/H0/trajectory.csv")
    mature=rows(run/"h3.csv")
    for i in (55,84):
        subset=[v for v in mature if int(v["frame"])==i and v["eligible"]=="True"]
        g0=hilti(int(official[i]["stamp_ns"]))
        d=dict(case="Hilti100",arm="H3",frame=i,candidates=len(subset),evidence="WARM_MULTISTART_1P5S")
        if g0 is not None and subset:
            ea=np.array([err(matrix(r["pose"]),g0) for r in subset])
            d.update(min_angle_deg=np.min(ea[:,1]),min_position_m=np.min(ea[:,0]),
                     qualified_15cm_5deg=sum((ea[:,0]<=.15)&(ea[:,1]<=5.)),
                     native_pick_angle_deg=err(matrix(max(subset,key=lambda r:float(r["native"]))["pose"]),g0)[1])
        coverage.append(d)
        raw=[r for r in mature if int(r["frame"])==i]
        bench.append(dict(case="Hilti100",arm="H3",frame=i,calls=len(raw),qualified=len(subset),
                          bank_budget_s=1.5,end_to_end_s=max(float(x["seconds"]) for x in raw)))
    write(out/"CANDIDATE_COVERAGE_RESULTS.csv",coverage)
    write(out/"EQUAL_BUDGET_COMPARISON.csv",bench)
    fixed=[]
    for c in public_cases(cfg):
        event=run/"fixed"/c.name
        weak=np.loadtxt(event/"axis.tsv")
        source=rows(event/"ranking.csv")+rows(run/"extras"/c.name/"ranking.csv")
        for rr in source:
            if not rr.get("pose"):
                fixed.append(dict(case=c.name,**rr))
                continue
            z=matrix(rr["pose"])
            e=metrics(z,refs[c.name],weak,c.origin,cfg)
            inc=chart(c.origin,z,5.)-chart(c.origin,matrix(rr["initial"]),5.)
            fixed.append(dict(case=c.name,**rr,**e,
                          strong_change_scaled_m=np.linalg.norm(inc-weak*(inc@weak)),
                          weak_change_scaled_m=inc@weak))
    ranking.extend(fixed)
    write(out/"CANDIDATE_RANKING_COMPARISON.csv",ranking)
    for title,labels in (("RESIDUAL_CONSISTENCY_COMPARISON", ["R0","R1","R2","R3"]),
                         ("STRUCTURE_LEVEL_REDUNDANCY_ABLATION", [f"D{i}" for i in range(7)]),
                         ("STRONG_WEAK_REFINEMENT_RESULTS", [f"J{i}" for i in range(5)])):
        write(out/f"{title}.csv",[r for r in fixed if r["arm"] in labels and (r.get("rank")=="1" or not r.get("rank"))])
    cache_rows=[dict(stage="OFFLINE_CACHE",**r) for v in ("hilti","w1","w2","w3") for r in rows(run/f"{v}.csv")]
    cache_rows += rows(run/"fixed/cache_audit.csv")
    for v in ("hilti","w1"):
        cache_rows += [dict(stage="LOAD_INDEX",**r) for r in rows(run/f"{v}.load.csv")]
    write(out/"CACHE_EQUIVALENCE_AND_RUNTIME.csv",cache_rows+time_rows)
    write(out/"PHYSICAL_SCALE.csv",rows(run/"fixed/PHYSICAL_SCALE.csv")+[
        dict(r,variant="DENSITY_CONTROLLED_ANNULUS") for r in rows(run/"extras/PHYSICAL_SCALE.csv")])
    write(out/"CAUSAL_OBSERVATION.csv",rows(run/"extras/CAUSAL_OBSERVATION.csv"))

    fig,ax=plt.subplots(1,2,figsize=(11,5),constrained_layout=True)
    for a,suite,names in ((ax[0],"Hilti100",("A","B","C","H1","H","I")),
                          (ax[1],"W1_broad_fallback",tuple("DEFGH"))):
        for k in names:
            xy=[matrix(r["pose"])[:3,3] for r in traj if r["case"]==suite and r["arm"]==k]
            a.plot(*np.asarray(xy)[:,:2].T,label=k)
        a.set(title=suite,xlabel="Map X (m)",ylabel="Map Y (m)",aspect="equal")
        a.legend(fontsize=8)
    fig.savefig(out/"trajectories.png",dpi=135)
    plt.close(fig)
    (out/"results.json").write_text(json.dumps(dict(active=summary,coverage=coverage),indent=2,default=lambda x:x.item())+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    report(a.run,a.out)
