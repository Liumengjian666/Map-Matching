"""Score the preserved causal states after all estimator decisions were written."""
import argparse
import gzip
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from surface import Bank,HERE,read_pcd,pcd,rows,write,transform
from assets import Q10,R1,matrix,public_cases
from evaluate import reference,metrics
from evaluate_r2 import read_reference,poses,interpolate,matrix_from


def discrepancy(p,g):
    return np.linalg.norm(p[:3,3]-g[:3,3]), np.rad2deg(Rotation.from_matrix(g[:3,:3].T@p[:3,:3]).magnitude())


def read_times():
    time,x=read_reference(Q10/"run/assets/exp18_corridor_lower_gallery_2_imu.txt")
    truth=poses(x)
    ext=np.array(json.loads((R1/"qualified/input_full/input_summary.json").read_text())["T_I_L"])
    def f(ns):
        z=interpolate(time,truth,ns)
        return None if z is None else z@ext
    return f


def causal(root,out,ref):
    previous=Path("/home/jian/p64_r3_q11_r3_ws/run/r3")
    paths=[]
    for arm in ("A","B","B1","B2","C","D","E","F","G"):
        paths.append(("SHORT",arm,root/"short"/arm,None))
    paths.append(("SHORT","H",root/"full_ICP",100))
    for key in ("F","G"):
        if (root/"quota"/key/"trajectory.csv").is_file():
            paths.append(("MATCHED_QUOTA_REFIT",key,root/"quota"/key,None))
    for key in ("C","F","G"):
        paths.append(("ONE_COVERAGE_REPAIR",key,root/"refit"/key,None))
    for key in ("B","C"):
        paths.append(("HOLDOUT_100_159",key,root/"refit"/f"held_{key}",None))
    paths.extend([("FULL","A",R1/"qualified/replay_full/b",None),
                  ("FULL","B",previous/"full/H0",None),
                  ("FULL","B1",previous/"full/H1",None),
                  ("FULL","H",root/"full_ICP",None)])
    if (root/"live_verified/track/trajectory.csv").exists():
        paths.append(("ROS1","C",root/"live_verified/track",None))
    optimized=root/"optimized/C/trajectory.csv"
    if optimized.is_file() and len(rows(optimized)) == 100:
        paths.append(("OPTIMIZED","C",optimized.parent,None))
    coverage_bank=Bank(sorted((root/"tiles_refit").glob("*_035.npz")))
    aabbs=[(part["lo"],part["hi"]) for part in coverage_bank.tiles]
    traj=[];perf=[];time=[];fails=[];ranks=[];regional=[]
    for suite,arm,base,limit in paths:
        src=rows(base/"trajectory.csv")[:limit]
        evp=base/"r2_events.csv"
        events={int(x["frame"]):x for x in rows(evp)} if evp.is_file() else {}
        i0=base/"interventions.csv"
        icp={int(x["frame"]) for x in rows(i0) if (x.get("actual") or x.get("result"))=="ICP_CONTROL"} if i0.is_file() else set()
        results={}
        frozen_updates=[]
        no_geom=zero=0
        for i,r in enumerate(src):
            ns=int(r["stamp_ns"])
            pose=matrix_from(r,"state")
            gt=ref(ns)
            actual=events.get(i,{}).get("actual","ICP_CONTROL" if i in icp else "NATIVE")
            row=dict(suite=suite,arm=arm,frame=i,ns=ns,pose=";".join(map(str,pose.ravel())),
                       truth=";".join(map(str,gt.ravel())) if gt is not None else "",
                       association=int(r["supported"]),updates=int(r["updates"]),actual=actual,
                       elapsed_s=float(r["total_s"]))
            if gt is not None:
                xy,rot=discrepancy(pose,gt)
                row.update(error_m=xy,angle_deg=rot)
            results[i]=row
            if "R4_" in actual:
                frozen_updates.append(i)
            event=base/f"r2_{i}"
            sm=event/"summary.csv"
            if sm.is_file():
                stat=rows(sm)[0]
                if stat["status"]=="OUTSIDE_CACHED_VIEW":
                    zero+=1
                time.append(dict(suite=suite,arm=arm,stage="TRIGGER",frame=i,
                                  elapsed_s=events[i]["elapsed_s"],actual=actual,**stat))
                rr=rows(event/"ranking.csv")
                for z in rr[:5]:
                    s=dict(suite=suite,run_arm=arm,frame=i,**z)
                    if gt is not None and z.get("pose"):
                        p,r_=discrepancy(matrix(z["pose"]),gt)
                        s.update(position_error_m=p,rotation_error_deg=r_)
                    ranks.append(s)
            if suite=="FULL" and arm=="B":
                # Full sequence coverage diagnostic on fixed H0 poses. This
                # does not run a guided correction on the long sequence.
                origin=pose[:3,3]
                possible=any(np.linalg.norm(np.maximum(np.maximum(lo-origin,origin-hi),0))<=8.2 for lo,hi in aabbs)
                found=0
                if possible:
                    p=read_pcd(R1/f"qualified/input_full/scan_{i:04d}.pcd")
                    w=np.linalg.norm(p,axis=1)
                    z=coverage_bank.visible(p[(w>.42)&(w<8.)],pose)
                    found=int(z["hit"].sum())
                no_geom+=int(found==0)
                regional.append(dict(frame=i,associations=found,scope="FULL_H0_POSTPOSE_DIAGNOSTIC",
                                     cache_state="COVERED" if found else "OUTSIDE_CACHED_VIEW"))
        assert all(0<=x["updates"]<=1 for x in results.values())
        traj.extend(results.values())
        chunk=[z for i,z in results.items() if (suite!="HOLDOUT_100_159" or i>=100) and "error_m" in z]
        if chunk:
            e=np.array([[q["error_m"],q["angle_deg"]] for q in chunk])
            relat=[]
            for q in chunk:
                prev=results.get(q["frame"]-10,{})
                if prev.get("truth"):
                    a=np.linalg.solve(matrix(prev["pose"]),matrix(q["pose"]))
                    b=np.linalg.solve(matrix(prev["truth"]),matrix(q["truth"]))
                    relat.append(np.linalg.norm(np.linalg.solve(b,a)[:3,3]))
            pre=next((z["frame"] for z in chunk if z["error_m"]>.5 or z["angle_deg"]>15),None)
            last=max((i for i,x in results.items() if x["association"]>=24),default=-1)
            firstz=next((i for i,x in results.items() if x["association"]==0),None)
            zrun=zl=0
            for y in results.values():
                zrun=zrun+1 if y["association"]==0 else 0
                zl=max(zl,zrun)
            p0=[x["error_m"] for x in chunk if pre is None or x["frame"]<pre]
            fail_ref=[x["error_m"] for x in chunk if x["frame"]>last]
            fails.append(dict(suite=suite,arm=arm,first_0p5m_or_15deg=pre,last_association_at_least_24=last,
                       first_zero_association=firstz,longest_zero_run_frames=zl,approx_longest_zero_s=zl*.1,
                       prior_rmse_m=np.sqrt(np.mean(np.square(p0))) if p0 else "",
                       post_association_max_m=max(fail_ref,default=""),
                       ended_reference_error_m=chunk[-1]["error_m"],full_no_cache_match_frames=no_geom if suite=="FULL" and arm=="B" else ""))
            perf.append(dict(suite=suite,arm=arm,frames=len(src),evaluated=len(chunk),
                position_rmse_m=np.sqrt(np.mean(e[:,0]**2)),rotation_rmse_deg=np.sqrt(np.mean(e[:,1]**2)),
                position_p95_m=np.percentile(e[:,0],95),rpe10_rmse_m=np.sqrt(np.mean(np.square(relat))) if relat else "",
                guided_updates=len(frozen_updates),guided_updates_with_reference=sum("error_m" in results[i] for i in frozen_updates),
                subspace_updates=sum(x["actual"]=="R2_SUBSPACE" for x in results.values()),
                icp_updates=sum(x["actual"]=="ICP_CONTROL" for x in results.values()),outside_cache_triggers=zero,
                max_updates=max(r["updates"] for r in results.values())))
    write(out/"ACTIVE_LOCALIZATION_RESULTS.csv",perf)
    write(out/"FAILURE_TIMELINE.csv",fails)
    write(out/"FULL_CACHE_COVERAGE.csv",regional)
    write(out/"CAUSAL_TRAJECTORIES.csv",[r for r in traj if r["suite"]!="FULL"])
    full=out/"CAUSAL_TRAJECTORIES_FULL.csv"
    write(full,[r for r in traj if r["suite"]=="FULL"])
    with (out/"CAUSAL_TRAJECTORIES_FULL.csv.gz").open("wb") as dst:
        with gzip.GzipFile(filename="",mode="wb",fileobj=dst,mtime=0) as f:
            f.write(full.read_bytes())
    full.unlink()
    return traj,perf,time,ranks


def geometry(root,out,old):
    cfg=json.loads((HERE.parent/"p64_r3_q11_strong_subspace_fine_geometric_discrimination/protocol.json").read_text())
    refs=reference(cfg)
    cases={c.name:c for c in public_cases(cfg)}
    score=[];tag=[];diff=[];corr=[]
    for event in sorted((root/"fixed").glob("*/*")):
        meta=event/"case.json"
        if not meta.exists():
            continue
        description=json.loads(meta.read_text())
        name=description["case"]
        axis=np.loadtxt(event/"axis.tsv")
        target=refs[name];seed=cases[name].origin
        summary=rows(event/"summary.csv")[0]
        diff.append(dict(description,**summary))
        for d in [event]+[event/k for k in ("F0","F1") if (event/k).is_dir()]:
            file=d/"ranking.csv"
            if not file.exists():
                file=d/"fine_ranking.csv"
            if not file.exists():
                score.append(dict(**description,model=d.name,status="UNQUALIFIED_NO_RANKING"))
                continue
            for x in rows(file):
                x=dict(x)
                if d!=event:
                    x["model"]=d.name
                p=x.get("pose")
                if p:
                    e=metrics(matrix(p),target,axis,seed,cfg)
                    x.update(dict(position_error_m=e["translation_m"],rotation_error_deg=e["rotation_deg"],
                                  weak_m=e["weak_translation_m"],strong_scaled_m=e["strong_scaled_m"],correct=e["correct"]))
                row=dict(**description,**x)
                if x.get("rank")=="1" or not x.get("rank"):
                    score.append(row)
                if x.get("rank") in ("1","2","3") or not x.get("rank"):
                    tag.append(row)
        if (event/"matches.csv").is_file() and name in ("Hilti_55","W1_-0.30"):
            corr.extend(dict(**description,**r) for r in rows(event/"matches.csv")[:2500])
    for event in sorted((root/"new_regions").glob("*")):
        meta=json.loads((event/"case.json").read_text())
        diff.append(dict(**meta,**rows(event/"summary.csv")[0]))
        for r in rows(event/"ranking.csv"):
            if r.get("rank") in ("1","2","3") or not r.get("rank"):
                tag.append(dict(**meta,**r))
    for suite in ("short","refit"):
        event=root/suite/"C/r2_55"
        for r in rows(event/"pairwise.csv"):
            diff.append(dict(case=f"Hilti55_{suite}",scale="035",query="raw",eval_scope="CAUSAL_CANDIDATES",**r))
        if (event/"matches.csv").is_file():
            corr.extend(dict(case=f"Hilti55_{suite}",scale="035",query="raw",eval_scope="CAUSAL_CANDIDATES",**r)
                        for r in rows(event/"matches.csv")[:2500])
    write(out/"MULTISCALE_MATCHING_RESULTS.csv",score)
    write(out/"REDUNDANCY_ABLATION.csv",[r for r in score if r.get("model")=="F4"])
    write(out/"CANDIDATE_RANKING_RESULTS.csv",old+tag)
    write(out/"CANDIDATE_MAP_DIFFERENCES.csv",diff)
    write(out/"PHYSICAL_STRUCTURE_CORRESPONDENCES.csv",corr)


def report(root,out):
    ref=read_times()
    traj,perf,time,ranks=causal(root,out,ref)
    geometry(root,out,ranks)
    for folder in ("tiles","tiles_refit","tiles_w"):
        for path in sorted((root/folder).rglob("*.csv")):
            time.extend(dict(stage="OFFLINE_TILE",suite=folder,**r) for r in rows(path))
    for path in list(root.glob("*/guided.load.csv"))+list(root.glob("live_verified/worker.load.csv")):
        time.extend(dict(stage="PERSISTENT_LOAD",suite=path.parent.name,**r) for r in rows(path))
    time.extend(rows(root/"cache_speed.csv"))
    write(out/"CACHE_COVERAGE_AND_RUNTIME.csv",time)
    (out/"STRUCTURE_REPEATABILITY.csv").write_bytes((root/"STRUCTURE_REPEATABILITY.csv").read_bytes())
    (out/"SYNTHETIC_CONTROLS.csv").write_bytes((root/"SYNTHETIC_CONTROLS.csv").read_bytes())
    fig,ax=plt.subplots(1,2,figsize=(11,5),constrained_layout=True)
    for a,c,which in ((ax[0],"SHORT",["A","B","B1","B2","C","H"]),
                      (ax[1],"ONE_COVERAGE_REPAIR",["C","F","G"])):
        for arm in which:
            points=np.array([matrix(r["pose"])[:3,3] for r in traj if (r["suite"],r["arm"])==(c,arm)])
            a.plot(points[:,0],points[:,1],label=arm)
        a.set(title=c,aspect="equal",xlabel="Map X (m)",ylabel="Map Y (m)")
        a.legend(fontsize=8)
    fig.savefig(out/"trajectories.png",dpi=135)
    plt.close(fig)
    (out/"results.json").write_text(json.dumps(dict(active=perf,status="MAP_GUIDED_SUPPORTED_BUT_DISCRIMINATION_NOT_VALIDATED"),indent=2,
                                                       default=lambda x:x.item())+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    report(a.run,a.out)
