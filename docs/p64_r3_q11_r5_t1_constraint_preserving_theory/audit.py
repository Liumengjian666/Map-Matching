"""Package relative evidence and audit the unchanged native replay."""
import argparse
from collections import Counter
import hashlib
import gzip
import json
from pathlib import Path
import re
import shutil

import numpy as np
from scipy.linalg import eigvalsh, null_space
from scipy.optimize import nnls
from scipy.spatial.transform import Rotation

from experiment import D, local, pose, proj_terms, readrows, write
from ndt_model import Grid, G, derivatives


def angle(a, b):
    return np.degrees((Rotation.from_euler("XYZ",a[3:]).inv() *
                       Rotation.from_euler("XYZ",b[3:])).magnitude())


def intervals(rows, condition, gap):
    segments=[]
    for row in rows:
        if not condition(row):
            continue
        frame=int(row["frame"])
        if not segments or frame-segments[-1][-1]["frame"]>gap:
            segments.append([])
        segments[-1].append(dict(row,frame=frame))
    return segments


def bundle(a):
    out=a.output
    out.mkdir(parents=True,exist_ok=True)
    legacy=a.run/"full_stream"
    written=readrows(legacy/"track/trajectory.csv")
    rows=[r for r in written if None not in r.values()]
    trajectory={int(r["frame"]):r for r in rows}
    visible=readrows(legacy/"visible_geometry.csv")
    physical={int(r["frame"]):r for r in visible}
    deriv=readrows(a.work/"results/NDT_DERIVATIVE_VERIFICATION.csv")
    for batch in ("early","late"):
        deriv+=readrows(a.work/batch/"REAL_DERIVATIVES.csv")
    write(out/"NDT_DERIVATIVE_VERIFICATION.csv",deriv)
    for name in ("POSE_PERTURBATION_PREDICTION","RESOLUTION_CASES","RESOLUTION_CURVES"):
        data=sum((readrows(a.work/batch/(name+".csv")) for batch in ("early","late")),[])
        if name=="POSE_PERTURBATION_PREDICTION":
            for row in data:
                total=float(row["native_translation_change_m"])
                weak=float(row["native_weak_change_m"])
                row["native_strong_translation_m"]=np.sqrt(max(0.,total**2-weak**2))
                row["reached_f1350_alternate_weak_neighborhood"]=abs(weak+1.85)<.25 if row["frame"]=="1350" else "NOT_EVALUATED"
        write(out/(name+".csv"),data)
    shutil.copyfile(a.work/"results/MULTIRESOLUTION_STATISTICS_VERIFICATION.csv",out/"MULTIRESOLUTION_STATISTICS_VERIFICATION.csv")
    shutil.copyfile(a.work/"early/MULTI_HYPOTHESIS_CONSTRAINT_RESULTS.csv",out/"MULTI_HYPOTHESIS_CONSTRAINT_RESULTS.csv")
    shutil.copyfile(a.work/"results/quadratic_control.csv",out/"quadratic_control.csv")

    selected=readrows(out/"POSE_PERTURBATION_PREDICTION.csv")
    summarized=[]
    for (arm, ratio) in sorted({(r["arm"],float(r["fraction"])) for r in selected}):
        group=[r for r in selected if r["arm"]==arm and float(r["fraction"])==ratio]
        median=lambda key: float(np.median([float(r[key]) for r in group]))
        native_ok=[r for r in group if r["native_converged"]=="1"]
        summarized.append(dict(arm=arm,fraction=ratio,frames=len(group),native_converged=len(native_ok),
            within_20mm_and_0p2deg=sum(float(r["native_translation_change_m"])<=.02 and
                float(r["native_rotation_change_deg"])<=.2 for r in native_ok),
            native_translation_m=median("native_translation_change_m"),native_rotation_deg=median("native_rotation_change_deg"),
            curvature=median("generalized_min_A"),fixed_prediction_error_scaled=median("fixed_error_scaled"),
            requery_prediction_error_scaled=median("error_scaled"),requery_solver_success=sum(r["constrained_success"]=="True" for r in group)))
    write(out/"CONSTRAINT_PRESERVING_SELECTION.csv",summarized)
    smallest=[]
    for (frame,arm) in sorted({(int(r["frame"]),r["arm"]) for r in selected if r["arm"]!="D0"}):
        group=[r for r in selected if int(r["frame"])==frame and r["arm"]==arm]
        passed=[r for r in group if r["native_converged"]=="1" and float(r["native_translation_change_m"])<=.02
                and float(r["native_rotation_change_deg"])<=.2]
        best=min(passed,key=lambda r:float(r["fraction"])) if passed else None
        smallest.append(dict(frame=frame,arm=arm,smallest_tested_passing_fraction=best["fraction"] if best else "",
                             passing_retained=best["retained"] if best else "",tested=len(group)))
    write(out/"MINIMUM_TESTED_BUDGET.csv",smallest)

    event=[]
    time=[]
    for path in sorted((a.work/"scans").glob("time*.npz")):
        frame=int(path.stem[4:])
        row=trajectory[frame]
        d=physical.get(frame,{})
        batch="early" if frame<=1380 else "late"
        prefix=a.work/batch/f"f{frame}"
        pts=np.loadtxt(prefix/"base.xyz")
        grid=Grid.load(prefix/"base.cells",1.)
        pred=pose(row,"pred")
        ndt=pose(row,"ndt")
        q,_,_=derivatives(ndt,pts,0)
        r=Rotation.from_euler("XYZ",ndt[3:]).as_matrix()
        j=np.concatenate((np.broadcast_to(r,(len(pts),3,3)),
              -r@np.einsum("ni,ijk->njk",pts,G)/5.),axis=2)
        cell=grid.match(q)
        precision=grid.precision[cell]
        delta=q[:,None,:]-grid.means[cell]
        e=np.exp(-grid.alpha/2*np.einsum("nki,nkij,nkj->nk",delta,precision,delta))
        score=grid.a*np.where((cell>=0)&(grid.alpha*e<=1),e,0.)
        info=np.einsum("nk,nkij->nij",score,precision)
        eigen=np.linalg.eigvalsh((j.transpose(0,2,1)@info@j).sum(0))
        turn=angle(pred,ndt)
        distance=np.linalg.norm(pred[:3]-ndt[:3])
        support=int(row["supported"])/int(row["source"])
        weak=eigen[0]<.01*max(1e-12,eigen[-1])
        event.append(dict(protocol="N_RAW_SHADOW",frame=frame,stamp_ns=row["stamp_ns"],native_proxy_min_max=eigen[0]/eigen[-1],
            local_weak=weak,risk=not int(row["converged"]) or int(row["iterations"])<=0 or support<.75 or distance>.20 or turn>4.,
            r2_pre_anchor_search=weak or turn>15.,support=support,pred_ndt_m=distance,pred_ndt_deg=turn,
            physical_schur_ratio=d.get("weak_information_ratio",""),angle_to_map_x_deg=d.get("angle_to_map_x_deg",""),
            scope="OFFLINE_RECONSTRUCTION_NO_ANCHOR_CHECK"))
        with np.load(path) as data:
            t=data["t"].astype(np.int64)
            dt=np.diff(t[0])
            typical=dt[(dt>0)&(dt<100000)]
            jumps=np.diff(t,axis=1)>100000000
            provisional_t=t-950000000*np.pad(np.cumsum(jumps,axis=1),((0,0),(1,0)))
            monotone=not np.any(np.diff(provisional_t,axis=1)<0)
            time.append(dict(frame=frame,rows=t.shape[0],columns=t.shape[1],t_min=int(t.min()),t_max=int(t.max()),
                 normal_positive_median_raw_ticks=np.median(typical),first_row_large_positive_jumps=np.sum(dt>100000000),
                 first_row_large_negative_jumps=np.sum(dt<-100000000),latest_imu_header_delta_ms=(int(row["stamp_ns"])-int(row["latest_imu_ns"]))/1e6 if int(row["latest_imu_ns"]) else "",
                 provisional_span_ms=float(np.ptp(provisional_t))/1e6,provisional_all_rows_monotone=monotone,
                 provisional_same_column_all_rows=bool(np.all(provisional_t==provisional_t[0])),
                 dewarping="NOT_APPLIED_UNCERTIFIED_TIMING"))
    write(out/"DEGENERACY_TRIGGER_ANALYSIS.csv",event)
    write(out/"OUSTER_POINT_TIME_AUDIT.csv",time)
    references=[]
    for name in ("official","paloc"):
        table=np.loadtxt(a.run.parent/"assets"/f"{name}_corridor_day.txt",ndmin=2)
        stamp=table[:,0]
        if not np.all(np.diff(stamp)>0):
            raise ValueError(f"non-monotonic {name} reference")
        lidar=np.array([int(e["stamp_ns"])*1e-9 for e in event])
        j=np.clip(np.searchsorted(stamp,lidar),1,len(stamp)-1)
        nearest=np.minimum(abs(stamp[j]-lidar),abs(stamp[j-1]-lidar))
        references.append(dict(source=name,rows=len(stamp),first_s=stamp[0],last_s=stamp[-1],
           median_spacing_ms=1e3*np.median(np.diff(stamp)),sampled_lidar_inside_span=int(np.sum((lidar>=stamp[0])&(lidar<=stamp[-1]))),
           median_nearest_lidar_ms=1e3*np.median(nearest),worst_nearest_lidar_ms=1e3*np.max(nearest),
           verified_physical_origin="UNVERIFIED",map_world_transform="UNVERIFIED"))
    write(out/"REFERENCE_STAMP_AUDIT.csv",references)
    write(out/"FROZEN_RANGE_TRIGGER_CONTROL.csv",readrows(a.run/"summary/RANGE_LIMIT_CONTROL_RESULTS.csv"))

    screen=lambda r: float(r["weak_information_ratio"])<.05 and float(r["angle_to_map_x_deg"])<=15 and int(r["valid_associations"])>=24
    screen_intervals=[]
    for seg in intervals(visible,screen,10):
        screen_intervals.append(dict(start=seg[0]["frame"],end=seg[-1]["frame"],samples=len(seg),status="SUSTAINED_SCREEN" if len(seg)>=3 else "SHORT_SCREEN",
          sampled_span_s=(int(seg[-1]["stamp_ns"])-int(seg[0]["stamp_ns"]))/1e9,
          min_ratio=min(float(r["weak_information_ratio"]) for r in seg),
          max_angle_to_x_deg=max(float(r["angle_to_map_x_deg"]) for r in seg)))
    write(out/"NATIVE_REPLAY_SAMPLED_WEAK_INTERVALS.csv",screen_intervals)
    abnormal=[]
    for flag, cond in (("ZERO_ASSOCIATION",lambda r:int(r["supported"])==0),
                       ("SUPPORT_BELOW_75_PERCENT",lambda r:int(r["supported"])<.75*int(r["source"])),
                       ("NDT_REJECTED_CONVERGENCE",lambda r:int(r["converged"])==0)):
        for seg in intervals(rows,cond,1):
            abnormal.append(dict(flag=flag,first_frame=seg[0]["frame"],last_frame=seg[-1]["frame"],length=len(seg)))
    write(out/"NATIVE_REPLAY_ABNORMAL_INTERVALS.csv",abnormal or [dict(flag="NONE_OBSERVED",first_frame="",last_frame="",length=0)])
    log=(a.run/"full_stream.log").read_text()
    raw_trajectory=(legacy/"track/trajectory.csv").read_bytes()
    compact=out/"native_replay_map_poses.csv"
    poses=[]
    for row in rows:
        x=pose(row,"state")
        q=Rotation.from_euler("XYZ",x[3:]).as_quat()
        poses.append(dict(frame=row["frame"],stamp_ns=row["stamp_ns"],
            x_m=format(x[0],".9f"),y_m=format(x[1],".9f"),z_m=format(x[2],".9f"),
            qx=format(q[0],".10f"),qy=format(q[1],".10f"),qz=format(q[2],".10f"),qw=format(q[3],".10f")))
    write(compact,poses)
    with (out/"native_replay_map_poses.csv.gz").open("wb") as fh:
        with gzip.GzipFile(filename="",fileobj=fh,mode="wb",mtime=0) as g:
            g.write(compact.read_bytes())
    compact.unlink()
    shutil.copyfile(legacy/"visible_geometry.csv",out/"native_replay_sampled_geometry.csv")
    wall=re.search(r"Elapsed \(wall clock\)[^\n]*:\s+(\d+[:.\d]+)",log)
    elapsed=np.array([float(r["total_s"]) for r in rows])
    audit=dict(rows=len(rows),truncated_frames=[r["frame"] for r in written if None in r.values()],first_frame=rows[0]["frame"],last_frame=rows[-1]["frame"],geometry_samples=len(visible),
               original_trajectory_sha256=hashlib.sha256(raw_trajectory).hexdigest(),
               native_elapsed_s=dict(mean=float(elapsed.mean()),p95=float(np.quantile(elapsed,.95)),max=float(elapsed.max())),
               observed_seconds=(int(rows[-1]["stamp_ns"])-int(rows[0]["stamp_ns"]))/1e9,
               stream_status="READER_EOF_ERROR",log_wall=wall[1] if wall else None,
               update_counts=dict(Counter(row["updates"] for row in rows)),
               raw_point_times_audited=len(time),total_t1_selection_arms=len(selected))
    (out/"replay_audit.json").write_text(json.dumps(audit,indent=2)+"\n")

    frame=1350
    prefix=a.work/"early/f1350"
    points=np.loadtxt(prefix/"base.xyz")
    grid=Grid.load(prefix/"base.cells",1.)
    axis=np.array(json.loads(physical[frame]["weak_map_axis"]))
    basis=D@null_space(np.r_[axis,0.,0.,0.][None,:])
    seed=pose(trajectory[frame],"state")
    center=seed+basis@local(grid,points,basis,seed,np.arange(len(points))).x
    _,g,b,p,c=proj_terms(grid,center,points,basis)
    iu=np.triu_indices(5)
    features=np.column_stack((np.ones(len(points)),g,b[:,iu[0],iu[1]],p[:,iu[0],iu[1]]))
    scale=np.linalg.norm(features,axis=0)
    normalized=features/np.maximum(scale,1e-12)
    allpts=np.arange(len(points))
    rng=np.random.default_rng(45101)
    representative=rng.choice(allpts,96,replace=False)
    weights,_=nnls(normalized[representative].T,normalized.sum(0))
    use=weights>1e-10
    terms=[]
    for name,ids,w in (("FULL",allpts,np.ones(len(points))),
                       ("UNWEIGHTED_96",representative,np.ones(96)),
                       ("NONNEGATIVE_APPROXIMATION",representative[use],weights[use])):
        sol=local(grid,points,basis,center,ids,cells=c[ids],weights=w)
        total=w.sum()
        proxy=np.einsum("n,nij->ij",w,p[ids])/total
        terms.append(dict(arm=name,retained=len(ids),mass=total,shift_scaled=np.linalg.norm(sol.x),
             solver_success=sol.success,relative_moment_error=np.linalg.norm(w@normalized[ids]/total-normalized.mean(0))/np.linalg.norm(normalized.mean(0)),
             normalized_proxy_min_retention=eigvalsh(proxy,p.mean(0))[0]))
    write(out/"WEIGHTED_REPRESENTATIVES.csv",terms)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("run","work","output"):
        parser.add_argument(name,type=Path)
    bundle(parser.parse_args())
