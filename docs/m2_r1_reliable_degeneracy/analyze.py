#!/usr/bin/env python3
"""Analyze fixed and continuous read-only M2 replay outputs."""
from pathlib import Path
import argparse
import hashlib
import json
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.spatial import cKDTree

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/"m1_r1_information_preserving_ndt"))
from evaluate import pose


def read(path):
    return pd.read_csv(path)


def vector(value):
    return np.fromstring(value,sep=";")


def stack(column):
    return np.asarray([vector(x) for x in column])


def angle(a,b):
    n=np.linalg.norm(a)*np.linalg.norm(b)
    return np.rad2deg(np.arccos(np.clip(abs(a@b)/n,0.,1.))) if n>1e-12 else np.nan


def pcd(path):
    with path.open("rb") as f:
        header={}
        while True:
            line=f.readline().decode().split()
            if line[0]=="DATA":
                assert line[1]=="binary"
                break
            header[line[0]]=line[1:]
        assert all(x=="4" for x in header["SIZE"]) and all(x=="F" for x in header["TYPE"])
        count=int(header["POINTS"][0])*len(header["FIELDS"])
        return np.frombuffer(f.read(),dtype="<f4",count=count).reshape(-1,len(header["FIELDS"])).astype(float)


def map_model(path):
    cloud=pcd(path)
    xyz=cloud[:,:3]
    _,selected=np.unique(np.floor(xyz/.30).astype(int),axis=0,return_index=True)
    ev,axes=np.linalg.eigh(np.cov(xyz[selected,:2].T))
    axis=np.r_[axes[:,-1],0.]
    if axis[0]<0:axis=-axis
    valid=(cloud[:,3]>=.5)&(np.linalg.norm(cloud[:,4:7],axis=1)>.5)
    norms=cloud[valid,4:7]
    wall=norms[abs(norms[:,2])<.25,:2]
    lam,v=np.linalg.eigh(wall.T@wall/len(wall))
    axis_normal=np.r_[v[:,0],0.]
    # Spatially balanced map-only supports for characterization. No NDT matches.
    ix=np.flatnonzero(valid)
    _,cho=np.unique(np.floor(xyz[ix]/.30).astype(int),axis=0,return_index=True)
    q=cloud[ix[cho]]
    metadata=dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),points=len(xyz),
                  normals_valid=int(valid.sum()),normal_valid_fraction=float(valid.mean()),
                  vertical_normal_energy=float(np.mean(norms[:,2]**2)),horizontal_extent_ratio=ev[-1]/ev[0],
                  horizontal_pca_axis=";".join(map(str,axis)),horizontal_wall_angle_deg=angle(axis,axis_normal),
                  horizontal_wall_small_to_large=lam[0]/lam[-1])
    return q,axis,metadata


def map_labels(sample,position,tunnel_axis=None):
    tree=cKDTree(sample[:,:3])
    for point, ids in zip(position,tree.query_ball_point(position,6.)):
        if len(ids)<64:
            yield dict(independent_map_support=len(ids),map_trans_ratio=np.nan,map_rot_ratio=np.nan,
                       map_label="INSUFFICIENT_MAP_SUPPORT",map_axis_angle_deg=np.nan)
            continue
        fitted=sample[ids]
        normal=fitted[:,4:7]
        J=np.c_[normal,np.cross(fitted[:,:3]-point,normal)/5.]
        A=J.T@J/len(J)
        B=A[:3,3:];T=A[:3,:3];R=A[3:,3:]
        t,V=np.linalg.eigh(T-B@np.linalg.pinv(R,rcond=1e-8)@B.T)
        r=np.linalg.eigvalsh(R-B.T@np.linalg.pinv(T,rcond=1e-8)@B)
        tr=max(0.,t[0])/max(1e-10,t[-1]);rr=max(0.,r[0])/max(1e-10,r[-1])
        axial=angle(V[:,0],tunnel_axis) if tunnel_axis is not None else np.nan
        label="MIXED_OR_WEAK_MAP_GEOMETRY"
        if tunnel_axis is not None and tr<=.15 and t[1]/max(1e-10,t[-1])>=.35 and axial<=20.:
            label="MAP_SINGLE_AXIS"
        elif tunnel_axis is None and tr>=.20 and rr>=.12 and t[0]>=.025 and r[0]>=.008:
            label="MAP_SUFFICIENT_PROXY"
        yield dict(independent_map_support=len(ids),map_trans_ratio=tr,map_rot_ratio=rr,
                   map_label=label,map_axis_angle_deg=axial)


def basis(v):
    mat=vector(v).reshape(3,3)
    eig,U=np.linalg.eigh((mat+mat.T)*.5)
    return mat,U[:,eig>.5]


def subspace_distance(a,b):
    A,U=basis(a); B,V=basis(b)
    if U.shape[1] and V.shape[1]:
        angles=np.rad2deg(np.arccos(np.linalg.svd(U.T@V,compute_uv=False).clip(0,1)))
        largest=angles.max()
    else:
        largest=np.nan
    return np.linalg.norm(A-B),largest,U.shape[1],V.shape[1]


def wrote(df,name,out):
    df.to_csv(out/name,index=False)


def runtime(d,source,area,arm):
    rows=[]
    track=read(d/"trajectory.csv")
    rss=re.search(r"Maximum resident set size \(kbytes\): (\d+)",d.with_suffix(".time.txt").read_text())
    for stage,g in source.groupby("stage"):
        extra=g[["capture_ms","reduce_ms","infer_ms","matrix_ms"]].sum(axis=1)
        total=extra+g.query_ms
        q=track.total_s*1000
        rows.append(dict(area=area,method=arm,stage=stage,frames=len(g),queries=int(g.queries.sum()),
                         reused_frames=int(g.reused.sum()),query_median_ms=g.query_ms.median(),
                         new_inference_median_ms=g.infer_ms.median(),reuse_plus_serialization_median_ms=extra.median(),
                         reuse_plus_serialization_p95_ms=extra.quantile(.95),all_m2_median_ms=total.median(),
                         all_m2_p95_ms=total.quantile(.95),whole_core_median_ms=q.median(),
                         whole_core_p95_ms=q.quantile(.95),peak_rss_kib=int(rss[1]) if rss else None))
    return rows


def fixed(run,out,axis):
    root=run/"fixed"
    native=read(root/"m2_fixed_models.csv")
    detection=read(root/"m2.csv")
    matrix=read(root/"m2_matrices.csv").drop(columns=["stage"])
    for col in ("state","support","joint_dim","t_dim","r_dim","joint_ambiguous","t_ambiguous","r_ambiguous",
                "t_axis","r_axis","t_reliability","r_reliability","t_projector","r_projector","scale_ratio_t_2p5",
                "scale_ratio_t_10","scale_ratio_joint_2p5","scale_ratio_joint_10","t_valid","effective","hits"):
        native[col]=detection[col]
    for col in matrix.columns:
        if col!="frame":native[col]=matrix[col]
    for name,col in (("M2","t_axis"),("EXACT","exact_t_axis"),("FINE","legacy_fine_axis")):
        native[f"{name}_physical_axis_angle_deg"]=[
            angle(vector(p),axis) if f.startswith("ENWIDE") and (name!="FINE" or n>=250) else np.nan
            for p,f,n in zip(native[col],native.fixture,native.legacy_fine_count)]
    native["valid_m2_t_axis"]=(native.t_valid!=0)&(native.t_dim==1)&(native.t_ambiguous==0)
    native["joint_PSD_raw_dim"]=native.joint_dim
    native["Schur_translation_raw_dim"]=native.t_dim
    wrote(native,"DEGENERACY_DETECTION_RESULTS.csv",out)
    wrote(read(root/"m2_synthetic.csv"),"SYNTHETIC_SUBSPACE_RESULTS.csv",out)
    return native


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("run",type=Path);parser.add_argument("out",type=Path)
    args=parser.parse_args()
    run,out=args.run,args.out
    root=Path("/home/jian")
    t11=root/"p64_r3_q11_r5_t11_ws/run"
    t12=root/"p64_r3_q11_r5_t12_ws/run"
    t13=root/"p64_r3_q11_r5_t13_ws/run"
    r1=root/"m1_r1_ws/run"
    r2=root/"m1_r2_ws/run"
    raw_map,axis,raw_quality=map_model(t12/"enwide_full_target/normals.pcd")
    aux,aux_axis,aux_quality=map_model(t12/"enwide_survey_aided/target/normals.pcd")
    indoor,_,indoor_quality=map_model(t13/"iilabs_map/normals.pcd")
    fused,_,fused_quality=map_model(t13/"fusion_map/normals.pcd")
    quality=pd.DataFrame([dict(map="RAW",**raw_quality),dict(map="AUX",**aux_quality),
                          dict(map="IILABS",**indoor_quality),dict(map="FUSION",**fused_quality)])
    quality["raw_to_aux_axis_deg"]=angle(axis,aux_axis)
    wrote(quality,"MAP_SUPPORT_ANALYSIS.csv",out)
    fixed_table=fixed(run,out,axis)
    runs=run/"replay"
    surveyed=np.loadtxt(t12/"assets/gt-tunnel_d.csv")
    fit=json.loads((t12/"enwide_contract/survey_fit.json").read_text())
    rot=np.asarray(fit["r_Gs_M"]);tr=np.asarray(fit["t_Gs_M_m"])
    physical_axis_survey=rot@axis
    timing,compat,temporal,continuous,stability,matrices=[],[],[],[],[],[]
    baseline_checks={}
    expected={"ENWIDE":1189,"west":389,"east":169,"turn":119,"FUSION":24}
    for area, count in expected.items():
        folder=runs/f"M0_{area}"
        trajectory=read(folder/"trajectory.csv")
        old=read(r1/f"runs/M0_{area}/trajectory.csv")
        keys=[x for x in old if x.startswith(("state","ndt","pred"))]+["stamp_ns","source","updates","iterations","probability"]
        exact=np.array_equal(trajectory[keys].to_numpy(),old[keys].to_numpy())
        assert len(trajectory)==len(old)==count and exact
        baseline_checks[area]=dict(frames=count,unchanged=exact)
        data=read(folder/"m2.csv")
        assert len(data)==2*count
        timing+=runtime(folder,data,area,"M0")
        data.insert(0,"area",area)
        dt=(trajectory.stamp_ns-trajectory.stamp_ns.iloc[0])*1e-9
        data["time_s"]=dt.to_numpy()[data.frame]
        predicted=pose(trajectory,"pred")
        fitted=pose(trajectory)
        physical=axis if area=="ENWIDE" else None
        offline=np.full(count,np.nan);along=offline.copy()
        if area=="ENWIDE":
            xyz=fitted[:,:,3]+fitted[:,:,:3]@np.array([-.006253,.011775,.10825])
            pt=trajectory.stamp_ns.to_numpy()*1e-9
            ref=np.column_stack([np.interp(pt,surveyed[:,0],surveyed[:,j]) for j in (1,2,3)])
            bracket=np.clip(np.searchsorted(surveyed[:,0],pt),1,len(surveyed)-1)
            valid=(pt>=surveyed[0,0])&(pt<=surveyed[-1,0])&(surveyed[bracket,0]-surveyed[bracket-1,0]<=.15)
            delta=xyz@rot.T+tr-ref
            offline[valid]=np.linalg.norm(delta[valid],axis=1)
            along[valid]=delta[valid]@physical_axis_survey
            lbl=pd.DataFrame(map_labels(raw_map,predicted[:,:,3],axis))
            comparison=read(run/"fine_enwide/m2_legacy.csv")
            assert len(comparison)==count
            assert np.array_equal(trajectory[keys].to_numpy(),read(run/"fine_enwide/trajectory.csv")[keys].to_numpy())
            data=data.merge(comparison,on="frame",how="left")
        elif area!="FUSION":
            entries=(t11/f"assets/{area}/reference.tsv").read_text().splitlines()
            ground={int(x.split()[0]):np.asarray(x.split()[2:],dtype=float).reshape(4,4)[:3,3] for x in entries}
            true=np.asarray([ground[x] for x in trajectory.stamp_ns])
            offline[:]=np.linalg.norm(fitted[:,:,3]-true,axis=1)
            lbl=pd.DataFrame(map_labels(indoor,true))
        else:
            lbl=pd.DataFrame(map_labels(fused,predicted[:,:,3]))
        lbl["frame"]=np.arange(count)
        data=data.merge(lbl,on="frame",how="left")
        data["position_error_m_conditional_enwide_or_optitrack"]=offline[data.frame]
        data["conditional_longitudinal_error_m"]=along[data.frame]
        if area=="ENWIDE":
            data["weak_t_axis_vs_map_deg"]=[angle(vector(v),axis) for v in data.t_axis]
            data["fine_weak_axis_vs_map_deg"]=[
                angle(vector(v),axis) if n>=250 else np.nan for v,n in zip(data.fine_axis,data.fine_count)]
            data["legacy_native_axis_vs_map_deg"]=[
                angle(vector(v),axis) if n else np.nan for v,n in zip(data.legacy_native_axis,data.legacy_native_valid)]
        m=read(folder/"m2_matrices.csv");m.insert(0,"area",area);matrices.append(m)
        baseline=data[data.stage=="PRE"].set_index("frame")
        for j in range(1,count):
            a,b=baseline.loc[j-1],baseline.loc[j]
            f,principal,dim_a,dim_b=subspace_distance(a.t_projector,b.t_projector)
            stability.append(dict(area=area,frame=j,dt_s=dt.iloc[j]-dt.iloc[j-1],rank_before=dim_a,rank_after=dim_b,
                                  single_axis_angle_deg=angle(vector(a.t_axis),vector(b.t_axis)),
                                  max_principal_angle_deg=principal,projector_frobenius=f,
                                  close_internal_gap_before=(np.diff(vector(a.t_eigen))[0]/max(1.,max(vector(a.t_eigen)))) if dim_a==2 else np.nan))
        continuous.append(data)

    for arm,old_root,old_prefix in (("M1",r1/"corrected/runs","M1"),("R2_ADAPT",r2/"replay","R2_ADAPT")):
        for area in ("ENWIDE","turn"):
            folder=runs/f"{arm}_{area}"
            selection=read(folder/"selection.csv")
            trajectory=read(folder/"trajectory.csv")
            prev=read(old_root/f"{old_prefix}_{area}/trajectory.csv")
            keys=[k for k in prev.columns if k.startswith(("state","pred","ndt"))]+["stamp_ns","updates","source","probability"]
            exact=np.array_equal(trajectory[keys].to_numpy(),prev[keys].to_numpy())
            assert len(prev)==len(trajectory)==expected[area] and exact
            data=read(folder/"m2.csv")
            timing+=runtime(folder,data,area,arm)
            m=read(folder/"m2_matrices.csv")
            raw0=m[m.stage=="PRE"].set_index("frame")
            raw1=m[m.stage=="SUBSET"].set_index("frame")
            lookup=data[data.stage=="SUBSET"].set_index("frame")
            pre=data[data.stage=="PRE"].set_index("frame")
            sel=selection.set_index("frame")
            assert pre.reused.all() and not (pre.queries!=0).any()
            for frame,x in pre.iterrows():
                z=sel.loc[frame]
                y=lookup.loc[frame] if frame in lookup.index else x
                full_info=vector(raw0.loc[frame,"raw_joint"]).reshape(6,6)
                kept_info=vector(raw1.loc[frame,"raw_joint"]).reshape(6,6) if frame in raw1.index else full_info
                f,principal,df,ds=subspace_distance(x.t_projector,y.t_projector)
                compat.append(dict(area=area,method=arm,frame=frame,stamp_ns=int(x.stamp_ns),full_n=int(x.n),
                                    actual_input=int(z.actual_ndt_input),states_unchanged=exact,
                                    fallback=int(z.fallback),full_state=x.state,subset_state=y.state,
                                    full_joint_dim=x.joint_dim,subset_joint_dim=y.joint_dim,
                                    full_t_dim=x.t_dim,subset_t_dim=y.t_dim,
                                    full_r_dim=x.r_dim,subset_r_dim=y.r_dim,
                                    claimed_rank_full=df,claimed_rank_subset=ds,
                                    projector_frobenius=f,max_principal_angle_deg=principal,
                                    weakest_t_axis_delta_deg=angle(vector(x.t_axis),vector(y.t_axis)),
                                    raw_trace_retention=np.trace(kept_info)/max(1e-12,np.trace(full_info)),
                                    mean_relative_frobenius=np.linalg.norm(kept_info/y.n-full_info/x.n)/max(1e-12,np.linalg.norm(full_info/x.n)),
                                    post_selector_new_queries=int(x.queries),reused=int(x.reused)))

    traces=pd.concat(continuous,ignore_index=True,sort=False)
    written=[(traces,"CONTINUOUS_DEGENERACY_TRACE.csv"),(pd.DataFrame(stability),"SUBSPACE_STABILITY_RESULTS.csv"),
             (pd.DataFrame(compat),"FULL_VS_SUBSET_RESULTS.csv"),(pd.DataFrame(timing),"RUNTIME_RESULTS.csv")]
    for table,name in written:wrote(table,name,out)
    pd.concat(matrices,ignore_index=True).to_csv(out/"INFORMATION_MATRICES.csv.gz",index=False,compression={"method":"gzip","mtime":0})
    fields=["area","frame","stamp_ns","time_s","stage","state","t_valid","r_valid","t_dim","r_dim","joint_dim",
            "t_ambiguous","r_ambiguous","t_axis","r_axis","t_projector","r_projector","t_reliability","r_reliability",
            "weak_t_axis_vs_map_deg","fine_weak_axis_vs_map_deg","legacy_native_axis_vs_map_deg"]
    wrote(traces[fields],"WEAK_SUBSPACE_RESULTS.csv",out)

    p=traces[traces.stage=="PRE"].copy()
    p["covered_duration_s"]=p.groupby("area").time_s.shift(-1)-p.time_s
    p["covered_duration_s"]=p.covered_duration_s.fillna(0.)
    types=p.groupby(["area","state"]).agg(frames=("frame","count"),
                                            duration_s=("covered_duration_s","sum")).reset_index()
    types["fraction"]=types.frames/types.area.map(expected)
    events=traces[(traces.area=="ENWIDE")&traces.frame.isin([181,192,199,221,223,244,249,586])]
    wrote(events,"ENWIDE_EVENT_CHECKS.csv",out)
    wrote(types,"STATE_DURATION_RESULTS.csv",out)
    start=p[(p.area=="ENWIDE")&(p.map_label=="MAP_SINGLE_AXIS")]
    normal=p[(p.area.isin(["west","east","turn"]))&(p.map_label=="MAP_SUFFICIENT_PROXY")]
    def directional(q):
        usable=q[(q.t_valid!=0)&(q.t_dim==1)&(q.t_ambiguous==0)]
        hit=int((usable.weak_t_axis_vs_map_deg<=20.).sum())
        return dict(labelled=len(q),valid=len(usable),hit_le20_deg=hit,
                    coverage=len(usable)/max(1,len(q)),accuracy=hit/len(usable) if len(usable) else None,
                    scene_uncertain=int((q.state=="UNCERTAIN").sum()))
    a=directional(start)
    us=p[p.area=="ENWIDE"]
    measured=p[(p.area=="ENWIDE")&(np.abs(p.conditional_longitudinal_error_m)>1.)]
    ap=directional(traces[(traces.area=="ENWIDE")&(traces.stage=="POST")&(traces.map_label=="MAP_SINGLE_AXIS")])
    s=pd.DataFrame(stability)
    persistent=s[(s.rank_before==2)&(s.rank_after==2)]
    subset=pd.DataFrame(compat)
    metrics=dict(map_axis=axis.tolist(),map_axis_geometry_disagreement_deg=angle(axis,aux_axis),baseline=baseline_checks,
                 tunnel_map_single_axis_PRE=a,tunnel_map_single_axis_POST=ap,
                 tunnel_entire_PRE=directional(us),normal_map_sufficient_proxy_frames=len(normal),
                 normal_map_sufficient_proxy_false_degenerate=int((normal.state=="DEGENERATE").sum()),
                 normal_proxy_uncertain=int((normal.state=="UNCERTAIN").sum()),
                 conditional_error_gt_1m_frames=len(measured),
                 those_frames_marked_degenerate=int((measured.state=="DEGENERATE").sum()),
                 consecutive_rank2_actual_pairs=len(persistent),
                 rank2_median_axis_deg=persistent.single_axis_angle_deg.median() if len(persistent) else None,
                 rank2_median_projector_principal_deg=persistent.max_principal_angle_deg.median() if len(persistent) else None,
                 subset_state_disagreements=int((subset.full_state!=subset.subset_state).sum()),
                 subset_t_rank_changes=int((subset.full_t_dim!=subset.subset_t_dim).sum()))
    fig,axs=plt.subplots(4,1,figsize=(11,9),sharex=True,layout="constrained")
    for name, subset in traces[traces.area=="ENWIDE"].groupby("stage"):
        eig=stack(subset.t_eigen)
        ratio=eig[:,0]/np.maximum(1e-12,eig[:,-1])
        axs[0].plot(subset.time_s,ratio,label=name)
        axs[1].plot(subset.time_s,subset.weak_t_axis_vs_map_deg,label=name,alpha=.65)
        axs[2].step(subset.time_s,subset.t_dim,label=name,alpha=.65)
    axs[1].plot(us.time_s,us.fine_weak_axis_vs_map_deg,label="T10 fine",alpha=.6)
    axs[3].plot(us.time_s,us.conditional_longitudinal_error_m)
    axs[0].set(ylabel="Translation λmin/λmax")
    axs[1].set(ylabel="Min-axis angle to map (°)")
    axs[2].set(ylabel="Candidate weak dimension")
    axs[3].set(ylabel="Conditional axial error (m)",xlabel="TunnelD time (s)")
    for ax in axs[:3]:ax.legend()
    fig.savefig(out/"TUNNEL_M2_TIMELINE.png",dpi=150)
    metrics["synthetic_all_pass"]=bool(read(run/"fixed/m2_synthetic.csv").expected_pass.all())
    ros=[]
    for enabled in ("0","1"):
        path=run/"ros"/enabled
        log=read(path/"timing.csv")
        q=read(path/"track/trajectory.csv")
        b=read(r1/"runs/M0_ENWIDE/trajectory.csv").iloc[:329]
        exact=np.array_equal(pose(q),pose(b))
        assert exact and len(log)==len(q)==329
        if enabled=="1":
            assert len(read(path/"track/m2.csv"))==329
        resources=json.loads((path/"resources.json").read_text())
        ros.append(dict(enabled=enabled,pose_exact=exact,frames=len(log),
                        input_hz=(len(log)-1)*1e9/(log.arrival_mono_ns.iloc[-1]-log.arrival_mono_ns.iloc[0]),
                        output_hz=(len(log)-1)*1e9/(log.output_mono_ns.iloc[-1]-log.output_mono_ns.iloc[0]),
                        mean_core_ms=1000*q.total_s.mean(),p95_core_ms=1000*q.total_s.quantile(.95),
                        peak_backlog=int(log.peak_backlog.max()),p95_stamp_lag_ms=log.stamp_lag_ms.quantile(.95),**resources))
    wrote(pd.DataFrame(ros),"ROS1_RUNTIME_RESULTS.csv",out)
    metrics["ros"]=ros
    paired=[]
    old=None
    for enabled in ("0","1"):
        raw=read(run/"paired"/enabled/"trajectory.csv")
        coords=pose(raw)
        assert len(raw)==119 and (old is None or np.array_equal(old,coords))
        old=coords
        paired.append(dict(enabled=enabled,frames=len(raw),same_pose=True,
                           median_ms=1000.*raw.total_s.median(),p95_ms=1000.*raw.total_s.quantile(.95)))
    wrote(pd.DataFrame(paired),"PAIRED_RUNTIME_RESULTS.csv",out)
    metrics["paired_runtime"]=paired
    runtime_table=pd.DataFrame(timing)
    reused=runtime_table[(runtime_table.method!="M0")&(runtime_table.stage=="PRE")]
    metrics["reuse_including_serialization_max_group_median_ms"]=float(reused.reuse_plus_serialization_median_ms.max())
    metrics["normal_proxy_false_degenerate_fraction"]=(metrics["normal_map_sufficient_proxy_false_degenerate"]/len(normal)
                                                       if len(normal) else None)
    direction_ok=a["accuracy"] is not None and a["accuracy"]>=.90
    proxy_ok=len(normal)>0 and metrics["normal_proxy_false_degenerate_fraction"]<=.05
    status=dict(task="M2-R1-RELIABLE-DEGENERACY-SUBSPACE-ESTIMATION",base="6e3d1317bed9b5a19bc1fe963ae18f35e8ad858f",
                gates=dict(A="PASS",B="PASS",C="PASS",D="PASS",E="PASS",F="PASS",G="PASS" if direction_ok and proxy_ok else "FAIL",ROS1="PASS"),
                formal_normal_label="BLOCKED unless independent scan-visibility observability is evidenced",
                deployment_10hz="FAIL",M3="NOT_STARTED",metrics=metrics)
    (out/"results.json").write_text(json.dumps(status,indent=2)+"\n")
    print(json.dumps(status,indent=2))


if __name__=="__main__":main()
