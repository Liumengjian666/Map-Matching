#!/usr/bin/env python3
import argparse
import csv
import gzip
import json
from pathlib import Path
import re

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation

LEVER=np.array([-.006253,.011775,.10825])


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def write(path, rows):
    if not rows:
        raise ValueError(f"missing results {path}")
    with path.open("w",newline="") as f:
        w=csv.DictWriter(f,list(rows[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def packed(v):
    return np.fromstring(v,sep=";")


def data(folder):
    rows=read(folder/"trajectory.csv")
    m=lambda prefix: np.array([[float(row[f"{prefix}{i}{j}"]) for i in range(3) for j in range(4)] for row in rows]).reshape(-1,3,4)
    return rows,np.array([int(row["stamp_ns"]) for row in rows],dtype="int64"),m("state"),m("pred"),m("ndt")


def at(t, time):
    return int(np.abs(t-time).argmin())


def prism(mat):
    return mat[:,:,:3]@LEVER+mat[:,:,3]


def interp(t,ref):
    return np.column_stack([np.interp(t,ref[:,0],ref[:,j]) for j in (1,2,3)])


def bracket(t,ref):
    i=np.clip(np.searchsorted(ref[:,0],t),1,len(ref)-1)
    return (t>=ref[i-1,0])&(t<=ref[i,0])&(ref[i,0]-ref[i-1,0]<=.15)


def arr(v):
    return ";".join(f"{j:.12g}" for j in np.ravel(v))


def angle(x,y):
    if not np.linalg.norm(x) or not np.linalg.norm(y):
        return ""
    value=abs(x@y)/np.linalg.norm(x)/np.linalg.norm(y)
    return float(np.rad2deg(np.arccos(np.clip(value,0,1))))


def rmse(x):
    return float(np.sqrt(np.mean(x*x)))


def analyze(args):
    run,out,assets=args.run,args.out,args.t12
    mapfit=json.loads((assets/"enwide_contract/survey_fit.json").read_text())
    rot=np.array(mapfit["r_Gs_M"]); tr=np.array(mapfit["t_Gs_M_m"])
    longitudinal=np.array(mapfit["axis_Gs"])
    axis=rot.T@longitudinal
    ref=np.loadtxt(assets/"assets/gt-tunnel_d.csv")
    diagnostic=run/"diagnostics"
    rows_A, stamp, _, _, _=data(diagnostic/"A")
    t0=stamp[0]/1e9
    times=stamp/1e9-t0
    movement=[]
    for name, folder in {n:diagnostic/n for n in ("A","T10","C18","C20","C21","D20","K")}.items():
        rows, ns, state, _, _=data(folder)
        pos=prism(state)
        times_run=ns/1e9-t0
        g=interp(ns/1e9,ref)
        times_anchor=[18,20,21] if name in ("A","T10","K") else ([int(name[1:])] if name[0] in "CD" else [])
        for anchor in times_anchor:
            f0=np.searchsorted(times_run,anchor)-1
            for duration in (.5,1,2,5,10,13):
                f1=at(times_run,times_run[f0]+duration)
                ps=pos[f1]-pos[f0]; gt=g[f1]-g[f0]
                covered=bracket(ns[[f0,f1]]/1e9,ref).all()
                s=packed(read(folder/"states.csv")[f1]["post"])
                movement.append(dict(method=name,start_frame=f0,end_frame=f1,duration_s=times_run[f1]-times_run[f0],
                                     anchor_nominal_s=anchor,chord_m=np.linalg.norm(ps),ms60_chord_m=np.linalg.norm(gt),
                                     chord_error_m=abs(np.linalg.norm(ps)-np.linalg.norm(gt)),ms60_pair_covered=int(covered),
                                     longitudinal_m=ps@axis,ms60_longitudinal_m_conditional=gt@longitudinal,
                                     map_velocity_xyz=arr(s[3:6])))
    coin=np.loadtxt(run/"coin/poses.txt"); qs=Rotation.from_quat(coin[:,4:]).apply(LEVER)+coin[:,1:4]
    for anchor in (18,20,21):
        start=at(coin[:,0],t0+anchor)
        for dt in (.5,1,2,5,10,13):
            stop=at(coin[:,0],coin[start,0]+dt)
            gt=interp(coin[[start,stop],0],ref)
            chord=np.linalg.norm(qs[stop]-qs[start]); gt_chord=np.linalg.norm(gt[1]-gt[0])
            movement.append(dict(method="COIN-LIO",start_frame=start,end_frame=stop,duration_s=coin[stop,0]-coin[start,0],
                                 anchor_nominal_s=anchor,chord_m=chord,ms60_chord_m=gt_chord,
                                 chord_error_m=abs(chord-gt_chord),ms60_pair_covered=int(bracket(coin[[start,stop],0],ref).all()),
                                 longitudinal_m="",ms60_longitudinal_m_conditional="",map_velocity_xyz=""))
    write(out/"IMU_PROPAGATION_RESULTS.csv",movement)

    traces=[]; gain_matrices=[]
    for method in ("A","T10"):
        folder=diagnostic/method
        rows,ns,pose,pred,ndt=data(folder)
        states=read(folder/"states.csv")
        cov=read(folder/"diagnostics.csv")
        trace={int(x["frame"]):x for x in read(folder/"gain.csv")}
        for i in range(175,341):
            before,proposed,after=[packed(states[i][k]) for k in ("prev","pred","post")]
            C=packed(cov[i]["covariance_before"]).reshape(16,16)
            entry=trace[i]
            K=packed(entry["gain"]).reshape(16,7); nu=packed(entry["innovation"])
            upd=after-proposed
            axes=ndt[i,:,3]-pred[i,:,3]
            rot_q=lambda q: Rotation.from_quat(q[[1,2,3,0]])
            measured_speed=axis@proposed[3:6]
            d=upd[3:6]
            traces.append(dict(method=method,frame=i,time_s=(ns[i]-ns[0])/1e9,
                prev_pos=arr(before[:3]),pred_pos=arr(proposed[:3]),ndt_seed=arr(pred[i,:,3]),
                ndt_position=arr(ndt[i,:,3]),post_pos=arr(after[:3]),
                pre_velocity=arr(proposed[3:6]),post_velocity=arr(after[3:6]),
                pre_acc_bias=arr(proposed[10:13]),post_acc_bias=arr(after[10:13]),
                pre_gyro_bias=arr(proposed[13:16]),post_gyro_bias=arr(after[13:16]),
                pre_quat_wxyz=arr(proposed[6:10]),post_quat_wxyz=arr(after[6:10]),
                actual_state_correction=arr(upd),UKF_gain_vp_axis=float(axis@K[3:6,:3]@axis),
                UKF_gain_bp_axis=arr(K[10:16,:3]@axis),cov_position_velocity=arr(C[:3,3:6]),
                sigma_innovation=arr(nu),signed_weak_ndt_innovation_m=float(axes@axis),
                ndt_cross_innovation_m=float(np.linalg.norm(axes-axis*(axes@axis))),
                longitudinal_speed_pred_mps=measured_speed,longitudinal_speed_post_mps=float(after[3:6]@axis),
                dv_from_position_mps=float(axis@K[3:6,:3]@nu[:3]),
                dv_from_orientation_mps=float(axis@K[3:6,3:]@nu[3:]),
                dv_total_mps=float(axis@d),angle_correction_deg=np.rad2deg((rot_q(after[6:10])*rot_q(proposed[6:10]).inv()).magnitude()),
                gain_closure_max=float(np.max(np.abs(upd-K@nu))),native_reward=rows[i]["native_reward"],
                native_support=rows[i]["supported"],imu_count=rows[i]["imu_count"]))
            gain_matrices.append(dict(method=method,**entry))
    write(out/"STATE_UPDATE_TRACE.csv",traces)
    with gzip.open(out/"UKF_GAIN_MATRICES.csv.gz","wt",newline="") as file:
        w=csv.DictWriter(file,list(gain_matrices[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(gain_matrices)

    axes_rows=[]; profiles=[]
    for name,sub in (("aux","enwide_survey_continuous"),("raw","enwide_continuous")):
        for a in read(run/f"profiles_{name}.csv.axes"):
            n,f=packed(a["native_axis"]),packed(a["fine_axis"])
            e0,e1=packed(a["native_eigen"]),packed(a["fine_eigen"])
            H=packed(a["fine_hessian"]).reshape(6,6)
            conditional=H[:3,:3]-H[:3,3:]@np.linalg.solve(H[3:,3:]+1e-10*np.eye(3),H[3:,:3])
            axes_rows.append(dict(map=name,**a,native_vs_fine_deg=angle(n,f),
                                  native_vs_tunnel_deg=angle(n,axis),fine_vs_tunnel_deg=angle(f,axis),
                                  native_vs_filter_gravity_deg=angle(n,np.array([0.,0.,1.])),
                                  fine_vs_filter_gravity_deg=angle(f,np.array([0.,0.,1.])),
                                  native_gap_fraction=(e0[1]-e0[0])/max(e0.sum(),1e-12),
                                  fine_gap_fraction=(e1[1]-e1[0])/max(e1.sum(),1e-12),
                                  fine_Q=arr(conditional),fine_axis_supported=int(int(a["fine_hits"])>=250)))
        source_rows=read(assets/sub/"A/trajectory.csv")
        for p in read(run/f"profiles_{name}.csv"):
            i=int(p["frame"])
            pose=packed(p["pose"]).reshape(4,4)
            q=(pose[:3,:3]@LEVER+pose[:3,3])@rot.T+tr
            gt=interp(np.array([int(source_rows[i]["stamp_ns"])/1e9]),ref)[0]
            profiles.append(dict(map=name,**p,conditional_weak_error_m=float((q-gt)@longitudinal),
                                 conditional_position_error_m=float(np.linalg.norm(q-gt))))
    write(out/"DEGENERACY_AXIS_ANALYSIS.csv",axes_rows)
    write(out/"OBJECTIVE_PROFILE_RESULTS.csv",profiles)

    comparisons=[]; timings=[]; trajectories=[]
    arms={"ND":assets/"enwide_survey_continuous/A","ICP":assets/"enwide_survey_continuous/ICP",
          "GICP":assets/"enwide_survey_continuous/GICP","MRNDT":assets/"enwide_survey_continuous/MRNDT",
          **{i:assets/"enwide_recovery_diag"/i for i in ("D0","E0")},
          "T10":run/"runs/T10_ENWIDE","K":diagnostic/"K",
          "A_DESKEW":run/"runs/A_DESKEW","P":run/"runs/P_ENWIDE"}
    for name, folder in arms.items():
        rows,ns,poses,prediction,ndt=data(folder)
        pos=prism(poses)
        T=ns/1e9
        p=pos@rot.T+tr
        g=interp(T,ref); valid=bracket(T,ref); err=p-g
        weak=err@longitudinal
        cross=err-weak[:,None]*longitudinal
        events=read(folder/"t5_events.csv") if (folder/"t5_events.csv").is_file() else []
        for i, stamp_ns in enumerate(ns):
            trajectories.append(dict(method=name, frame=i, stamp_ns=stamp_ns, time_s=T[i]-t0,
                state_T_map_body_3x4=arr(poses[i]), prediction_T_map_body_3x4=arr(prediction[i]),
                ndt_T_map_body_3x4=arr(ndt[i]), prism_map_xyz_m=arr(pos[i]),
                ms60_survey_xyz_m=arr(g[i]) if valid[i] else "",
                conditional_longitudinal_error_m=weak[i] if valid[i] else "",
                conditional_cross_error_m=np.linalg.norm(cross[i]) if valid[i] else ""))
        for scope,end in (("prefix_33",33),("nearest_33s",33),("full",np.inf)):
            if scope=="full" and len(T)<1000:continue
            if scope=="nearest_33s" and len(T)<330:continue
            stop=at(T,t0+end) if np.isfinite(end) else len(T)-1
            if scope=="prefix_33" and T[stop]>t0+end:stop-=1
            first=at(T,t0+20)
            ids=np.flatnonzero(valid&(np.arange(len(T))<=stop))
            dp=float(np.linalg.norm(pos[stop]-pos[first]))
            dg=float(np.linalg.norm(g[stop]-g[first]))
            pairs=np.searchsorted(T,T+.95)
            eligible=np.flatnonzero(valid&(pairs<=stop)&(T[np.minimum(pairs,len(T)-1)]-T<1.05))
            eligible=eligible[valid[pairs[eligible]]]
            comparisons.append(dict(method=name,scope=scope,frames=stop+1,expected_input={"prefix_33":329,"nearest_33s":330,"full":1189}[scope],
                  reference_pairs=len(ids),position_rmse_m_conditional=rmse(np.linalg.norm(err[ids],axis=1)),
                  longitudinal_rmse_m_conditional=rmse(weak[ids]),cross_rmse_m_conditional=rmse(np.linalg.norm(cross[ids],axis=1)),
                  position_p95_m_conditional=np.quantile(np.linalg.norm(err[ids],axis=1),.95),
                  position_rpe_1s_m_conditional=rmse(np.linalg.norm(err[pairs[eligible]]-err[eligible],axis=1)),
                  chord_estimated_from_20s_m=dp,chord_ms60_from_20s_m=dg,chord_error_m=abs(dp-dg),
                  triggers=sum(int(x["trigger"]) for x in events[:stop+1]),
                  submitted_switches=sum(int(x["submitted_switch"]) for x in events[:stop+1])))
        msec=np.array([float(x["total_s"])*1000 for x in rows])
        peak=re.search(r"Maximum resident set size \(kbytes\): (\d+)",(folder.parent/(folder.name+".time.txt")).read_text())
        timings.append(dict(method=name,frames=len(msec),median_ms=np.median(msec),p95_ms=np.quantile(msec,.95),maximum_ms=msec.max(),
                            peak_rss_kib=peak[1] if peak else "",scope="CPU co-run; frozen and experimental frames"))
    write(out/"ALGORITHM_COMPARISON_RESULTS.csv",comparisons)
    write(out/"RUNTIME_RESULTS.csv",timings)
    with (out/"LOCALIZATION_TRAJECTORIES.csv.gz").open("wb") as archive:
        with gzip.GzipFile(fileobj=archive, mode="wb", filename="", mtime=0) as compressed:
            import io
            with io.TextIOWrapper(compressed, newline="") as f:
                writer=csv.DictWriter(f, list(trajectories[0]), lineterminator="\n")
                writer.writeheader()
                writer.writerows(trajectories)
    figures(out,run,assets,ref,rot,tr,longitudinal,axis,t0,traces,axes_rows,profiles,arms,coin,qs)


def figures(out,run,assets,ref,rot,tr,longitudinal,axis,t0,traces,axes_rows,profiles,arms,coin,qs):
    fig,ax=plt.subplots(3,1,figsize=(9,9),layout="constrained")
    _,ns,s,p,n=data(run/"diagnostics/A")
    tt=ns/1e9-t0
    i=at(tt,20)
    select=(tt>=18)&(tt<=34)
    for m,label in [(p,"IMU prediction"),(n,"NDT result"),(s,"UKF posterior")]:
        q=prism(m)
        ax[0].plot(tt[select],((q-q[i])@axis)[select],label=label)
    q=interp(ns/1e9,ref)
    ax[0].plot(tt[select],((q-q[i])@longitudinal)[select],label="MS60")
    ax[0].set_ylabel("Relative axial displacement (m)")
    ax[0].legend()
    for k in ("longitudinal_speed_pred_mps","longitudinal_speed_post_mps","dv_from_position_mps","dv_from_orientation_mps"):
        x=[a for a in traces if a["method"]=="A"]
        ax[1].plot([a["time_s"] for a in x],[a[k] for a in x],label=k)
    ax[1].set_ylabel("Velocity / correction (m/s)")
    ax[1].legend(fontsize=7)
    for name in ("raw","aux"):
        x=[a for a in axes_rows if a["map"]==name and a["fine_axis_supported"]]
        ax[2].plot([tt[int(a["frame"])] for a in x],[a["fine_vs_tunnel_deg"] for a in x],".-",label=f"{name}: fine")
    x=[a for a in axes_rows if a["map"]=="aux"]
    ax[2].plot([tt[int(a["frame"])] for a in x],[a["native_vs_tunnel_deg"] for a in x],".-",label="aux: native")
    ax[2].set(ylabel="Angle to tunnel axis (deg)",xlabel="Time (s)");ax[2].legend()
    fig.savefig(out/"STATE_AND_DEGENERACY.png",dpi=135)

    fig,ax=plt.subplots(2,2,figsize=(11,7),layout="constrained")
    for j,m in enumerate(("raw","aux")):
        for i,f in enumerate((221,244)):
            a=ax[j,i]
            for method in ("DIRECT7_FIXED","E0_SHARED","D0_PROFILE"):
                val=[r for r in profiles if r["map"]==m and int(r["frame"])==f and r["axis"]=="PHYSICAL" and r["profile"]==method]
                a.plot([float(x["u_m"]) for x in val],[float(x["ndt_cost"]) for x in val],label=method)
            a.set(title=f"{m}, frame {f}",xlabel="Weak translation (m)",ylabel="Native cost")
            a.legend(fontsize=7)
    fig.savefig(out/"OBJECTIVE_PROFILES.png",dpi=135)

    fig,ax=plt.subplots(2,2,figsize=(12,8),layout="constrained")
    for name in ("ND","ICP","GICP","T10","K","P"):
        _,ns,pos,_,_=data(arms[name])
        t=ns/1e9-t0
        p=prism(pos)@rot.T+tr
        err=(p-interp(ns/1e9,ref))
        ax[0,0].plot(p[:,0],p[:,1],label=name)
        ax[0,1].plot(t,err@longitudinal,label=name)
        y=t<=34
        ax[1,0].plot(t[y],(err@longitudinal)[y],label=name)
        ax[1,1].plot(t[y],np.linalg.norm(err[y]-(err[y]@longitudinal)[:,None]*longitudinal,axis=1),label=name)
    ax[0,0].plot(ref[:,1],ref[:,2],color="k",label="MS60")
    ax[0,0].set(title="Conditional survey XY",xlabel="X (m)",ylabel="Y (m)")
    ax[0,1].set(title="Whole-sequence longitudinal",xlabel="Time (s)",ylabel="Error (m)")
    ax[1,0].set(title="Difficult prefix",xlabel="Time (s)",ylabel="Longitudinal error (m)")
    ax[1,1].set(title="Difficult prefix transverse",xlabel="Time (s)",ylabel="Transverse error (m)")
    for a in ax.flat:a.legend(fontsize=7)
    fig.savefig(out/"TRAJECTORIES_AND_ERRORS.png",dpi=135)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("t12",type=Path)
    p.add_argument("out",type=Path)
    analyze(p.parse_args())
