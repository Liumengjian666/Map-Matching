#!/usr/bin/env python3
"""Reproduce M1 fixed-frame and public-dataset tables and figures."""
import argparse
import csv
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def unpack(x, shape):
    return np.fromstring(x, sep=";").reshape(shape)


def rms(x):
    return np.sqrt(np.mean(np.square(x)))


def deg(rotation):
    return np.rad2deg(Rotation.from_matrix(rotation).magnitude())


def pose(rows, prefix="state"):
    keys = [f"{prefix}{i}{j}" for i in range(3) for j in range(4)]
    return rows[keys].to_numpy().reshape(-1, 3, 4)


def write(frame, out, name):
    frame.to_csv(out/name, index=False)


def fixed(work, out):
    results = pd.read_csv(work/"fixed/fixed.csv")
    curves = pd.read_csv(work/"fixed/curves.csv")
    point_rows = pd.read_csv(work/"fixed/points.csv")
    references = results[results.method=="FULL"].set_index("frame")
    infos, slots, subset_stats = [], [], []
    for row in results.itertuples():
        full = references.loc[row.frame]
        t = unpack(row.end,(4,4))
        b = unpack(full.end,(4,4))
        base_curve = curves[(curves.frame==row.frame)&(curves.method=="FULL")].sort_values("reward",ascending=False)
        active = curves[(curves.frame==row.frame)&(curves.method==row.method)&
                        (curves.fraction==row.fraction)&(curves.seed==row.seed)]
        full_best, next_best = base_curve.iloc[:2].reward
        choice = active.loc[active.reward.idxmax(),"offset_m"]
        choice_full = base_curve.iloc[0].offset_m
        margin = full_best-next_best
        subset_stats.append(dict(frame=row.frame,method=row.method,fraction=row.fraction,seed=row.seed,
                                source_n=row.n,input_k=row.k,iterations=row.iterations,
                                converged=row.converged,full_converged=full.converged,
                                t_relative_m=np.linalg.norm(t[:3,3]-b[:3,3]),
                                r_relative_deg=deg(b[:3,:3].T@t[:3,:3]),
                                selector_ms=row.selection_ms,
                                ndt_ms=row.ndt_ms,total_fixed_ms=row.selection_ms+row.ndt_ms,
                                ndt_terminal_pose=row.end))
        infos.append(dict(frame=row.frame,method=row.method,fraction=row.fraction,seed=row.seed,
                          mean_worst_generalized=row.worst,weak_raw_retention=row.weak,
                          strong_raw_retention=np.fromstring(row.eig_subset,sep=";")[-1]*row.k/
                                               (np.fromstring(row.eig_full,sep=";")[-1]*row.n),
                          angle_gradient_deg=row.angle_deg,proxy_step_delta_scaled=row.step_error,
                          full_information=row.full_inorm,selected_information=row.subset_inorm,
                          full_eigenvalues=row.eig_full,selected_eigenvalues=row.eig_subset,
                          exact_native_euler_hessian=row.hessian_euler,exact_native_euler_gradient=row.gradient_euler))
        slots.append(dict(frame=row.frame,method=row.method,fraction=row.fraction,seed=row.seed,
                          full_best_offset_m=choice_full,subset_best_offset_m=choice,
                          full_margin=margin,major_ranking_change=bool(margin>.02 and choice!=choice_full),
                          curve_reward_rmse=rms(active.sort_values("offset_m").reward.to_numpy()-
                                                 base_curve.sort_values("offset_m").reward.to_numpy()),
                          proxy_native_mean_reward_abs_difference=row.score_error))
    info, slot, subs = map(pd.DataFrame,(infos,slots,subset_stats))
    write(info,out,"INFORMATION_RETENTION_RESULTS.csv")
    write(slot,out,"OBJECTIVE_PRESERVATION_RESULTS.csv")
    write(subs,out,"POINT_SELECTION_RESULTS.csv")
    write(curves,out,"OBJECTIVE_CURVES.csv")

    detail=[]
    for frame, group in point_rows.groupby("frame"):
        full=group[group.method=="FULL"].sort_values("id")
        xyz=full[["x","y","z"]].to_numpy()
        _, ids=cKDTree(xyz).query(xyz,k=16)
        neighbors=xyz[ids]
        centered=neighbors-neighbors.mean(axis=1,keepdims=True)
        values,basis=np.linalg.eigh(centered.transpose(0,2,1)@centered/16)
        enough=np.linalg.norm(neighbors[:,-1]-xyz,axis=1)<.45
        rough=values[:,0]/np.maximum(1e-12,values.sum(axis=1))
        wall=enough&(rough<.02)&(abs(basis[:,2,0])<.3)
        nonplanar=enough&(rough>.035)
        score=full.discriminative_proxy.to_numpy()
        top=(score>0)&(score>=np.quantile(score,.9))
        for (method,fraction,seed), trial in group.groupby(["method","fraction","seed"]):
            selected=trial.sort_values("id").retained.to_numpy().astype(bool)
            weak=full.weak_energy.to_numpy()
            occupied, inv=np.unique(np.floor(xyz/.8),axis=0,return_inverse=True)
            detail.append(dict(frame=frame,method=method,fraction=fraction,seed=seed,input_points=len(xyz),
                map_support_contract="source PCA proxy; no structure or visibility label",
                wall_proxy_count=wall.sum(),wall_proxy_retention=selected[wall].mean() if wall.any() else np.nan,
                nonplanar_proxy_count=nonplanar.sum(),
                nonplanar_proxy_retention=selected[nonplanar].mean() if nonplanar.any() else np.nan,
                native_offset_contrast_points=top.sum(),
                native_offset_contrast_retention=selected[top].mean() if top.any() else np.nan,
                native_offset_contrast_retained_mass=score[selected].sum()/score.sum(),
                physical_axis_retained_information=weak[selected].sum()/weak.sum(),
                source_grid_coverage=len(np.unique(inv[selected]))/len(occupied)))
        if frame=="ENWIDE_221":
            m=group[group.method=="M1"].sort_values("id")
            r=m.retained.to_numpy().astype(bool)
            fig,axes=plt.subplots(1,2,figsize=(10,4),layout="constrained")
            for ax, j, label in zip(axes,(1,2),("body y (m)","body z (m)")):
                ax.scatter(xyz[~r,0],xyz[~r,j],s=.6,c="#bb5b42",alpha=.5,label="Removed")
                ax.scatter(xyz[r,0],xyz[r,j],s=.65,c="#0b7b69",alpha=.6,label="Retained")
                ax.set(xlabel="body x (m)",ylabel=label,aspect="equal")
                ax.legend(markerscale=4)
            fig.savefig(out/"SELECTION_ENWIDE_221.png",dpi=150)
            view=m.copy()
            view["wall_proxy"]=wall
            view["nonplanar_proxy"]=nonplanar
            view["high_native_score_contrast"]=top
            write(view,out,"ENWIDE_221_POINT_MASK.csv")
    write(pd.DataFrame(detail),out,"MICRO_STRUCTURE_RETENTION_RESULTS.csv")
    mids=subs[(subs.method=="M1")&(subs.fraction==.5)]
    local=info[(info.method=="M1")&(info.fraction==.5)]
    rank=slot[(slot.method=="M1")&(slot.fraction==.5)]
    passes=int(((local.mean_worst_generalized>=.75)&(local.weak_raw_retention>=.375)).sum())
    gate=bool(passes>=.75*len(mids) and mids.t_relative_m.median()<=.10 and mids.r_relative_deg.median()<=1
              and not ((mids.full_converged==1)&(mids.converged==0)).any() and rank.major_ranking_change.sum()<=1)

    fig,axes=plt.subplots(2,2,figsize=(11,8),layout="constrained")
    for (method,fraction),r in subs[subs.method!="FULL"].groupby(["method","fraction"]):
        axes[0,0].scatter(fraction*100,r.t_relative_m.median()*1000,label=method if fraction==.2 else None)
        axes[0,1].scatter(r.total_fixed_ms.median(),r.t_relative_m.median()*1000,
                          label=f"{method} {fraction:.0%}",s=22)
    axes[0,0].set(xlabel="Retained native inputs (%)",ylabel="Median terminal shift (mm)",yscale="log")
    axes[0,1].set(xlabel="Fixed frame selector plus NDT (ms)",ylabel="Median terminal shift (mm)",yscale="log")
    axes[0,0].legend()
    axes[0,1].legend(fontsize=6,ncol=2)
    for method in ("FULL","M1","VOXEL","RANDOM","STABLE"):
        s=info[(info.frame=="ENWIDE_221")&(info.method==method)&(info.seed==7)&(info.fraction==(.5 if method!="FULL" else 1.))]
        axes[1,0].plot(range(1,7),np.fromstring(s.selected_eigenvalues.iloc[0],sep=";"),marker=".",label=method)
        q=curves[(curves.frame=="ENWIDE_221")&(curves.method==method)&(curves.seed==7)&(curves.fraction==(.5 if method!="FULL" else 1.))]
        axes[1,1].plot(q.offset_m,q.reward,label=method)
    axes[1,0].set(xlabel="Mode",ylabel="Mean PSD proxy eigenvalue",yscale="log")
    axes[1,1].set(xlabel="Physical axis offset (m)",ylabel="Native reward per source point")
    for ax in axes[1]: ax.legend(fontsize=7)
    fig.savefig(out/"FIXED_FRAME_COMPARISONS.png",dpi=150)
    return dict(pass_gate=gate,frames=len(mids),retention_passes=passes,major_rank_flips=int(rank.major_ranking_change.sum()),
                median_delta_m=mids.t_relative_m.median(),max_delta_m=mids.t_relative_m.max(),
                median_rotation_deg=mids.r_relative_deg.median(),median_generalized=local.mean_worst_generalized.median(),
                median_weak_raw=local.weak_raw_retention.median(),max_native_score_error=slot.proxy_native_mean_reward_abs_difference.max())


def runtime(folder, track, quality):
    ndt=pd.read_csv(folder/"t8_profile.csv")
    ndt=ndt[(ndt.stage=="native_ndt")&(ndt.metric=="wall")]
    elapsed=(track.total_s*1000).to_numpy()
    rss=re.search(r"Maximum resident set size \(kbytes\): (\d+)",folder.with_suffix(".time.txt").read_text())
    return dict(frames=len(track),selection_median_ms=quality.selection_ms.median(),selection_p95_ms=quality.selection_ms.quantile(.95),
                query_median_ms=quality.query_ms.median(),selection_queries=int(quality.queries.sum()),
                native_ndt_median_ms=(ndt.value/1e6).median(),core_median_ms=np.median(elapsed),
                core_mean_ms=elapsed.mean(),core_p95_ms=np.quantile(elapsed,.95),core_max_ms=elapsed.max(),
                peak_rss_kib=int(rss[1]) if rss else None)


def rotation_rpe(x,ref,start,stop):
    a=np.swapaxes(x[start,:,:3],1,2)@x[stop,:,:3]
    b=np.swapaxes(ref[start,:,:3],1,2)@ref[stop,:,:3]
    return rms(deg(np.swapaxes(b,1,2)@a))


def first_cross(times,mask):
    v=times[mask]
    return v[0] if len(v) else np.nan


def continuous(work,out,t11,t12):
    assets=t12/"assets"
    ref_survey=np.loadtxt(assets/"gt-tunnel_d.csv")
    fit=json.loads((t12/"enwide_contract/survey_fit.json").read_text())
    rotation=np.asarray(fit["r_Gs_M"])
    translation=np.asarray(fit["t_Gs_M_m"])
    longitudinal=np.asarray(fit["axis_Gs"])
    local, timings, trajectories, movement, adaptation=[],[],[],[],[]
    by_method={}
    areas={"west":389,"east":169,"turn":119,"ENWIDE":1189,"FUSION":24}
    for area, expected in areas.items():
        baseline=pd.read_csv(work/"runs"/f"M0_{area}"/"trajectory.csv")
        for method in ("M0","M1","OFF","RANDOM","VOXEL"):
            folder=work/"runs"/f"{method}_{area}"
            if not folder.is_dir(): continue
            track=pd.read_csv(folder/"trajectory.csv")
            assert len(track)==expected,(area,method,len(track))
            assert (track.updates<=1).all()
            ns=track.stamp_ns.to_numpy()
            assert np.array_equal(ns,baseline.stamp_ns)
            times=(ns-ns[0])*1.e-9
            state=pose(track)
            qpath=folder/"selection.csv"
            if qpath.exists():
                q=pd.read_csv(qpath)
                assert len(q)==len(track) and np.array_equal(q.stamp_ns,ns)
                assert (q.map_updates==track.updates).all()
            else:
                q=pd.DataFrame(dict(available=track.source,actual_ndt_input=track.source,
                                    selection_ms=0.,query_ms=0.,queries=0,fallback=0,worst=np.nan,weak=np.nan))
            mag=np.linalg.norm(state[:,:,3]-pose(baseline)[:,:,3],axis=1)
            record=dict(area=area,method=method,frames=len(track),expected=expected,
                        output_ratio=len(track)/expected,mean_ndt_input=q.actual_ndt_input.mean(),
                        input_fraction=q.actual_ndt_input.sum()/q.available.sum(),
                        fallback_frames=int(q.fallback.sum()),median_mean_generalized=q.worst.median(),
                        median_weak_raw_retention=q.weak.median(),pose_difference_from_M0_rms_m=rms(mag),
                        pose_difference_from_M0_max_m=mag.max())
            timings.append(dict(area=area,method=method,**runtime(folder,track,q)))
            err=np.full(len(ns),np.nan)
            along=err.copy(); across=err.copy()
            if area in ("west","east","turn"):
                entries=(t11/"assets"/area/"reference.tsv").read_text().splitlines()
                gt={int(line.split()[0]):np.asarray(line.split()[2:],dtype=float).reshape(4,4)[:3] for line in entries}
                reference=np.asarray([gt[id_] for id_ in ns])
                error=state[:,:,3]-reference[:,:,3]
                err=np.linalg.norm(error,axis=1)
                record.update(reference_protocol="OptiTrack fixed map",ate_rmse_m=rms(err),ate_p95_m=np.quantile(err,.95),
                              maximum_m=err.max(),rotation_rmse_deg=rms(deg(np.swapaxes(reference[:,:,:3],1,2)@state[:,:,:3])))
                pairs=np.searchsorted(times,times+.95)
                start=np.flatnonzero((pairs<len(times))&(times[np.minimum(pairs,len(times)-1)]-times<1.06))
                stop=pairs[start]
                e_s=np.einsum("nji,nj->ni",state[start,:,:3],state[stop,:,3]-state[start,:,3])
                e_r=np.einsum("nji,nj->ni",reference[start,:,:3],reference[stop,:,3]-reference[start,:,3])
                record.update(rpe_translation_1s_m=rms(np.linalg.norm(e_s-e_r,axis=1)),
                              rpe_rotation_1s_deg=rotation_rpe(state,reference,start,stop))
                if method in ("M0","M1"): by_method.setdefault(method,[]).append(err)
            elif area=="ENWIDE":
                timestamp=ns/1.e9
                g=np.column_stack([np.interp(timestamp,ref_survey[:,0],ref_survey[:,i]) for i in (1,2,3)])
                j=np.clip(np.searchsorted(ref_survey[:,0],timestamp),1,len(ref_survey)-1)
                valid=(timestamp>=ref_survey[0,0])&(timestamp<=ref_survey[-1,0])&(ref_survey[j,0]-ref_survey[j-1,0]<=.15)
                prism=state[:,:,3]+state[:,:,:3]@np.array([-.006253,.011775,.10825])
                delta=prism@rotation.T+translation-g
                err[valid]=np.linalg.norm(delta[valid],axis=1)
                along[valid]=delta[valid]@longitudinal
                across[valid]=np.linalg.norm(delta[valid]-along[valid,None]*longitudinal,axis=1)
                record.update(reference_protocol="MS60 chord rigid-invariant, coordinate metrics conditional",
                              ate_rmse_m=rms(err[valid]),ate_p95_m=np.quantile(err[valid],.95),maximum_m=np.max(err[valid]),
                              longitudinal_rmse_m=rms(along[valid]),transverse_rmse_m=rms(across[valid]),
                              first_conditional_error_above_half_m_after_18s=first_cross(times,(times>=18)&(err>.5)))
                for a,b in ((18,20),(20,33),(33,45),(45,60),(60,90)):
                    start=np.argmin(abs(times-a)); stop=np.argmin(abs(times-b))
                    c=np.linalg.norm(prism[stop]-prism[start]); s=np.linalg.norm(g[stop]-g[start])
                    mask=valid&(times>=a)&(times<=b)
                    movement.append(dict(method=method,start_frame=start,end_frame=stop,nominal_start_s=a,nominal_end_s=b,
                                         actual_start_s=times[start],actual_end_s=times[stop],
                                         reference_endpoints_supported=bool(valid[start] and valid[stop]),
                                         estimated_chord_m=c,ms60_chord_m=s,chord_error_m=abs(c-s),
                                         conditional_cross_rmse_m=rms(across[mask])))
            else:
                record.update(reference_protocol="historical paired FusionPortable, no absolute evaluation")
            for i,(m,ns_i) in enumerate(zip(state,ns)):
                trajectories.append(dict(area=area,method=method,stamp_ns=ns_i,time_s=times[i],
                      map_pose=";".join(f"{u:.12g}" for u in m.ravel()),
                      position_error_m=err[i],longitudinal_error_m=along[i],transverse_error_m=across[i],
                      ndt_input=int(q.actual_ndt_input.iloc[i]),total_ms=track.total_s.iloc[i]*1000.))
            if method=="M0" or method=="OFF":
                cols=[x for x in track if x.startswith(("state","pred","ndt"))]+["source","updates","iterations","probability"]
                adaptation.append(dict(area=area,arm=method,frames=len(track),available=expected,
                    raw_pose_and_statistics_identical_to_frozen=(track[cols].to_numpy()==baseline[cols].to_numpy()).all(),
                    max_updates=int(track.updates.max())))
            local.append(record)
    table=pd.DataFrame(local)
    timing=pd.DataFrame(timings)
    trace=pd.DataFrame(trajectories)
    motion=pd.DataFrame(movement)
    write(table,out,"LOCALIZATION_RESULTS.csv")
    write(timing,out,"RUNTIME_RESULTS.csv")
    write(pd.DataFrame(adaptation),out,"BASELINE_ADAPTATION_RESULTS.csv")
    write(motion,out,"ENWIDE_RELATIVE_MOTION.csv")
    trace.to_csv(out/"CONTINUOUS_TRAJECTORIES.csv.gz",index=False,compression={"method":"gzip","mtime":0})
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout="constrained")
    for (area,method),trial in trace[trace.method.isin(("M0","M1"))].groupby(["area","method"]):
        if area in ("ENWIDE","west"):
            mats=np.asarray([unpack(x,(3,4)) for x in trial.map_pose])
            ax=axes[0,0] if area=="ENWIDE" else axes[0,1]
            ax.plot(mats[:,0,3],mats[:,1,3],label=method)
            ax.set(title=area,xlabel="Body map x (m)",ylabel="Body map y (m)",aspect="equal")
            ax=axes[1,0] if area=="ENWIDE" else axes[1,1]
            field="longitudinal_error_m" if area=="ENWIDE" else "position_error_m"
            ax.plot(trial.time_s,trial[field],label=method)
            ax.set(xlabel="Elapsed sensor time (s)",
                   ylabel="Conditional axial error (m)" if area=="ENWIDE" else "OptiTrack position error (m)")
    for ax in axes.flat: ax.legend()
    fig.savefig(out/"CONTINUOUS_LOCALIZATION.png",dpi=150)
    baseline, reduced = (table[(table.method==m)&table.area.isin(("west","east","turn"))].set_index("area") for m in ("M0","M1"))
    r0,r1=(rms(np.concatenate(by_method[m])) for m in ("M0","M1"))
    a,b=(motion[(motion.method==m)&(motion.nominal_start_s==20)].iloc[0] for m in ("M0","M1"))
    accurate=bool(r1<=1.05*r0 and (reduced.ate_rmse_m<=1.05*baseline.ate_rmse_m).all())
    t0,t1=(trace[(trace.method==m)&trace.area.isin(("west","east","turn"))].total_ms.median() for m in ("M0","M1"))
    sel=trace[trace.method=="M1"].ndt_input.sum()
    full=trace[trace.method=="M0"].ndt_input.sum()
    return dict(independent_rmse_m_M0=r0,independent_rmse_m_M1=r1,independent_noninferiority=accurate,
                normal_median_ms_M0=t0,normal_median_ms_M1=t1,normal_reduction=1-t1/t0,
                matched_source_points_M0=int(full),matched_source_points_M1=int(sel),
                actual_point_reduction=1-sel/full,ENWIDE_MS60_chord_m=a.ms60_chord_m,
                ENWIDE_NDT_chord_m=a.estimated_chord_m,ENWIDE_M1_chord_m=b.estimated_chord_m,
                ENWIDE_NDT_chord_error_m=a.chord_error_m,ENWIDE_M1_chord_error_m=b.chord_error_m,
                ENWIDE_M1_cross_error_change_m=b.conditional_cross_rmse_m-a.conditional_cross_rmse_m,
                ENWIDE_new_severe=(bool(b.chord_error_m-a.chord_error_m>1.0 or
                                        b.conditional_cross_rmse_m-a.conditional_cross_rmse_m>.30)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--fixed-only",action="store_true")
    a=p.parse_args()
    result={"fixed":fixed(a.run,a.out)}
    if not a.fixed_only:
        result["continuous"]=continuous(a.run,a.out,Path("/home/jian/p64_r3_q11_r5_t11_ws/run"),
                                        Path("/home/jian/p64_r3_q11_r5_t12_ws/run"))
    (a.out/"MEASUREMENTS.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))
