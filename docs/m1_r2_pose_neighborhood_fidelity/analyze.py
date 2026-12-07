#!/usr/bin/env python3
from pathlib import Path
import argparse
import json
import re
import shutil
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/"m1_r1_information_preserving_ndt"))
from evaluate import deg, pose, rms, rotation_rpe


def save(data, name, dest):
    data.to_csv(dest/name,index=False)


def packed(value):
    return np.fromstring(value,sep=";")


def audit(run,out,original):
    r=run/"common_state"
    branch=pd.read_csv(r/"branch.csv")
    forecast=pd.read_csv(r/"forecast.csv")
    original_track=pd.read_csv(original/"run/runs/M0_ENWIDE/trajectory.csv")
    rerun=pd.read_csv(r/"trajectory.csv")
    assert len(branch)==48 and len(forecast)==48 and len(rerun)==1189
    keys=[x for x in rerun.columns if x.startswith(("state","pred","ndt"))]+["stamp_ns","source","updates"]
    assert np.array_equal(original_track[keys].to_numpy(),rerun[keys].to_numpy())
    # Independently check the full-point fork follows the unchanged production state.
    fork=branch[branch.method=="FULL"]
    for row in fork.itertuples():
        reference=pose(rerun.iloc[[row.frame]])[0]
        terminal=packed(row.terminal).reshape(4,4)
        pose_track=pose(rerun.iloc[[row.frame]],"ndt")[0]
        assert np.allclose(terminal[:3],pose_track,atol=2e-6,rtol=0)
        prediction=forecast[(forecast.origin==row.frame)&(forecast.method=="FULL")].iloc[0]
        next_rerun=pose(rerun.iloc[[prediction.target_frame]],"pred")[0,:,3]
        assert np.allclose(packed(prediction["mean"])[:3],next_rerun,atol=2e-6,rtol=0)
        assert np.allclose(packed(row.posterior)[:3],reference[:,3],atol=2e-6,rtol=0)
    branch=branch.merge(forecast,left_on=["frame","method"],right_on=["origin","method"])
    comparisons=[]
    for frame, group in branch.groupby("frame"):
        ref=group[group.method=="FULL"].iloc[0]
        full_prior=packed(ref.prior)
        for row in group.itertuples():
            assert np.array_equal(full_prior,packed(row.prior))
            post=packed(row.posterior)-packed(ref.posterior)
            after=packed(row.mean)-packed(ref["mean"])
            rot_ref=packed(ref.posterior)[6:10]
            rot=packed(row.posterior)[6:10]
            cosine=abs(rot_ref@rot)/np.linalg.norm(rot_ref)/np.linalg.norm(rot)
            comparisons.append(dict(frame=frame,method=row.method,
                                    posterior_position_delta_m=np.linalg.norm(post[:3]),
                                    posterior_speed_delta_mps=np.linalg.norm(post[3:6]),
                                    posterior_attitude_delta_deg=np.rad2deg(2*np.arccos(np.clip(cosine,0,1))),
                                    next_prior_position_delta_m=np.linalg.norm(after[:3]),
                                    next_prior_velocity_delta_mps=np.linalg.norm(after[3:6])))
    branch=branch.merge(pd.DataFrame(comparisons),on=["frame","method"])
    save(branch,"COMMON_STATE_BRANCH_RESULTS.csv",out)
    save(pd.read_csv(r/"association.csv"),"ASSOCIATION_CHANGE_RESULTS.csv",out)
    f=pd.read_csv(r/"fidelity.csv")
    save(f,"OBJECTIVE_FIDELITY_RESULTS.csv",out)

    candidates=[]
    def characterize(df,key,treatment):
        for (frame,method,path), values in df.groupby([key,"method","path"]):
            ranked=values.sort_values(["full_reward","u"],ascending=[False,True])
            first,second=ranked.iloc[0],ranked.iloc[1]
            subset_best=values.sort_values(["subset_reward","u"],ascending=[False,True]).iloc[0]
            gap=first.full_reward-second.full_reward
            err_a=first.subset_reward-first.full_reward
            err_b=second.subset_reward-second.full_reward
            candidates.append(dict(dataset=treatment,frame=frame,method=method,path=path,
                full_best_u=first.u,subset_best_u=subset_best.u,full_top2_gap=gap,
                sampled_error_bound_for_top2=abs(err_a)+abs(err_b),
                sampled_sufficient_top2=gap>abs(err_a)+abs(err_b),
                top2_reversed=first.subset_reward<second.subset_reward,
                top1_changed=first.u!=subset_best.u,historical_large_gap_flip=gap>.02 and first.u!=subset_best.u,
                curve_rmse=rms(values.subset_reward-values.full_reward),
                max_gradient_error_magnitude=(np.abs(values.get("weak_gradient_error",values.get("subset_weak_gradient",0)-values.get("full_weak_gradient",0)))).max()))
    characterize(f,"frame","COMMON_STATE")
    fixed=pd.read_csv(run/"fixed/fixed.csv")
    profile=pd.read_csv(run/"fixed/profile.csv")
    characterize(profile,"frame","FIXED_MATCH")
    save(pd.DataFrame(candidates),"LOCAL_RANKING_RESULTS.csv",out)
    save(fixed,"FIXED_MATCH_RESULTS.csv",out)
    save(profile,"FIXED_OBJECTIVE_RESULTS.csv",out)
    figs,axs=plt.subplots(2,2,figsize=(11,7),layout="constrained")
    for frame,ax in zip((222,249,373,838),axs.flat):
        view=f[(f.frame==frame)&(f.path=="WEAK_TRANSLATION")]
        for method,s in view.groupby("method"):
            ax.plot(s.u,s.subset_reward-s.full_reward.iloc[0],".-",label=method)
        ax.set(title=f"TunnelD frame {frame}",xlabel="Native PSD weak translation (m)",ylabel="Shifted NDT reward/point")
        ax.legend(fontsize=8)
    figs.savefig(out/"OBJECTIVE_AND_ASSOCIATION.png",dpi=135)
    risk=branch[branch.method=="M1"]
    end=f[(f.method=="M1")&(f.path=="OPTIMIZER_CHORD")&(f.u==1)]
    return dict(common_frames=len(fork),m0_replay_exact=True,
        median_terminal_delta_m=risk.terminal_delta_m.median(),
        worst_terminal_delta_m=risk.terminal_delta_m.max(),
        maximum_next_prior_delta_m=risk.next_prior_position_delta_m.max(),
        maximum_end_path_weak_grad_error=float(end.weak_gradient_error.abs().max()),
        fixed=json.loads((run/"fixed_gate.json").read_text()))


def common_input(folder):
    return pd.read_csv(folder/"trajectory.csv")


def experiment(run,out,original,t11,t12):
    surveyed=np.loadtxt(t12/"assets/gt-tunnel_d.csv")
    fit=json.loads((t12/"enwide_contract/survey_fit.json").read_text())
    rot=np.asarray(fit["r_Gs_M"])
    trans=np.asarray(fit["t_Gs_M_m"])
    axis=np.asarray(fit["axis_Gs"])
    leap=np.array([-.006253,.011775,.10825])
    series=[]; timing=[]; relative=[]; trace=[]; budgets=[]
    results={}; shared={}
    methods=("M0","R1","R2_FIXED","R2_ADAPT")
    groups={"west":389,"east":169,"turn":119,"ENWIDE":1189,"FUSION":24}
    for area,n in groups.items():
        base_folder=original/"run/runs"/f"M0_{area}"
        baseline=common_input(base_folder)
        keys=[k for k in baseline.columns if k.startswith("state")]
        timestamp=baseline.stamp_ns.to_numpy()
        time=(timestamp-timestamp[0])*1e-9
        ground=None
        if area in ("west","east","turn"):
            g=(t11/"assets"/area/"reference.tsv").read_text().splitlines()
            absolute={int(line.split()[0]):np.array(line.split()[2:],dtype=float).reshape(4,4)[:3] for line in g}
            ground=np.array([absolute[i] for i in timestamp])
        for method in methods:
            if method=="M0":
                folder=base_folder
            elif method=="R1":
                folder=original/"run/corrected/runs"/f"M1_{area}"
            else:
                folder=run/"replay"/f"{method}_{area}"
            records=common_input(folder)
            assert len(records)==n and np.array_equal(records.stamp_ns,timestamp)
            assert (records.updates==1).all()
            estimated=pose(records)
            difference=np.linalg.norm(estimated[:,:,3]-pose(baseline)[:,:,3],axis=1)
            err=np.full(n,np.nan); longitudinal=err.copy(); transverse=err.copy()
            costs=records.total_s.to_numpy()*1000.
            selected_file=folder/"selection.csv"
            selected=pd.read_csv(selected_file) if selected_file.is_file() else pd.DataFrame({
                "stamp_ns":timestamp,"available":records.source,"actual_ndt_input":records.source,
                "selection_ms":0.,"query_ms":0.,"queries":0,"fallback":0,"worst":np.nan,"weak":np.nan})
            assert np.array_equal(selected.stamp_ns,timestamp)
            if "map_updates" in selected:
                assert np.array_equal(selected.map_updates,records.updates)
            if "budget" not in selected:
                selected["budget"]=1. if method=="M0" else np.where(selected.fallback==1,1.,.5)
            for budget, r in selected.groupby("budget"):
                budgets.append(dict(area=area,method=method,budget=budget,frames=len(r),
                                     available=r.available.sum(),selected=r.actual_ndt_input.sum(),
                                     full_fallbacks=r.fallback.sum(),selection_ms_median=r.selection_ms.median(),
                                     candidate_total_queries=r.queries.sum()))
            r=selected.copy()
            r.insert(0,"method",method);r.insert(0,"area",area)
            series.append(r)
            native=pd.read_csv(folder/"t8_profile.csv")
            native=native[(native.stage=="native_ndt")&(native.metric=="wall")].value/1e6
            rss=re.search(r"Maximum resident set size \(kbytes\): (\d+)",folder.with_suffix(".time.txt").read_text())
            timing.append(dict(area=area,method=method,median_total_ms=np.median(costs),mean_total_ms=np.mean(costs),
                               p95_total_ms=np.quantile(costs,.95),maximum_total_ms=max(costs),
                               native_median_ms=native.median(),selection_ms_median=selected.selection_ms.median(),
                               query_ms_median=selected.query_ms.median(),queries_total=int(selected.queries.sum()),
                               peak_rss_kib=int(rss[1]) if rss else None))
            info=dict(area=area,method=method,frames=n,expected=groups[area],output_ratio=n/groups[area],
                      converged=int(records.converged.sum()),map_updates=int(records.updates.sum()),
                      retained=selected.actual_ndt_input.sum(),available=selected.available.sum(),
                      actual_reduction=1-selected.actual_ndt_input.sum()/selected.available.sum(),
                      mean_pose_delta_m=np.mean(difference),rmse_pose_delta_m=rms(difference),max_pose_delta_m=max(difference))
            if ground is not None:
                err=np.linalg.norm(estimated[:,:,3]-ground[:,:,3],axis=1)
                pairs=np.searchsorted(time,time+.95)
                start=np.flatnonzero((pairs<n)&(time[np.minimum(pairs,n-1)]-time<1.06))
                stop=pairs[start]
                def displacement(x):
                    return np.einsum("nji,nj->ni",x[start,:,:3],x[stop,:,3]-x[start,:,3])
                info.update(reference="OptiTrack independent fixed map",
                            ate_rmse_m=rms(err),ate_p95_m=np.quantile(err,.95),ate_max_m=max(err),
                            rotation_rmse_deg=rms(deg(np.swapaxes(ground[:,:,:3],1,2)@estimated[:,:,:3])),
                            rpe_translation_1s_m=rms(np.linalg.norm(displacement(estimated)-displacement(ground),axis=1)),
                            rpe_rotation_1s_deg=rotation_rpe(estimated,ground,start,stop))
                results.setdefault(method,[]).append(err)
                shared.setdefault(method,[]).append(costs)
            elif area=="ENWIDE":
                pt=timestamp/1e9
                upper=np.clip(np.searchsorted(surveyed[:,0],pt),1,len(surveyed)-1)
                covered=(pt>=surveyed[0,0])&(pt<=surveyed[-1,0])&(surveyed[upper,0]-surveyed[upper-1,0]<=.15)
                reference=np.column_stack([np.interp(pt,surveyed[:,0],surveyed[:,i]) for i in (1,2,3)])
                prism=estimated[:,:,3]+estimated[:,:,:3]@leap
                error=prism@rot.T+trans-reference
                err[covered]=np.linalg.norm(error[covered],axis=1)
                longitudinal[covered]=error[covered]@axis
                transverse[covered]=np.linalg.norm(error[covered]-longitudinal[covered,None]*axis,axis=1)
                info.update(reference="MS60 rigid-invariant relative motion; coordinate errors conditional",
                            ate_rmse_m=rms(err[covered]),ate_p95_m=np.quantile(err[covered],.95),
                            ate_max_m=max(err[covered]),transverse_rmse_m=rms(transverse[covered]),
                            longitudinal_rmse_m=rms(longitudinal[covered]))
                for a,b in ((18,20),(20,33),(33,45),(45,60),(60,90)):
                    start=np.argmin(abs(time-a));stop=np.argmin(abs(time-b))
                    c=np.linalg.norm(prism[stop]-prism[start])
                    g=np.linalg.norm(reference[stop]-reference[start])
                    window=covered&(time>=a)&(time<=b)
                    relative.append(dict(method=method,start_s=a,end_s=b,start_frame=start,end_frame=stop,
                        time_start_s=time[start],time_end_s=time[stop],supported_both=bool(covered[start] and covered[stop]),
                        estimated_chord_m=c,ms60_chord_m=g,chord_error_m=abs(c-g),
                        conditional_transverse_rmse_m=rms(transverse[window]),pose_delta_from_M0_rmse_m=rms(difference[window])))
            else:
                info.update(reference="historical FusionPortable paired M0; no absolute evaluation")
            results_dict=info
            trace.append(pd.DataFrame(dict(area=area,method=method,stamp_ns=timestamp,time_s=time,
                xyz_map=records[[f"state{i}3" for i in range(3)]].apply(lambda x:";".join(f"{v:.12g}" for v in x),axis=1),
                pose_map_3x4=records[keys[:12]].apply(lambda x:";".join(f"{v:.12g}" for v in x),axis=1),
                conditional_or_optitrack_error_m=err,conditional_longitudinal_m=longitudinal,
                conditional_transverse_m=transverse,pose_delta_M0_m=difference,
                input_n=selected.actual_ndt_input,core_ms=costs)))
            timing[-1]["available"]=info["available"];timing[-1]["retained"]=info["retained"]
            # Preserve the common stream's selection and frame outputs separately.
            if "localization" not in results: results["localization"]=[]
            results["localization"].append(results_dict)
    local=pd.DataFrame(results.pop("localization"))
    runtime=pd.DataFrame(timing)
    relative=pd.DataFrame(relative)
    trajectories=pd.concat(trace,ignore_index=True)
    save(local,"LOCALIZATION_RESULTS.csv",out)
    save(runtime,"RUNTIME_RESULTS.csv",out)
    save(relative,"ENWIDE_RELATIVE_MOTION.csv",out)
    save(pd.DataFrame(budgets),"ADAPTIVE_BUDGET_RESULTS.csv",out)
    pd.concat(series,ignore_index=True,sort=False).to_csv(out/"FRAME_BUDGET_TRACE.csv.gz",index=False,compression={"method":"gzip","mtime":0})
    trajectories.to_csv(out/"CONTINUOUS_TRAJECTORIES.csv.gz",index=False,compression={"method":"gzip","mtime":0})

    fig,ax=plt.subplots(2,1,figsize=(10,7),layout="constrained")
    for method,r in trajectories[trajectories.area=="ENWIDE"].groupby("method"):
        ax[0].plot(r.time_s,r.conditional_longitudinal_m,label=method)
        ax[1].plot(r.time_s,r.pose_delta_M0_m,label=method)
    for q in ax:
        for cut in [18,20,33,45,60,90]: q.axvline(cut,color=".85",lw=.6)
        q.legend()
    ax[0].set(ylabel="Conditional axial error (m)")
    ax[1].set(ylabel="Displacement from M0 (m)",xlabel="Scan time (s)")
    fig.savefig(out/"TUNNEL_TRAJECTORY_COMPARISON.png",dpi=140)

    summary={}
    base=local[local.method=="M0"].set_index("area")
    early=relative[relative.method=="M0"].set_index("start_s")
    for method in methods:
        a=local[local.method==method].set_index("area")
        w=relative[relative.method==method].set_index("start_s")
        conditional=w.conditional_transverse_rmse_m-early.conditional_transverse_rmse_m
        deviations=w.chord_error_m-early.chord_error_m
        fus=a.loc["FUSION","max_pose_delta_m"]
        independent=["west","east","turn"]
        summary[method]=dict(
            normal_ate_rmse_m=float(rms(np.concatenate(results[method]))),
            independent_accuracy_pass=bool(rms(np.concatenate(results[method]))<=1.05*rms(np.concatenate(results["M0"])) and
                   (a.loc[independent,"ate_rmse_m"]<=1.05*base.loc[independent,"ate_rmse_m"]).all()),
            normal_median_core_ms=float(np.median(np.concatenate(shared[method]))),
            normal_core_time_reduction=float(1-np.median(np.concatenate(shared[method]))/np.median(np.concatenate(shared["M0"]))),
            normal_point_reduction=float(1-a.loc[independent,"retained"].sum()/a.loc[independent,"available"].sum()),
            total_point_reduction=float(1-a.retained.sum()/a.available.sum()),
            tunnel_chord_error_changes_m={str(x):float(v) for x,v in deviations.items()},
            tunnel_stage_limit_pass=bool((deviations<=1.).all()),
            tunnel_conditional_cross_limit_pass=bool((conditional<=.30).all() and
                   a.loc["ENWIDE","transverse_rmse_m"]-base.loc["ENWIDE","transverse_rmse_m"]<=.30),
            tunnel_conditional_position_rmse_m=float(a.loc["ENWIDE","ate_rmse_m"]),
            fusion_max_drift_from_M0_m=float(fus),fusion_preservation_pass=bool(fus<=.03))
    return summary


def ros_metrics(run,out,original):
    shapes=[]
    for mode,method,f in (("OFF","M0",original/"run/runs/M0_ENWIDE"),
                          ("M1","R1",original/"run/corrected/runs/M1_ENWIDE"),
                          ("R2_ADAPT","R2_ADAPT",run/"replay/R2_ADAPT_ENWIDE")):
        folder=run/"ros"/mode
        log=pd.read_csv(folder/"timing.csv")
        track=pd.read_csv(folder/"track/trajectory.csv")
        offline=pd.read_csv(f/"trajectory.csv").iloc[:len(log)]
        assert len(log)==len(track)==329 and np.array_equal(log.stamp_ns,offline.stamp_ns)
        same=np.all(pose(track)==pose(offline),axis=(1,2))
        resource=json.loads((folder/"resources.json").read_text())
        out_hz=(len(log)-1)*1e9/(log.output_mono_ns.iloc[-1]-log.output_mono_ns.iloc[0])
        in_hz=(len(log)-1)*1e9/(log.arrival_mono_ns.iloc[-1]-log.arrival_mono_ns.iloc[0])
        shapes.append(dict(method=method,frames=len(track),offline_bitwise_pose_match=int(same.sum()),
                   input_hz=in_hz,output_hz=out_hz,mean_core_ms=track.total_s.mean()*1e3,
                   core_p95_ms=track.total_s.quantile(.95)*1e3,p95_end_to_end_ms=log.latency_ms.quantile(.95),
                   max_backlog=int(log.peak_backlog.max()),p95_stamp_lag_ms=log.stamp_lag_ms.quantile(.95),**resource))
        shutil.copyfile(run/"ros"/f"{mode}.rviz.txt",out/f"RVIZ_{mode}.txt")
    save(pd.DataFrame(shapes),"ROS1_RUNTIME_RESULTS.csv",out)
    return shapes


def main():
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--audit-only",action="store_true")
    args=p.parse_args()
    root=Path("/home/jian")
    original=root/"m1_r1_ws"
    s=audit(args.run,args.out,original)
    if args.audit_only:
        print(json.dumps(s,indent=2))
        return
    c=experiment(args.run,args.out,original,root/"p64_r3_q11_r5_t11_ws/run",
                 root/"p64_r3_q11_r5_t12_ws/run")
    g=ros_metrics(args.run,args.out,original)
    paired=[]
    for name,arm in (("M0","OFF"),("R1","M1"),("R2_FIXED","R2_FIXED"),("R2_ADAPT","R2_ADAPT")):
        q=common_input(args.run/"paired"/arm)
        assert len(q)==119
        paired.append(dict(method=name,frames=len(q),median_ms=q.total_s.median()*1000.,
                           p95_ms=q.total_s.quantile(.95)*1000.,mean_ms=q.total_s.mean()*1000.))
    save(pd.DataFrame(paired),"PAIRED_RUNTIME_RESULTS.csv",args.out)
    accepted=[]
    for arm in ("R2_FIXED","R2_ADAPT"):
        t=c[arm]
        if all((t["independent_accuracy_pass"],t["normal_core_time_reduction"]>=.3,t["normal_point_reduction"]>=.5,
                t["total_point_reduction"]>=.5,t["tunnel_stage_limit_pass"],t["tunnel_conditional_cross_limit_pass"],
                t["fusion_preservation_pass"])):
            accepted.append(arm)
    value=dict(task="M1-R2-POSE-NEIGHBORHOOD-FIDELITY-AND-ADAPTIVE-POINT-REDUCTION",
               base_commit="1d7e72e1a71ff256bb8c8015c40539f9d274fe9b",
               gates=dict(A="PASS",B="PASS",C="PASS",D=s["fixed"]["gate"],E="PASS",
                          F="PASS" if accepted else "FAIL",ROS1="PASS" if all(x["offline_bitwise_pose_match"]==329 for x in g) else "FAIL"),
               formal_ENWIDE_absolute="BLOCKED",deployment_10hz="FAIL",
               results={"audit":s,"continuous":c,"ros1":g,"paired_runtime":paired,"accepted_variants":accepted},M2="NOT_STARTED")
    (args.out/"results.json").write_text(json.dumps(value,indent=2)+"\n")
    print(json.dumps(value,indent=2))


if __name__=="__main__":
    main()
