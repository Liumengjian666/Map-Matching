#!/usr/bin/env python3
from pathlib import Path
import json
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

OUT = Path("docs/m3_frozen_map_closure")
RUN = Path("run")
HANDOFF = Path("/home/jian/m4_handoff_ws")
MECH = Path("/home/jian/shield1_mechanism_ws/docs/shield1_mechanism")
ASSET = Path("/home/jian/p64_r3_q11_r5_t11_ws/run/assets")
ARMS = dict(F="F-ID", E="F-HR", R="F-Random", S="F-Voxel", P="Plane-HR", I="Height-HR-no-tangent")
ref = pd.read_csv(HANDOFF/"docs/m4_state_handoff/FROZEN_REFERENCE_PAIRS.csv")
transform = json.loads((MECH/"FROZEN_REFERENCE_TRANSFORM.json").read_text())
rotation = np.array(transform["rotation"])
translation = np.array(transform["translation"])
axis = pd.read_csv(MECH/"FROZEN_MAP_RECEIPT.csv").iloc[0][["axis_x","axis_y","axis_z"]].to_numpy(float)
axis /= np.linalg.norm(axis)
ref_axis = rotation @ axis
start = 1706671544699671788

def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))

def report(table, name):
    table.to_csv(OUT/name, index=False, float_format="%.10g")

def shield_errors(data):
    frame = data.merge(ref, on="stamp_ns", how="left", validate="many_to_one")
    error = frame[["x","y","z"]].to_numpy() @ rotation.T + translation - frame[["ref_x","ref_y","ref_z"]].to_numpy()
    frame["axis_error_m"] = error @ ref_axis
    frame["error_3d_m"] = np.linalg.norm(error,axis=1)
    frame["transverse_error_m"] = np.linalg.norm(error - (error @ ref_axis)[:,None]*ref_axis,axis=1)
    frame["time_s"] = (frame.stamp_ns-start)*1e-9
    return frame

def loss_runs(times, error):
    intervals = []
    begin = previous = None
    for t,e in zip(times,error):
        if abs(e)<=2 or (previous is not None and t-previous>.65):
            if begin is not None and previous-begin>=2:
                intervals.append((begin,previous))
            begin = None
        if abs(e)>2:
            if begin is None:
                begin=t
            previous=t
        else:
            previous=None
    if begin is not None and previous-begin>=2:
        intervals.append((begin,previous))
    return intervals

def iilabs_errors(data):
    tables=[]
    names=["stamp_ns","offset_ns"]+[f"p{k}" for k in range(16)]
    for zone, frame in data.groupby("site"):
        references = pd.read_csv(ASSET/zone.split("_")[1]/"reference.tsv",sep=r"\s+",header=None,names=names)
        f = frame.merge(references[["stamp_ns","p3","p7","p11"]],on="stamp_ns",how="left",validate="many_to_one")
        error = f[["x","y","z"]].to_numpy()-f[["p3","p7","p11"]].to_numpy()
        d = f[["eval_axis_x","eval_axis_y","eval_axis_z"]].to_numpy()
        f["error_3d_m"]=np.linalg.norm(error,axis=1)
        f["axis_error_m"]=np.sum(error*d,axis=1)
        f["transverse_error_m"]=np.linalg.norm(error-f.axis_error_m.to_numpy()[:,None]*d,axis=1)
        tables.append(f.drop(columns=["p3","p7","p11"]))
    return pd.concat(tables,ignore_index=True)

def peak(path):
    return int(re.search(r"Maximum resident set size \(kbytes\): (\d+)",path.read_text())[1])

windows=[]
timings=[]
trajectories=[]
baseline=pd.read_csv(HANDOFF/"run/full/F.csv")
check_columns=["x","y","z","qx","qy","qz","qw"]
for case,begin,end,expected_pairs in [("early",0,200,52),("late",2524,2624,25)]:
    for arm in "FERS":
        f=pd.read_csv(RUN/case/f"{arm}.csv").query("@begin<=frame<@end").copy()
        assert f.frame.tolist()==list(range(begin,end)) and f.corrections.max()<=1
        f=shield_errors(f)
        paired=f.dropna(subset=["axis_error_m"])
        assert len(paired)==expected_pairs
        historical=baseline.iloc[begin:end]
        if arm=="F":
            assert np.array_equal(historical.stamp_ns,f.stamp_ns)
            historical_pose_delta=float(np.linalg.norm(f[["x","y","z"]].to_numpy()-historical[["x","y","z"]].to_numpy(),axis=1).max())
            assert historical_pose_delta<.001
        if arm=="R":
            id_budget=pd.read_csv(RUN/case/"F.csv").query("@begin<=frame<@end").selected.to_numpy()
            assert np.array_equal(f.selected,np.minimum(id_budget,f.input))
        else:
            id_budget=pd.read_csv(RUN/case/"F.csv").query("@begin<=frame<@end").selected.to_numpy()
        f["arm"]=ARMS[arm]
        f["window"]=case
        f["id_budget"]=id_budget
        losses=loss_runs(paired.time_s,paired.axis_error_m)
        windows.append(dict(window=case,arm=ARMS[arm],frames=len(f),strict_pairs=len(paired),
            axis_rmse_m=rms(paired.axis_error_m),axis_p95_m=abs(paired.axis_error_m).quantile(.95),
            rmse_3d_m=rms(paired.error_3d_m),max_3d_m=paired.error_3d_m.max(),
            transverse_rmse_m=rms(paired.transverse_error_m),severe_events=len(losses),
            first_severe_s=losses[0][0] if losses else np.nan,
            severe_duration_s=sum(b-a for a,b in losses),corrections=int(f.corrections.sum()),
            range_valid_raw_median=f.range_valid_raw_returns.median(),
            available_median=f.input.median(),selected_median=f.selected.median(),
            effective_last_lm_median=f.effective.median(),effective_last_lm_zero=int((f.effective==0).sum()),
            historical_F_max_position_delta_m=historical_pose_delta if arm=="F" else np.nan))
        trajectories.append(f)
        masks={"all":np.ones(len(f),bool),"accepted":f.corrections==1,"no_observation":f.corrections==0,
               "paired_axial_le_2m":abs(f.axis_error_m)<=2,"paired_axial_gt_2m":abs(f.axis_error_m)>2}
        for condition, mask in masks.items():
            if not np.any(mask):
                continue
            for metric in ("convert_ms","predict_ms","deskew_ms","select_ms","match_ms","ukf_wrapper_ms","core_ms","callback_wall_ms"):
                x=f.loc[mask,metric]
                timings.append(dict(window=case,arm=ARMS[arm],condition=condition,metric=metric,
                    n=len(x),mean_ms=x.mean(),median_ms=x.median(),p95_ms=x.quantile(.95),max_ms=x.max(),
                    shared_runner_peak_rss_kib=peak(RUN/case/"resources.txt")))
tracks=pd.concat(trajectories,ignore_index=True)
results=pd.DataFrame(windows)
id_error=results.query('arm=="F-ID"').set_index("window").axis_rmse_m
id_loss=results.query('arm=="F-ID"').set_index("window").severe_events
id_duration=results.query('arm=="F-ID"').set_index("window").severe_duration_s
results["relative_axis_change_pct"]=100*(results.axis_rmse_m/results.window.map(id_error)-1)
results["status"]=np.where((results.relative_axis_change_pct<=5)&(results.severe_events<=results.window.map(id_loss)),
    "PASS","FAIL")
report(results,"SHORT_WINDOW_RESULTS.csv")
report(pd.DataFrame(timings),"RUNTIME_RESULTS.csv")
tracks.to_csv(OUT/"SHORT_WINDOW_TRAJECTORIES.csv.gz",index=False,compression={"method":"gzip","mtime":0})
for case in ("early","late"):
    raw=pd.read_csv(RUN/case/"voxel_calibration.csv")
    assert float(raw.iloc[-1].leaf_m)==.25
report(pd.read_csv(RUN/"early/voxel_calibration.csv"),"VOXEL_BUDGET_CALIBRATION.csv")

early=pd.read_csv(RUN/"early/sampling_fixed.csv")
late=pd.read_csv(RUN/"late/sampling_fixed.csv").query("frame>=2524")
fixed=pd.concat([early,late],ignore_index=True)
fixed["arm"]=fixed.arm.map(ARMS)
assert sorted(fixed.frame.unique())==[30,75,120,2524,2548,2605]
def attach_reference(data, join):
    split = [join(g) for _,g in data.groupby("arm",sort=False)]
    return pd.concat(split,ignore_index=True)
fixed=attach_reference(fixed,shield_errors)
report(fixed,"FIXED_MAP_SAMPLING_COMPARISON.csv")

indoor=pd.read_csv(RUN/"iilabs/sampling_fixed.csv")
assert len(indoor)==36
indoor["arm"]=indoor.arm.map(ARMS)
indoor=iilabs_errors(indoor)
report(indoor,"CROSS_DATASET_MECHANISM_RESULTS.csv")

detail_cols={"voxel":"uint64"}
d=pd.concat([pd.read_csv(RUN/"early/point_details.csv",dtype=detail_cols),
             pd.read_csv(RUN/"late/point_details.csv",dtype=detail_cols).query("frame>=2524"),
             pd.read_csv(RUN/"iilabs/point_details.csv",dtype=detail_cols)],ignore_index=True)
d["weighted_axis2"]=d.weight*d.g_axis**2
d["weighted_axis2_plane"]=d.weight*d.g_axis_plane**2
d["u"]=np.floor(d.u_px).astype(int)
d["v"]=np.floor(d.v_px).astype(int)

paired = pd.read_csv("/home/jian/shield1_mechanism_ws/run/fixed/repeatability_raw.csv",dtype=detail_cols)
report(pd.read_csv(MECH/"STRUCTURE_REPEATABILITY_RESULTS.csv"),"INHERITED_SHIELD1_PIXEL_REPEATABILITY.csv")
d=d.merge(paired[["voxel","u","v","abs_difference_m","height_A_m","height_B_m"]].rename(
    columns={"abs_difference_m":"repeat_delta_m"}),on=["voxel","u","v"],how="left",validate="many_to_one")
d.loc[d.site!="Shield1",["repeat_delta_m","height_A_m","height_B_m"]]=np.nan
direction=[]
for (site,k),g in d.groupby(["site","frame"]):
    known=g.g_axis.notna().all()
    values=g.weighted_axis2 if known else pd.Series(np.nan,index=g.index)
    low,high=g.mid_m.quantile([.25,.75])
    a,b=values.quantile([.25,.75]) if known else (np.nan,np.nan)
    # Quartiles are descriptive. Counts use strict directional inequalities to avoid calling ties counterexamples.
    high_mid_low=(g.mid_m>=high)&(values<a)
    low_mid_high=(g.mid_m<=low)&(values>b)
    voxel=g.groupby("voxel").agg(mid=("mid_m","first"),weak=("weighted_axis2","mean"))
    direction.append(dict(site=site,frame=k,valid_hr_points=len(g),active_voxels=len(voxel),
        axis_status="available" if known else "UNCERTAIN",
        mid_axis_spearman=g.mid_m.corr(values,method="spearman") if known else np.nan,
        voxel_mid_axis_spearman=voxel.mid.corr(voxel.weak,method="spearman") if known else np.nan,
        mid_low_m=low,mid_high_m=high,dir_q25=a,dir_q75=b,high_mid_low_direction_n=int(high_mid_low.sum()) if known else np.nan,
        low_mid_high_direction_n=int(low_mid_high.sum()) if known else np.nan,
        sum_weighted_axis2=values.sum() if known else np.nan,
        sum_weighted_axis2_plane=g.weighted_axis2_plane.sum() if known else np.nan,
        paired_map_pixel_queries=int(g.repeat_delta_m.notna().sum()),
        repeat_px_delta_median_m=g.repeat_delta_m.median() if site=="Shield1" else np.nan,
        high_mid_low_dir_repeat_m=g.loc[high_mid_low,"repeat_delta_m"].median() if known and site=="Shield1" else np.nan,
        low_mid_high_dir_repeat_m=g.loc[low_mid_high,"repeat_delta_m"].median() if known and site=="Shield1" else np.nan))
direction=pd.DataFrame(direction)
report(direction,"DIRECTIONAL_STRUCTURE_RESULTS.csv")
d[d.site.eq("Shield1")&d.frame.isin([75,2548])].to_csv(OUT/"SHIELD1_REAL_STRUCTURE.csv.gz",index=False,
    compression={"method":"gzip","mtime":0},float_format="%.11g")

fig,axes=plt.subplots(2,2,figsize=(11,7),layout="constrained")
for j,case in enumerate(("early","late")):
    for arm,g in tracks.query("window==@case").groupby("arm"):
        paired=g.dropna(subset=["axis_error_m"])
        axes[j,0].plot(paired.time_s,paired.axis_error_m,marker=".",ms=3,label=arm)
        origin=g[["x","y","z"]].iloc[0].to_numpy()
        along=(g[["x","y","z"]].to_numpy()-origin)@axis
        axes[j,1].plot(g.time_s,along,label=arm)
    axes[j,0].axhline(2,ls="--",color="grey")
    axes[j,0].axhline(-2,ls="--",color="grey")
    axes[j,0].set(ylabel="Signed axial error [m]",xlabel="Return time [s]",title=f"{case.capitalize()} window, strict pairs")
    axes[j,1].set(ylabel="Axial displacement [m]",xlabel="Return time [s]",title="Continuous posterior")
axes[0,0].legend(ncol=2)
fig.savefig(OUT/"SHIELD1_SHORT_TRAJECTORIES.png",dpi=155)
plt.close(fig)

fig,axes=plt.subplots(2,2,figsize=(11,7),layout="constrained")
for j,k in enumerate((75,2548)):
    g=d.query('site=="Shield1" and frame==@k')
    point=g[["x","y","z"]].to_numpy()
    relative=point-point.mean(axis=0)
    pc=axes[j,0].scatter(relative@axis,relative[:,2],c=np.log10(g.weighted_axis2.clip(lower=1e-7)),s=2,cmap="viridis")
    fig.colorbar(pc,ax=axes[j,0],label="log₁₀ squared axial derivative (Huber weighted)")
    axes[j,0].set(xlabel="Along map axis [m]",ylabel="Relative map z [m]",title=f"Scan {k} · valid real source returns")
    axes[j,1].scatter(1e3*g.mid_m,np.sqrt(g.weighted_axis2),s=2,alpha=.25)
    axes[j,1].set(xlabel="Voxel MID [mm]",ylabel="Weighted absolute axial derivative",title="Amplitude versus directional response")
fig.savefig(OUT/"DIRECTIONAL_STRUCTURE.png",dpi=155)
plt.close(fig)

fig,axes=plt.subplots(1,2,figsize=(10,4),layout="constrained")
for ax,case in zip(axes,("early","late")):
    for _,row in results.query("window==@case").iterrows():
        time=tracks[(tracks.window==case)&(tracks.arm==row.arm)].core_ms.median()
        ax.scatter(time,row.axis_rmse_m)
        ax.annotate(row.arm,(time,row.axis_rmse_m),xytext=(5,4),textcoords="offset points")
    ax.axhline(id_error[case]*1.05,color="gray",linestyle="--",label="105% of F-ID")
    ax.set(xlabel="Core median [ms]",ylabel="Conditional axial RMSE [m]",title=case.capitalize())
    ax.legend()
fig.savefig(OUT/"ACCURACY_VS_RUNTIME.png",dpi=155)
plt.close(fig)

json_out = dict(task="M3-FROZEN-MAP-FINE-STRUCTURE-AND-SAMPLING-CLOSURE",
    plan="7ae3aba672a7906f5851dba9f244a0e0f10f0d4f",
    source="51a74bbb2930806268e036d85e1000d09e6ffac8",
    preregistration="d5c48f04",author="ccb78282786c3e191e7bb8a8069f751b42ef759e",
    diagnostics=dict(Shield1=6,IILABS=6,positive_weak_ID_IILABS=int(direction.query('site!="Shield1"').axis_status.eq("available").sum())),
    windows=json.loads(results.to_json(orient="records")),
    full_return_candidates=sorted(set.intersection(*(set(results.query("window==@case and status=='PASS'").arm)-{"F-ID"} for case in ("early","late")))),
    thresholds=dict(axial_noninferiority_ratio=1.05,severe_absolute_axis_error_m=2.,severe_min_s=2.,strict_ref_s=.060))
random_clamps=tracks.query('arm=="F-Random" and selected!=id_budget')
json_out["random_budget_clamps"]=[dict(frame=int(row.frame),shortfall=int(row.id_budget-row.selected))
    for row in random_clamps.itertuples()]
bench=pd.read_csv(OUT/"OFFLINE_GRADIENT_BENCHMARK.csv")
json_out["offline_gradient_cache"]=dict(status="FAIL_RUNTIME",queries=int(bench.queries.iloc[0]),
    hits=int(bench.cache_hits.iloc[0]),mask_mismatches=int(bench.mask_mismatches.iloc[0]),
    author_ms_median=bench.author_ms.median(),cache_ms_median=bench.cache_ms.median(),
    extra_dense_bytes=int(bench.extra_dense_bytes.iloc[0]))
json_out["qualification"]=dict(full_return="NOT_RUN_NO_ARM_PASSED_BOTH_WINDOWS",
    cross_dataset_execution="PASS_6_IILABS_FRAMES",
    cross_dataset_directional_generalization="INSUFFICIENT_ONLY_ONE_TRUSTED_IILABS_AXIS",
    online_model="NOT_PROPOSED_AS_VALIDATED",M1="HISTORICAL_NO_GO_UNCHANGED")
(OUT/"results.json").write_text(json.dumps(json_out,indent=2,ensure_ascii=False)+"\n")
print(results.to_string(index=False))
print(direction.to_string(index=False))
