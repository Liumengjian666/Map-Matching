#!/usr/bin/env python3
"""Evaluate registered CDMA shadow probes without feeding reference back into replay."""
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

ROOT=Path("docs/m3_r4_cdma")
RUN=Path("run")
PRIOR=Path("docs/m3_frozen_map_closure")
SHIELD=Path("/home/jian/shield1_mechanism_ws/docs/shield1_mechanism")
ASSETS=Path("/home/jian/p64_r3_q11_r5_t11_ws/run/assets")
REFS=Path("docs/m4_state_handoff/FROZEN_REFERENCE_PAIRS.csv")
axis=np.array([.975002,.22058,-.0267369])
axis/=np.linalg.norm(axis)

def read_runs(name,**kwargs):
    return pd.concat([pd.read_csv(RUN/source/name,**kwargs) for source in ("shield","iilabs")],ignore_index=True)

def report(df,filename):
    df.to_csv(ROOT/filename,index=False,float_format="%.12g")

def abs_angle(a,b):
    if not (np.isfinite(a).all() and np.isfinite(b).all()):
        return np.nan
    return np.rad2deg(np.arccos(np.clip(abs(a @ b),0,1)))

def upper_H(row):
    H=np.zeros((6,6))
    for i in range(6):
        for j in range(i,6):
            H[i,j]=H[j,i]=row[f"seed_H{i}{j}"]
    A=H[:3,:3]
    B=H[:3,3:]
    C=H[3:,3:]
    S=C-B.T@np.linalg.pinv(A,rcond=1e-10)@B
    return S,np.linalg.eigh(S)

def rms(s):
    return float(np.sqrt(np.mean(np.square(s)))) if len(s) else np.nan

math=[]
for site,k in (("Shield1","shield"),("IILABS","iilabs")):
    tab=pd.read_csv(RUN/f"attrs_{k}/build_audit.csv")
    tab["site"]=site
    tab["unknown_charts"]=tab.frozen_voxels-tab.valid_charts
    math.append(tab)
math=pd.concat(math,ignore_index=True)
report(math,"MAP_ATTRIBUTE_AUDIT.csv")
assert math.loc[math.site=="Shield1","frames"].sum()==2400
assert math.loc[math.site=="IILABS","frames"].sum()==1513
math_ok=bool((math.negative_eigenvalue<=5e-7).all() and (math.quantization_bound<=5e-7).all()
    and (math.rotation_error<=1e-12).all() and (math.sign_error<=1e-12).all())

direction=read_runs("direction.csv")
assert len(direction)==12
assert not direction.duplicated(["site","frame"]).any()
prior=pd.concat([pd.read_csv(PRIOR/"FIXED_MAP_SAMPLING_COMPARISON.csv"),
                 pd.read_csv(PRIOR/"CROSS_DATASET_MECHANISM_RESULTS.csv")],ignore_index=True)
old_hr=prior.query('arm=="F-HR"').set_index(["site","frame"])
old_id=prior.query('arm=="F-ID"').set_index(["site","frame"])
for i,d in direction.iterrows():
    key=(d.site,d.frame)
    h=old_hr.loc[key]
    assert int(h.stamp_ns)==d.stamp_ns
    seed=h[["seed_x","seed_y","seed_z"]].to_numpy(float)
    assert np.linalg.norm(seed-d[["seed_x","seed_y","seed_z"]].to_numpy(float))<1e-5
    S,(eigen,vectors)=upper_H(h)
    seed_R=Rotation.from_quat(d[["seed_qx","seed_qy","seed_qz","seed_qw"]].to_numpy(float)).as_matrix()
    weak_height=seed_R@vectors[:,0] if eigen[0]>0 and eigen[1]/eigen[0]>=2 and h.seed_valid>=100 else np.full(3,np.nan)
    for k,val in enumerate(eigen):
        direction.loc[i,f"height_translation_schur_eigen_{k}"]=val
    direction.loc[i,"height_weak_eigengap_ratio"]=eigen[1]/eigen[0] if eigen[0]>0 else np.nan
    d_m2=d[["m2_x","m2_y","m2_z"]].to_numpy(float)
    d_pca=d[["pca_x","pca_y","pca_z"]].to_numpy(float)
    if d.site=="Shield1":
        direction.loc[i,"pca_to_physical_deg"]=abs_angle(d_pca,axis)
    direction.loc[i,"pca_to_m2_deg"]=abs_angle(d_pca,d_m2)
    direction.loc[i,"pca_to_height_schur_deg"]=abs_angle(d_pca,weak_height)
    direction.loc[i,"m2_to_height_schur_deg"]=abs_angle(d_m2,weak_height)
    direction.loc[i,"runtime_direction"]="M2" if d.m2_qualified else "ID_FALLBACK"
report(direction,"DIRECTION_QUALIFICATION.csv")

ranks=read_runs("ranks.csv",dtype={"key":"uint64"})
repeat=[]
for (site,frame,mode,train),f in ranks.groupby(["site","frame","axis_mode","train"]):
    paired=f.dropna(subset=["train_score","hold_score"])
    top=max(1,len(paired)//4)
    top_train=set(paired.nlargest(top,"train_score").key)
    top_hold=set(paired.nlargest(top,"hold_score").key)
    row=dict(site=site,frame=frame,axis_mode=mode,train=train,source_candidates=len(f),
        train_unknown=int(f.train_score.isna().sum()),held_unknown=int(f.hold_score.isna().sum()),
        common_charts=len(paired),common_fraction=len(paired)/max(1,len(f)),
        train_vs_hold_spearman=paired.train_score.corr(paired.hold_score,method="spearman") if len(paired)>1 else np.nan,
        mid_vs_hold_spearman=paired.mid.corr(paired.hold_score,method="spearman") if len(paired)>1 else np.nan,
        top_quartile_overlap=len(top_train&top_hold)/top if len(paired) else np.nan)
    for name in ("ID","slot","equal"):
        all_chosen=f.loc[f[f"{name}_extra"]>0]
        chosen=paired.loc[paired[f"{name}_extra"]>0]
        row[f"{name}_dense"]=len(all_chosen)
        row[f"{name}_labeled"]=len(chosen)
        row[f"{name}_hold_coverage"]=len(chosen)/max(1,len(all_chosen))
        row[f"{name}_hold_mean"]=chosen.hold_score.mean()
    denominator=row["ID_hold_mean"]
    row["equal_hold_delta_pct"]=100*(row["equal_hold_mean"]/denominator-1) if denominator>0 else np.nan
    row["eligible"]=bool(len(paired)>=20 and min(row["ID_hold_coverage"],row["equal_hold_coverage"])>=.5
        and np.isfinite(row["equal_hold_delta_pct"]))
    repeat.append(row)
repeat=pd.DataFrame(repeat)
report(repeat,"ATTRIBUTE_REPEATABILITY_RESULTS.csv")

fixed=read_runs("fixed.csv")
fixed=fixed.merge(direction[["site","frame","m2_x","m2_y","m2_z","m2_qualified"]],on=["site","frame"],validate="many_to_one")
for i,r in fixed.iterrows():
    old=old_id.loc[(r.site,r.frame)]
    old_position=old[["x","y","z"]].to_numpy(float)
    fit=r[["x","y","z"]].to_numpy(float)
    if r.arm in ("ID","ID_FALLBACK"):
        delta=float(np.linalg.norm(fit-old_position))
        fixed.loc[i,"old_ID_position_difference_m"]=delta
        assert delta<.0001 and r.selected==old.selected
    xyz=np.array([r.x,r.y,r.z])
    if r.site=="Shield1":
        refs=pd.read_csv(REFS)
        match=refs[refs.stamp_ns==r.stamp_ns]
        if len(match)!=1:
            continue
        transform=json.loads((SHIELD/"FROZEN_REFERENCE_TRANSFORM.json").read_text())
        rot=np.array(transform["rotation"])
        diff=rot@xyz+np.array(transform["translation"])-match.iloc[0][["ref_x","ref_y","ref_z"]].to_numpy(float)
        d=rot@(axis if r.axis_mode=="ideal" else r[["m2_x","m2_y","m2_z"]].to_numpy(float))
    else:
        area=r.site.split("_")[1]
        header=["stamp_ns","offset_ns"]+[f"p{k}" for k in range(16)]
        ref=pd.read_csv(ASSETS/area/"reference.tsv",sep=r"\s+",header=None,names=header)
        match=ref[ref.stamp_ns==r.stamp_ns]
        if len(match)!=1:
            continue
        diff=xyz-match.iloc[0][["p3","p7","p11"]].to_numpy(float)
        d=r[["m2_x","m2_y","m2_z"]].to_numpy(float)
    fixed.loc[i,"strict_ref"]=True
    fixed.loc[i,"position_error_m"]=np.linalg.norm(diff)
    if np.isfinite(d).all():
        d/=np.linalg.norm(d)
        fixed.loc[i,"axial_error_m"]=diff@d
        fixed.loc[i,"transverse_error_m"]=np.linalg.norm(diff-d*(diff@d))
fixed["strict_ref"]=fixed.strict_ref.fillna(False)
report(fixed.query('site=="Shield1"'),"FIXED_STATE_REGISTRATION_RESULTS.csv")
report(fixed.query('site!="Shield1"'),"CROSS_DATASET_MECHANISM_RESULTS.csv")
budgets=fixed.query('arm in ("EQUAL","SLOTS","ID","ID_FALLBACK")')[
    ["site","frame","stamp_ns","axis_mode","group","arm","source","selected","id_target","base_slots","dense_used","capacity_fallback","seed_valid","end_valid"]]
assert (budgets.query('arm=="EQUAL"').selected==budgets.query('arm=="EQUAL"').id_target).all()
assert (budgets.dense_used<=300).all()
report(budgets,"EQUAL_BUDGET_SELECTION_RESULTS.csv")

timing=read_runs("timing.csv")
assert ((timing.groupby(["site","frame","axis_mode","arm"]).size())==7).all()
stats=timing.groupby(["site","frame","axis_mode","arm"]).agg(select_median_ms=("select_ms","median"),
    match_median_ms=("match_ms","median"),total_median_ms=("total_ms","median"),
    total_p95_ms=("total_ms",lambda s:s.quantile(.95)),total_max_ms=("total_ms","max"),samples=("rep","size")).reset_index()
base=stats.query('arm=="ID"')[["site","frame","axis_mode","total_median_ms"]].rename(columns={"total_median_ms":"id_total_ms"})
stats=stats.merge(base,on=["site","frame","axis_mode"],validate="many_to_one")
stats["change_pct"]=100*(stats.total_median_ms/stats.id_total_ms-1)
stats=stats.merge(direction[["site","frame","m2_ms"]],on=["site","frame"],validate="many_to_one")
stats["additional_standalone_direction_diagnostic_ms"]=np.where(stats.axis_mode.eq("online")&stats.arm.eq("EQUAL"),stats.m2_ms,0)
isolated=pd.read_csv(ROOT/"ISOLATED_ATTRIBUTE_RSS.csv").set_index("site")
for k,name in (("shield","Shield1"),("iilabs","IILABS")):
    rss=pd.read_csv(RUN/k/"rss.csv").iloc[0]
    mask=stats.site.str.startswith(name)
    for field in rss.index:stats.loc[mask,field]=rss[field]
    stats.loc[mask,"isolated_table_rss_delta_KiB"]=isolated.loc[k,"rss_delta_KiB"]
    run_rss=re.search(r"Maximum resident set size \(kbytes\): (\d+)",(RUN/k/"resources.txt").read_text())
    stats.loc[mask,"replay_peak_rss_KiB"]=int(run_rss[1])
stats["rss_one_table_delta_KiB"]=stats.rss_after_A_KiB-stats.rss_before_KiB
report(stats,"RUNTIME_AND_MEMORY_RESULTS.csv")
report(timing,"RUNTIME_ALTERNATING_TRIALS.csv")
report(ranks,"CHART_HOLDOUT_AND_SELECTION.csv")

def paired_accuracy(site,mode):
    f=fixed[(fixed.site.str.startswith(site))&fixed.axis_mode.eq(mode)&fixed.strict_ref&(fixed.seed_valid>=100)]
    a=f[f.arm=="ID"].set_index(["site","frame"])
    b=f.query('arm=="EQUAL" and group=="A"').set_index(["site","frame"])
    keys=a.index.intersection(b.index)
    a,b=a.loc[keys],b.loc[keys]
    def total_change(col):
        return float(b[col].sum()/a[col].sum()-1) if a[col].sum()>1e-6 else np.nan
    return dict(paired_frames=len(keys),id_ax_m=rms(a.axial_error_m),cdma_ax_m=rms(b.axial_error_m),
        id_xy_m=rms(a.transverse_error_m),cdma_xy_m=rms(b.transverse_error_m),
        strong_sum_delta=total_change("strong"),rotation_sum_delta=total_change("rotation_info"),
        max_frame_strong_loss=max(0.,float((1.-b.strong/a.strong.replace(0,np.nan)).max())) if len(keys) else np.nan,
        max_frame_rotation_loss=max(0.,float((1.-b.rotation_info/a.rotation_info.replace(0,np.nan)).max())) if len(keys) else np.nan)

def holdout_summary():
    frame=repeat.query('axis_mode=="ideal" and eligible')
    left=set(frame.query('train=="A"').frame)
    right=set(frame.query('train=="B"').frame)
    groups=[]
    for name,x in frame[frame.frame.isin(left&right)].groupby("train"):
        groups.append(dict(train=name,frames=len(x),frame_ids=sorted(x.frame.astype(int).tolist()),
            mean_gain_pct=x.equal_hold_delta_pct.mean(),positive=int((x.equal_hold_delta_pct>0).sum())))
    if len(groups)!=2 or any(g["frames"]<3 for g in groups):return "BLOCKED",groups
    return ("PASS_IDEAL_ONLY" if all(g["mean_gain_pct"]>=20 and g["positive"]>=2*g["frames"]/3 for g in groups)
        else "FAIL_IDEAL"),groups

b_gate,groups=holdout_summary()
ideal_accuracy=paired_accuracy("Shield1","ideal")
indoor_accuracy=paired_accuracy("IILABS","online")
out=dict(task="M3-R4-COMPACT-DIRECTIONAL-MAP-ATTRIBUTE",plan="149d094a721e4e8684da0316d30b69f50d7ceda6",
    inherited="87d0d3729cc5a36b52b529bda1287b9670e3b955",preregistered="f678b66a",
    gates=dict(A="PASS" if math_ok else "FAIL",B=b_gate,C="BLOCKED_INSUFFICIENT_QUALIFIED_STRICT_PAIRS",
        D="BLOCKED_SHIELD1_M2_NO_TRUSTED_SINGLE_AXIS" if not direction.query('site=="Shield1"').m2_qualified.any() else "PARTIAL",
        E="PASS_CORE_ONLY" if stats.query('arm=="EQUAL" and axis_mode=="ideal"').change_pct.median()<=5 else "FAIL_CORE_TIMING"),
    shield_holdout=groups,ideal_accuracy=ideal_accuracy,iilabs_online_accuracy=indoor_accuracy,
    boreas="NOT_RUN_OPTIONAL_NO_LARGE_FINE_MAP_BUILD",
    core_overhead_median_pct=float(stats.query('arm=="EQUAL" and axis_mode=="ideal"').change_pct.median()),
    runtime_trials=len(timing),full_trajectories=0,online_correction=False,
    memory=dict(shield_active_table_bytes=int(isolated.loc["shield","payload_bytes"]),
        shield_isolated_KiB=int(isolated.loc["shield","rss_delta_KiB"]),
        iilabs_active_table_bytes=int(isolated.loc["iilabs","payload_bytes"]),
        iilabs_isolated_KiB=int(isolated.loc["iilabs","rss_delta_KiB"])))
(ROOT/"results.json").write_text(pd.Series(out).to_json(indent=2,force_ascii=False)+"\n")

fig,axes=plt.subplots(1,2,figsize=(10,4),layout="constrained")
for arm,gn in stats.query('axis_mode=="ideal"').groupby("arm"):
    d=fixed.query('axis_mode=="ideal" and arm==@arm and group!="B"')
    paired=gn.merge(d,on=["site","frame","arm","axis_mode"])
    axes[0].scatter(paired.total_median_ms,abs(paired.axial_error_m),label=arm)
    for row in paired.dropna(subset=["axial_error_m"]).itertuples():
        axes[0].annotate(str(row.frame),(row.total_median_ms,abs(row.axial_error_m)),fontsize=8)
axes[0].set(xlabel="Selection and LM median [ms]",ylabel="Conditional axial error [m]",title="Shield1, offline physical direction")
axes[0].legend()
for label,g in repeat.query('axis_mode=="ideal"').groupby("train"):
    axes[1].plot(g.frame.astype(str),g.equal_hold_delta_pct,"o-",label=f"train {label}")
axes[1].axhline(20,ls="--",color="gray")
axes[1].set(xlabel="Registered frame",ylabel="Held-out response gain [%]",title="Equal budget, chart mean")
axes[1].legend()
fig.savefig(ROOT/"ERROR_RUNTIME_AND_HOLDOUT.png",dpi=155)
plt.close(fig)

fig,axes=plt.subplots(2,1,figsize=(10,6),layout="constrained")
layout=pd.read_csv(RUN/"attrs_shield/chart_support.csv",dtype={"key":"uint64"})
positions=layout[["cx","cy","cz"]].to_numpy()
along=positions@axis
panel=axes[0].scatter(along,layout.cz,s=2,c=np.log10(1+layout.common_pixels),cmap="viridis")
fig.colorbar(panel,ax=axes[0],label="log₁₀(1 + common supported centers)")
axes[0].set(xlabel="Physical axis projection [m]",ylabel="Map z [m]",title="Frozen Shield1 chart centers")
selection=ranks.query('site=="Shield1" and frame==2548 and train=="A"').merge(layout,on="key")
for marker, condition in (("ID only",(selection.ID_extra>0)&(selection.equal_extra==0)),
                          ("CDMA only",(selection.ID_extra==0)&(selection.equal_extra>0)),
                          ("Both",(selection.ID_extra>0)&(selection.equal_extra>0))):
    g=selection[condition]
    axes[1].scatter(g[["cx","cy","cz"]].to_numpy()@axis,g.cz,s=8,label=marker)
axes[1].legend()
axes[1].set(xlabel="Physical axis projection [m]",ylabel="Map z [m]",title="Frame 2548 dense selections")
fig.savefig(ROOT/"MAP_ATTRIBUTES_AND_SELECTION.png",dpi=155)
print(json.dumps(out,indent=2,ensure_ascii=False))
