#!/usr/bin/env python3
"""Separate the published fixed-map diagnostic from outside reference labels."""
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.stats import spearmanr


def candidate_ranks(data, labels):
    keys = ("case","pixel","arm")
    results = []
    for ids, arm in data.groupby(list(keys),sort=False):
        case,_,_ = ids
        annotation = labels.loc[case] if case in labels.index else None
        desired = annotation.reference_candidate if annotation is not None and annotation.covered else ""
        for objective, upward in [("ndt_mean",True),("common_huber",False),("common_plane_huber",False)]:
            if objective!="ndt_mean" and not int(arm.common_support.min()):
                results.append([*ids,objective,len(arm),False,desired,False,np.nan,np.nan,"",0])
                continue
            objective_scores=arm.set_index("candidate")[objective]
            values=objective_scores * (1 if upward else -1)
            winner=values.sort_values(ascending=False).index[0]
            covered=bool(desired and desired in values)
            if covered:
                differences=values[desired]-values.drop(desired)
                rank=1+int((differences < -1e-9).sum())
                margin=float(differences.min())
            else:
                rank,margin=np.nan,np.nan
            results.append([*ids,objective,len(arm),True,desired,covered,rank,margin,winner,
                            int(arm.common_support.min())])
    return pd.DataFrame(results,columns=[*keys,"objective","candidates","objective_supported",
                                         "reference_candidate","reference_covered","reference_rank",
                                         "reference_margin","winner","common_support"])


def class_plot(run, out):
    d=pd.read_csv(run/"fixed/0.05/point_view.csv")
    fig, axes=plt.subplots(2,2,figsize=(11.5,8),constrained_layout=True)
    ranks={}
    for row,case in enumerate(("ENWIDE244","FUSION1350")):
        q=d[(d["case"]==case)&(d.valid==1)].copy()
        q=q[q[["x","y","z"]].abs().max(axis=1)<15]
        show=axes[row,0].scatter(q.x,q.y,c=1000*q.mid,s=4,cmap="viridis",vmax=max(1.,q.mid.quantile(.99)*1000))
        axes[row,0].set(xlabel="Sensor x (m)",ylabel="Sensor y (m)",aspect="equal",title=f"{case} | author MID")
        fig.colorbar(show,ax=axes[row,0],label="MID (mm)")
        strong=q[(q.weak_plane>0)|(q.weak_image>0)]
        axes[row,1].scatter(1000*strong.mid,strong.weak_image-strong.weak_plane,s=3,alpha=.26,color="#b15928")
        axes[row,1].axhline(0,color="#444444",lw=.6)
        axes[row,1].set(xlabel="MID (mm)",ylabel="Point weak information change",
                        title="Same support with/without image tangent term")
        possible=strong[strong.mid>0]
        corr=float(spearmanr(possible.mid,possible.weak_image-possible.weak_plane).correlation) if len(possible)>2 else np.nan
        repeat=q[q.group_repeat==1]
        ranks[case]={"valid_local":len(q),"repeated_group_points":len(repeat),
                     "repeat_median_m":float(repeat.absolute_group_gap.median()) if len(repeat) else None,
                     "spearman_mid_vs_weak_change":corr if np.isfinite(corr) else None,
                     "mid_positive_count":int((q.mid>0.).sum())}
    fig.savefig(out/"FIXED_MID_STRUCTURE_AND_WEAK_DIRECTION.png",dpi=155)
    plt.close(fig)
    return ranks


def ros_results(run, previous):
    current = run / "ros_check"
    if not (current/"resources.json").is_file():
        return {},pd.DataFrame()
    columns=[f"state{i}{j}" for i in range(4) for j in range(4)]
    before=pd.read_csv(previous/"ros/0/track/trajectory.csv")
    after=pd.read_csv(current/"track/trajectory.csv")
    actual=pd.read_csv(current/"timing.csv")
    diag=pd.read_csv(current/"track/m3.csv")
    resources=json.loads((current/"resources.json").read_text())
    alignment={"frames":len(after),"reference_frames":len(before),
                "same_timestamp":after.stamp_ns.equals(before.stamp_ns),
                "same_full_input":after.source.equals(before.source),
                "same_updates":after.updates.equals(before.updates),
                "max_abs_matrix_difference":float(np.abs(after[columns]-before[columns]).max().max())}
    output={"scope":"ROS1_REAL_INPUT", "frames":len(actual),
            "input_hz":1000/actual.sensor_step_ms.median(),
            "output_hz_wall":len(actual)*1e9/(actual.output_mono_ns.iloc[-1]-actual.arrival_mono_ns.iloc[0]),
            "queue_max":int(actual.peak_backlog.max()),"median_m3_ms":float(diag.total_ms.median()),
            "p95_m3_ms":float(diag.total_ms.quantile(.95)),"latency_median_ms":float(actual.latency_ms.median()),
            "latency_p95_ms":float(actual.latency_ms.quantile(.95)),
            "stamp_lag_max_ms":float(actual.stamp_lag_ms.max()), **resources}
    classified={"fine_points_median":float(diag.micro.median()),"base_points_median":float(diag.base.median()),
                "unknown_points_median":float(diag.unknown.median())}
    return {**alignment,**classified},pd.DataFrame([output])


def main():
    root, m3_root = map(Path,sys.argv[1:])
    out = Path(__file__).resolve().parent
    run=root/"run"
    source=m3_root/"docs/m3_r1_stable_micro_geometry/MULTI_CANDIDATE_DISCRIMINATION_RESULTS.csv"
    # Reference labels enter only now. All C++ candidate scores and masks are final.
    labels=pd.read_csv(source)
    labels=labels[(labels.method=="A_FULL")&(labels.resolution==1.)&
                  labels["map"].isin(["annular15","legacy","TARGET","normal"])].set_index("case")
    read=lambda name: pd.concat([pd.read_csv(folder/name) for folder in sorted((run/"fixed").iterdir())],ignore_index=True)
    scores,geometry=read("scores.csv"),read("geometry.csv")
    ranking=candidate_ranks(scores,labels)
    ranking.to_csv(out/"MULTI_CANDIDATE_RESULTS.csv",index=False)
    scores.to_csv(out/"FIXED_CANDIDATE_SCORES.csv.gz",index=False,compression={"method":"gzip","mtime":0})
    geometry.to_csv(out/"MICRO_GEOMETRY_COMPARISON.csv",index=False)
    read("maps.csv").to_csv(out/"FROZEN_MAP_BUILD.csv",index=False)
    captures=class_plot(run,out)
    integration, ros=ros_results(run,m3_root/"run")
    pd.concat([read("timing.csv").assign(scope="FIXED_ALL_CONTROLS"),ros],ignore_index=True).to_csv(out/"RUNTIME_RESULTS.csv",index=False)
    checked=ranking[(ranking.pixel==.05)&ranking["case"].str.startswith("ENWIDE")]
    main=checked[(checked.arm=="A_FULL")&(checked.objective=="ndt_mean") & checked.reference_covered]
    misses=main.loc[main.reference_rank>1,"case"]
    sampling=checked[(checked.arm=="E_MID_EQUAL") & (checked.objective=="ndt_mean")&checked["case"].isin(misses)]
    image=checked[(checked.arm=="A_FULL") & (checked.objective=="common_huber")&checked["case"].isin(misses)]
    result={"frames":int(scores["case"].nunique()),"ndt_covered_enwide":int(len(main)), "ndt_misranks_enwide":int(len(misses)),
            "mid_ndt_unique_top1_corrections":int(((sampling.reference_rank==1)&(sampling.reference_margin>1e-9)).sum()),
            "image_top1_on_ndt_misranks":int(((image.reference_rank==1)&(image.reference_margin>1e-9)).sum()),
            "image_eligible_on_ndt_misranks":int(image.reference_covered.sum()),"visual_sample_diagnostics":captures,
            "ros1":integration, "author":json.loads((run/"author_enwide/metrics.json").read_text())}
    g_pass = (integration.get("frames")==329 and integration.get("same_timestamp")
              and integration.get("same_full_input") and integration.get("same_updates")
              and integration.get("max_abs_matrix_difference")==0.)
    result.update(gates={"A":"PASS","B":"FAIL","C":"PASS","D":"FAIL","E":"BLOCKED","F":"FAIL",
                         "G":"PASS" if g_pass else "BLOCKED"},
                  blocked={"DR-ICP_full_text":"BLOCKED","GEODE_Shield1":"BLOCKED",
                           "ENWIDE_independent_fixed_frame":"BLOCKED",
                           "FusionPortable_station_repeatability":"BLOCKED"},
                  autonomous_algorithm="NOT_RUN_GATE_E",m4="NOT_STARTED")
    (out/"results.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    main()
