#!/usr/bin/env python3
"""Archive receipts from original, corrected, paired and ROS1 runs."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

p=argparse.ArgumentParser()
p.add_argument("run",type=Path)
p.add_argument("out",type=Path)
p.add_argument("t12",type=Path)
args=p.parse_args()
run,out,t12=args.run,args.out,args.t12
summary=json.loads((out/"MEASUREMENTS.json").read_text())
areas=pd.read_csv(out/"LOCALIZATION_RESULTS.csv")
assert (areas.frames==areas.expected).all()
quality=pd.read_csv(out/"INFORMATION_RETENTION_RESULTS.csv")
timing=pd.read_csv(out/"RUNTIME_RESULTS.csv")
ros=[]
for name,folder_name in (("M0","ros_M0"),("M1","ros_M1_corrected")):
    folder=run/folder_name
    a=pd.read_csv(folder/"timing.csv")
    track=pd.read_csv(folder/"track/trajectory.csv")
    replay=run/"corrected/runs"/f"{name}_ENWIDE"
    b=pd.read_csv(replay/"trajectory.csv").iloc[:len(a)]
    assert len(a)==len(track)==329 and np.array_equal(a.stamp_ns,b.stamp_ns)
    cols=[k for k in track if k.startswith("state")]
    equal=(track[cols].to_numpy()==b[cols].to_numpy()).all(axis=1)
    count=len(a)-1
    resources=json.loads((folder/"resources.json").read_text())
    out_hz=count/(a.output_mono_ns.iloc[-1]-a.output_mono_ns.iloc[0])*1e9
    ros.append(dict(method=name,frames=len(a),identical_offline_frames=int(equal.sum()),
                    input_wall_hz=count/(a.arrival_mono_ns.iloc[-1]-a.arrival_mono_ns.iloc[0])*1e9,
                    output_wall_hz=out_hz,mean_processing_ms=track.total_s.mean()*1000,
                    p95_processing_ms=track.total_s.quantile(.95)*1000,
                    arrival_to_output_p95_ms=a.latency_ms.quantile(.95),stamp_lag_p95_ms=a.stamp_lag_ms.quantile(.95),
                    max_backlog=int(a.peak_backlog.max()),accepted_rate_10hz=False,**resources))
    if name=="M1":
        selected=pd.read_csv(folder/"track/selection.csv")
        reference=pd.read_csv(replay/"selection.csv").iloc[:len(a)]
        assert np.array_equal(selected.actual_ndt_input,reference.actual_ndt_input)
        ros[-1]["actual_point_reduction"]=1-selected.actual_ndt_input.sum()/selected.available.sum()
pd.DataFrame(ros).to_csv(out/"ROS1_RUNTIME_RESULTS.csv",index=False)

# Compare baseline directly against the archived T12 causal state.
old=pd.read_csv(t12/"enwide_survey_continuous/A/trajectory.csv")
new=pd.read_csv(run/"runs/M0_ENWIDE/trajectory.csv")
cols=[k for k in new if k.startswith(("state","pred","ndt"))]+["stamp_ns","source","updates"]
assert np.array_equal(old[cols].to_numpy(),new[cols].to_numpy())
ad=pd.read_csv(out/"BASELINE_ADAPTATION_RESULTS.csv")
ad.loc[ad.arm=="M0","comparison"]="common baseline and dataset receipt"
ad.loc[ad.arm=="OFF","comparison"]="M1 binary disabled versus separate M0 build"
ad.loc[ad.area=="ENWIDE","comparison"]="exact T12 archived and rerun predictions, NDT, state, times, counts"
ad.to_csv(out/"BASELINE_ADAPTATION_RESULTS.csv",index=False)

paired=[]
for name in ("M0","M1"):
    rows=pd.read_csv(run/"paired_timing"/name/"trajectory.csv")
    assert len(rows)==119
    paired.append(dict(method=name,frames=len(rows),core_median_ms=rows.total_s.median()*1000,
                       core_p95_ms=rows.total_s.quantile(.95)*1000,core_mean_ms=rows.total_s.mean()*1000))
pd.DataFrame(paired).to_csv(out/"PAIRED_TIMING_RESULTS.csv",index=False)

fig,ax=plt.subplots(figsize=(7,4),layout="constrained")
same=areas[areas.area=="west"].merge(timing,on=["area","method"])
for row in same.itertuples():
    ax.scatter(row.core_median_ms,row.ate_rmse_m*1000,s=35)
    ax.annotate(row.method,(row.core_median_ms,row.ate_rmse_m*1000),xytext=(4,4),textcoords="offset points")
ax.set(xlabel="Core median latency (ms)",ylabel="OptiTrack position RMSE (mm)",title="IILABS west • 389 paired scans")
ax.grid(alpha=.25)
fig.savefig(out/"INDEPENDENT_ACCURACY_COST.png",dpi=150)

motion=pd.read_csv(out/"ENWIDE_RELATIVE_MOTION.csv")
p=motion.pivot(index=["nominal_start_s","nominal_end_s"],columns="method",values="chord_error_m")
change=p.M1-p.M0
summary.update(
    task="M1-R1-INFORMATION-PRESERVING-NDT-POINT-REDUCTION",
    inherited_commit="cac574cf6733694aa204c05f05c280127b18be91",
    m0_remote_commit="13322fd4105494a0fd32fe6e2bb40b71722210fb",
    m1_source_remote_commit="38bb2ccc81dc366a22762704b090579150e86a30",
    gates={"A":"PASS","B":"PASS","C":"PASS","D":"PASS","E":"PASS","F":"FAIL","G":"PASS"},
    scope={"formal_ENWIDE_absolute_accuracy":"BLOCKED","ten_Hz_ROS1":"FAIL","M2":"NOT_STARTED"},
    paired_timing=paired,ros1=ros,
    later_ENWIDE_chord_error_change_m={f"{lo}-{hi}":v for (lo,hi),v in change.items() if lo>=33},
    sole_correction={"before":"round(fraction * N)","after":"floor(fraction * N)","gate_threshold_changes":False},
    disposition="archive M1 normal-path results; tunnel-wide noninferiority not established; wait for review")
(out/"results.json").write_text(json.dumps(summary,indent=2)+"\n")
