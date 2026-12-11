#!/usr/bin/env python3
"""Evaluate only the preregistered common-state support audit."""
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

OUT=Path(__file__).resolve().parent
RUN=Path("run/support")
FRAMES=[75,2524,2548,2557,2580,2605]
FOCUS=[2524,2548,2557]
CLASSES=["Neither","F-only","C-only","Both"]
COLORS=["#b6b9be","#4257ad","#d77c27","#208a6b"]

def plot(table,points):
    x=np.arange(len(table))
    fig,ax=plt.subplots(figsize=(8.4,4.4))
    bottom=np.zeros(len(table))
    for col,label,color in zip(["neither","f_only","c_only","both"],CLASSES,COLORS):
        ax.bar(x,table[col],bottom=bottom,label=label,color=color)
        bottom+=table[col]
    ax.set_xticks(x,table.frame)
    ax.set(xlabel="Shield1 frame",ylabel="Unique ID points")
    ax.legend(ncol=4)
    fig.tight_layout()
    fig.savefig(OUT/"support_distribution.png",dpi=135)
    plt.close(fig)

    axis=np.array([.975002,.22058,-.0267369]);axis/=np.linalg.norm(axis)
    side=np.cross(np.array([0,0,1]),axis);side/=np.linalg.norm(side)
    fig,axes=plt.subplots(2,3,figsize=(12,7))
    for ax,frame in zip(axes.flat,FRAMES):
        seed=table.set_index("frame").loc[frame,["seed_x","seed_y","seed_z"]].to_numpy(float)
        cloud=points[points.frame.eq(frame)]
        xy=(cloud[["x","y","z"]]-seed)@np.array([axis,side]).T
        for code,label,color in zip(range(4),CLASSES,COLORS):
            m=cloud["class"].eq(code)
            ax.scatter(xy.loc[m,0],xy.loc[m,1],s=3,c=color,label=label,alpha=.8)
        ax.set_title(f"Frame {frame}")
        ax.set_xlabel("Along tunnel (m)")
        ax.set_ylabel("Across tunnel (m)")
        ax.set_xlim(-12,18)
        ax.set_ylim(-8,8)
        ax.set_aspect("equal")
    h,l=axes[0,0].get_legend_handles_labels()
    fig.legend(h,l,ncol=4,loc="lower center")
    fig.tight_layout(rect=(0,.06,1,1))
    fig.savefig(OUT/"point_support_classes.png",dpi=135)
    plt.close(fig)

def main():
    table=pd.read_csv(RUN/"coarse_fine.csv",float_precision="round_trip")
    points=pd.read_csv(RUN/"support_points.csv",float_precision="round_trip")
    seeds=table[table.pose.eq("seed")].copy()
    assert seeds.frame.tolist()==FRAMES
    assert (table.input==table.f_only+table.c_only+table.both+table.neither).all()
    assert (table.neither==table.no_coarse_leaf+table.no_planar_leaf+table.normal_distance_fail+table.coverage_fail).all()
    assert (table.fine==table.f_only+table.both).all()
    assert not points.duplicated(["frame","point_index"]).any()
    counts=points.groupby(["frame","class"]).size().unstack(fill_value=0).reindex(columns=range(4),fill_value=0)
    assert np.array_equal(counts.to_numpy(),seeds[["neither","f_only","c_only","both"]].to_numpy())
    coarse=points[points["class"].isin((2,3))]
    assert coarse.rep_distance.le(.30+1e-9).all()
    assert (coarse.normal_distance.le(.10+1e-9)&coarse.normal_distance.le(2*np.sqrt(coarse.raw_l0)+1e-9)).all()
    assert coarse.raw_l1.ge(2*coarse.raw_l0-1e-9).all()
    assert coarse.rep_count.ge(6).all()

    history=pd.read_csv("docs/m2_r2_native/FRAMEWISE_DIRECTION_RESULTS.csv",float_precision="round_trip").query("scene=='shield'").set_index("frame")
    frozen=pd.read_csv("/home/jian/m4_handoff_ws/run/full/F.csv",float_precision="round_trip").set_index("frame")
    replay=pd.read_csv(RUN/"F.csv",float_precision="round_trip").set_index("frame")
    fields="stamp_ns x y z qx qy qz qw match_x match_y match_z corrections input selected effective".split()
    assert replay.loc[FRAMES,fields].equals(frozen.loc[FRAMES,fields])
    np.testing.assert_array_equal(seeds.fine,history.loc[FRAMES].first_effective)
    np.testing.assert_array_equal(seeds.input,history.loc[FRAMES].input)

    idx=pd.read_csv(RUN/"index.csv").iloc[0].to_dict()
    idx["peak_replay_rss_kib"]=int(re.search(r"Maximum resident set size \(kbytes\): (\d+)",(RUN/"resource.txt").read_text())[1])
    axis=np.array([.975002,.22058,-.0267369]);axis/=np.linalg.norm(axis)
    single=coarse[coarse["class"].eq(2)]
    directional=pd.Series((single[["nx","ny","nz"]].to_numpy()@axis)**2,index=single.index)
    normal_total=directional.groupby(single.frame).sum()
    table["c_only_normal_square_axis_sum"]=np.where(table.pose.eq("seed"),table.frame.map(normal_total).fillna(0),np.nan)
    table["focus_gate_eligible"]=table.pose.eq("seed")&table.frame.isin(FOCUS)
    table["meets_support_count"]=table.c_only.ge(250)&table.c_only.ge(.2*table.fine)
    qualifying=int((table.focus_gate_eligible&table.meets_support_count).sum())
    passed=qualifying>=2
    table.to_csv(OUT/"COARSE_FINE_SUPPORT.csv",index=False)
    seeds=table[table.pose.eq("seed")]
    cols=["frame","pose","input","fine_ms","coarse_ms"]
    table[cols].assign(scope="serial_audit_queries_only").to_csv(OUT/"RUNTIME_RESULTS.csv",index=False)
    pd.DataFrame([idx]).to_csv(OUT/"COARSE_INDEX_RECEIPT.csv",index=False)
    out=OUT/"support_points"
    out.mkdir(exist_ok=True)
    for frame,cloud in points.groupby("frame"):
        cloud.to_csv(out/f"{frame}.csv.gz",index=False,compression={"method":"gzip","mtime":0})
    f=history.loc[FRAMES].reset_index()[["frame","pred_conditional_ax_m","fit_conditional_ax_m","post_conditional_ax_m"]]
    f["baseline"]="F-ID"
    reference=pd.read_csv(RUN/"reference.tsv",sep=r"\s+",names=["stamp_ns","rx","ry","rz"])
    eval_pose=replay.loc[FRAMES,["stamp_ns","match_x","match_y","match_z"]].reset_index().merge(reference,how="left",on="stamp_ns")
    error=eval_pose[["match_x","match_y","match_z"]].to_numpy()-eval_pose[["rx","ry","rz"]].to_numpy()
    along=error@axis
    f["fit_conditional_3d_m"]=np.linalg.norm(error,axis=1)
    f["fit_conditional_lateral_m"]=np.linalg.norm(error-along[:,None]*axis,axis=1)
    assert np.allclose(f.fit_conditional_ax_m,along,atol=1e-9,equal_nan=True)
    f["joint_result"]="PENDING" if passed else "BLOCKED_SUPPORT"
    f.to_csv(OUT/"FIXED_STATE_RESULTS.csv",index=False)
    status="PENDING" if passed else "BLOCKED"
    gates=dict(asset_and_classification="PASS",exclusive_support="PASS" if passed else "FAIL",
               fixed_state= status,shield_short=status,iilabs=status,production_runtime=status,full_return=status,ros1=status)
    data=dict(task="M4-R4-EXCLUSIVE-COARSE-SUPPORT-FINE-REGISTRATION",gates=gates,
              focus_frames=FOCUS,focus_qualified=qualifying,focus_required=2,
              fine_counts_equal_m2_r2=True,baseline_pose_and_observations_equal_frozen=True,
              coarse_index=idx,seed_counts=seeds[["frame","input","f_only","c_only","both","neither","fine","c_only_ratio_fine"]].to_dict("records"))
    data["reference_baseline_only"]=dict(focus_pair_axial_rmse_m=float(np.sqrt(np.mean(f[f.frame.isin((2548,2557))].fit_conditional_ax_m**2))),matches=int(f.fit_conditional_ax_m.notna().sum()))
    (OUT/"results.json").write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")
    plot(seeds,points)
    print(json.dumps(gates))

if __name__=="__main__":
    main()
