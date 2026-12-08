#!/usr/bin/env python3
"""Score author ablations, then evaluate frozen return predictions in one prefix frame."""
import argparse
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "m3_r2_reproduction_closure"))
from evaluate_evo import evaluate

ORIGIN = 1706671289.699506
OUTBOUND_LIMIT = 1706671529.7


def align(estimate, reference):
    x = estimate - estimate.mean(axis=0)
    y = reference - reference.mean(axis=0)
    u, sv, vt = np.linalg.svd(x.T @ y)
    d = np.diag([1., 1., np.linalg.det(vt.T @ u.T)])
    r = vt.T @ d @ u.T
    return r, reference.mean(axis=0) - r @ estimate.mean(axis=0), sv / len(x)


def associate(query, ref, max_gap=.06):
    k = np.searchsorted(ref[:, 0], query)
    a = np.maximum(k-1, 0)
    b = np.minimum(k, len(ref)-1)
    idx = np.where(np.abs(ref[a,0]-query)<np.abs(ref[b,0]-query),a,b)
    return ref[idx,1:4], np.abs(ref[idx,0]-query)<=max_gap


def rmse(x):
    return float(np.sqrt(np.mean(np.asarray(x)**2)))


def odometry(args):
    prior = args.work.parent / "docs/m3_r2_reproduction_closure"
    ref = np.loadtxt(args.ref)
    axis = np.linalg.svd(ref[:,1:4]-ref[:,1:4].mean(axis=0),full_matrices=False)[2][0]
    baseline = prior / "SHIELD1_AUTHOR_TRAJECTORY.tum"
    out = args.output

    receipt = []
    timings = []
    fig, ax = plt.subplots(2, 1, figsize=(10,7), layout="constrained")
    ax[0].plot(ref[:,0]-ORIGIN, ref[:,1:4]@axis, label="MS60", color="black", linewidth=1)
    ax[1].set(xlabel="Time since first original output (s)",ylabel="Longitudinal error (m)",yscale="symlog")
    ax[0].set(xlabel="Time since first original output (s)",ylabel="Position projected onto axis (m)")
    for mode, paper in zip("ABCD",[None,None,.401,.256]):
        path = baseline if mode=="D" else args.work / mode / "trajectory.tum"
        if not path.is_file():
            receipt.append({"arm":mode,"status":"BLOCKED_MISSING_TRAJECTORY"})
            continue
        row=evaluate(path,args.ref,5427,"geode_native")
        traj=np.loadtxt(path)
        r=np.array(row["alignment_rotation"])
        t=np.array(row["alignment_translation"])
        aligned=traj[:,1:4]@r.T+t
        matched,ok=associate(traj[:,0],ref)
        axis_e=(aligned[ok]-matched[ok])@axis
        ax[0].plot(traj[:,0]-ORIGIN,aligned@axis,label=mode,linewidth=.9)
        ax[1].plot(traj[ok,0]-ORIGIN,axis_e,label=mode,linewidth=.8)
        runtime_path=args.work/(mode if mode!="D" else "D_timing")/"frame_runtime.csv"
        config_window="full" if mode!="D" else "outbound_prefix_matched_only"
        timing=pd.read_csv(runtime_path)
        receipt.append({
            "arm":mode,"paper_ate_m":paper,
            "status":"failure_relative_motion" if row["rpe_10m_nominal_rmse_percent"]>20 else "tracked",
            "axial_rmse_m":rmse(axis_e),
            "input_clouds":row["input_clouds"],"output_poses":row["output_poses"],
            "associated":row["associated"],"ate_se3_rmse_m":row["ate_se3_rmse_m"],
            "rpe_10m_nominal_rmse_percent":row["rpe_10m_nominal_rmse_percent"],
            "rpe_10m_chord_ratio_rmse_percent":row["rpe_10m_chord_ratio_rmse_percent"],
            "path_est_m_matched":row["path_est_m_matched"],"path_ref_m_matched":row["path_ref_m_matched"],
            "chord_est_m_full":row["chord_est_m_full"],
            "reference_tail_gap_s":row["end_uncovered_output_s"]})
        for window in (["outbound"] if mode=="D" else ["full","outbound"]):
            data=timing if window=="full" else timing[timing.stamp_ns<OUTBOUND_LIMIT*1e9]
            stats={"arm":mode,"scope":window,"rows":len(data),"existing_trajectory":mode=="D","source":config_window}
            for col in ("selected_points","effective_points","sample_ms","registration_ms","frame_ms"):
                stats[col+"_mean"]=data[col].mean()
                stats[col+"_p50"]=data[col].median()
                stats[col+"_p95"]=data[col].quantile(.95)
            timings.append(stats)
    ax[0].legend()
    ax[1].legend()
    fig.savefig(out/"AUTHOR_ABLATION_TRAJECTORIES.png",dpi=140)
    plt.close(fig)
    pd.DataFrame(receipt).to_csv(out/"AUTHOR_ABLATION_RESULTS.csv",index=False,float_format="%.9g")
    pd.DataFrame(timings).to_csv(out/"RUNTIME_RESULTS.csv",index=False,float_format="%.9g")


def frozen(args):
    raw=args.work/"fixed"
    out=args.output
    ref=np.loadtxt(args.ref)
    mapping=np.loadtxt(args.work/"prefix/trajectory.tum")
    if mapping[-1,0]>=OUTBOUND_LIMIT:
        raise ValueError("Prefix pose crosses freeze")
    from evo.core import trajectory,sync
    def pose(t,x):
        return trajectory.PoseTrajectory3D(positions_xyz=x,
            orientations_quat_wxyz=np.tile([1.,0.,0.,0.],(len(t),1)),timestamps=t)
    ref_prefix=ref[ref[:,0]<OUTBOUND_LIMIT]
    g,e=sync.associate_trajectories(pose(ref_prefix[:,0],ref_prefix[:,1:4]),
        pose(mapping[:,0],mapping[:,1:4]),max_diff=.06)
    r,t,s=align(e.positions_xyz,g.positions_xyz)
    m=pd.read_csv(raw/"map_receipt.csv").iloc[0]
    axis=m[["axis_x","axis_y","axis_z"]].to_numpy(dtype=float)
    receipt={"fit_pair_count":g.num_poses,"fit_rmse_m":rmse(np.linalg.norm(e.positions_xyz@r.T+t-g.positions_xyz,axis=1)),
        "first_ref_stamp":g.timestamps[0],"last_ref_stamp":g.timestamps[-1],
        "covariance_singular_values":s.tolist(),"rotation":r.tolist(),"translation":t.tolist(),
        "scope":"single mapping-only fit, conditional Shield native position"}
    (out/"FROZEN_REFERENCE_TRANSFORM.json").write_text(json.dumps(receipt,indent=2)+"\n")
    def residual(df):
        match,valid=associate(df.stamp_ns.to_numpy()*1e-9,ref)
        xyz=df[["x","y","z"]].to_numpy()
        errors=xyz-(match-t)@r
        axial=errors@axis
        df["reference_pair"]=valid
        df["error_m"]=np.where(valid,np.linalg.norm(errors,axis=1),np.nan)
        df["axial_error_m"]=np.where(valid,axial,np.nan)
        df["cross_axis_error_m"]=np.where(valid,np.linalg.norm(errors-axial[:,None]*axis,axis=1),np.nan)
        return df
    fixed=residual(pd.read_csv(raw/"fixed_raw.csv"))
    fixed.to_csv(out/"FIXED_MAP_REGISTRATION_RESULTS.csv",index=False,float_format="%.9g")
    candidates=residual(pd.read_csv(raw/"scores_raw.csv"))
    candidates["rank"]=candidates.groupby(["seconds","arm"]).score.rank(ascending=False,method="min").astype(int)
    groups=candidates.groupby(["seconds","arm"])
    candidates["closest_slot_proxy"]=groups.error_m.transform(
        lambda x: candidates.loc[x.idxmin(),"slot"] if x.notna().any() else -1)
    capped=groups.error_m.transform("min")
    candidates["covered_0_25m_proxy"]=np.where(capped.notna(),capped<=.25,np.nan)
    candidates["score_gap_to_winner"]=groups.score.transform("max")-candidates.score
    candidates.to_csv(out/"MULTI_CANDIDATE_RESULTS.csv",index=False,float_format="%.9g")
    rep=pd.read_csv(raw/"repeatability_raw.csv")
    rep["mid_quartile"]=pd.qcut(rep.mid_m,4,labels=False,duplicates="drop")
    repeat=[]
    for band,samples in rep.groupby("mid_quartile"):
        x=samples.abs_difference_m
        repeat.append({"mid_quartile":band,"paired_pixels":len(x),"median_abs_m":x.median(),
          "p95_abs_m":x.quantile(.95),"median_mid_m":samples.mid_m.median()})
    pd.DataFrame(repeat).to_csv(out/"STRUCTURE_REPEATABILITY_RESULTS.csv",index=False,float_format="%.9g")
    points=pd.read_csv(raw/"structure_points.csv")
    info=pd.read_csv(raw/"information_raw.csv")
    info.to_csv(out/"LOCAL_INFORMATION_AND_AXIAL.csv",index=False,float_format="%.9g")
    fig,ax=plt.subplots(2,2,figsize=(12,8),layout="constrained")
    anchor=points[points.seconds==375]
    p=anchor[["x","y","z"]].to_numpy()
    if len(p):
        along=(p-p.mean(axis=0))@axis
        inclination=p[:,2]-p[:,2].mean()
        for axes,value,name in ((ax[0,0],anchor.height*1000,"Height image (mm)"),
                                 (ax[0,1],np.hypot(anchor.grad_x,anchor.grad_y),"Gradient norm (m/m)"),
                                 (ax[1,0],1000*anchor.height_r,"Height residual (mm)"),
                                 (ax[1,1],abs(anchor.full_axial)-abs(anchor.plain_axial),"Change in axial Jacobian magnitude")):
            data=axes.scatter(along,inclination,s=3,c=value,cmap="coolwarm")
            fig.colorbar(data,ax=axes)
            axes.set(title=name,xlabel="Along tunnel (m)",ylabel="Height relative to scan mean (m)")
    fig.savefig(out/"FROZEN_HEIGHT_GRADIENTS.png",dpi=145)
    plt.close(fig)
    points.iloc[::5].to_csv(out/"FROZEN_STRUCTURE_POINT_SAMPLE.csv.gz",index=False,float_format="%.8g")


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("step",choices=["odometry","frozen"])
    parser.add_argument("work",type=Path)
    parser.add_argument("ref",type=Path)
    parser.add_argument("output",type=Path)
    a=parser.parse_args()
    (odometry if a.step=="odometry" else frozen)(a)

if __name__=="__main__":
    main()
