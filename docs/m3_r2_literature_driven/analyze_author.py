#!/usr/bin/env python3
"""Evaluate the original online odometry in its own frame and record alignment."""
import csv
import json
from pathlib import Path
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation


def rigid_alignment(estimate, reference):
    source_mean, target_mean = np.mean(estimate, axis=0), np.mean(reference, axis=0)
    u, _, v = np.linalg.svd((estimate-source_mean).T@(reference-target_mean))
    adjust = np.eye(3)
    adjust[-1,-1] = np.linalg.det(v.T @ u.T)
    rotation = v.T @ adjust @ u.T
    return rotation, target_mean-rotation@source_mean


def bracket(time, reference):
    i = np.clip(np.searchsorted(reference[:,0], time), 1,len(reference)-1)
    valid = (time>=reference[0,0])&(time<=reference[-1,0])
    return valid&(reference[i,0]-reference[i-1,0]<=.15)


def main():
    run, reference = map(Path,sys.argv[1:])
    out = Path(__file__).resolve().parent
    trajectory = np.loadtxt(run/"trajectory.tum")
    gt = np.loadtxt(reference)
    lever = np.array([-.006253,.011775,.10825])
    point = trajectory[:,1:4]+Rotation.from_quat(trajectory[:,4:8]).apply(lever)
    valid = bracket(trajectory[:,0], gt)
    ref = np.column_stack([np.interp(trajectory[:,0],gt[:,0],gt[:,k]) for k in (1,2,3)])
    R,t=rigid_alignment(point[valid],ref[valid])
    fixed = point@R.T+t
    delta = np.linalg.norm(fixed[valid]-ref[valid],axis=1)
    start = 1691509832.056944282
    sample = [int(np.argmin(np.abs(trajectory[:,0]-(start+s)))) for s in (20.004,33.007)]
    a,b=sample
    if not valid[a] or not valid[b]:
        raise ValueError("reference gap at chord endpoints")
    pair_indices = np.searchsorted(trajectory[:,0],trajectory[:,0]+1.)
    good = (pair_indices<len(trajectory))&valid
    neighbors = np.minimum(pair_indices,len(trajectory)-1)
    good &= valid[neighbors]&(trajectory[neighbors,0]-trajectory[:,0]<1.15)
    rpe = np.linalg.norm((fixed[neighbors]-fixed)-(ref[neighbors]-ref),axis=1)
    rms = lambda x: float(np.sqrt(np.mean(np.square(x))))
    resources=(run/"timing.txt").read_text()
    vals=re.search(r"\n\s+Elapsed .*?\): ([0-9:.]+)",resources)
    wall = sum(float(x)*60**i for i,x in enumerate(reversed(vals[1].split(":"))))
    mem=int(re.search(r"Maximum resident set size \(kbytes\): (\d+)",resources)[1])
    result={
        "dataset":"ENWIDE_TunnelD", "protocol":"AUTHOR_ONLINE_GEOMETRY_ODOMETRY",
        "status":"COMPLETE", "input_clouds":1189, "logged_poses":len(point), "position_reference_pairs":int(valid.sum()),
        "rigid_position_rmse_m":rms(delta),"rigid_position_p95_m":float(np.quantile(delta,.95)),
        "position_rpe_near_1s_rmse_m":rms(rpe[good]), "chord_bievr_m":float(np.linalg.norm(point[b]-point[a])),
        "chord_ms60_m":float(np.linalg.norm(ref[b]-ref[a])), "chord_start_s":trajectory[a,0]-start,
        "chord_end_s":trajectory[b,0]-start,"wall_s":wall,"host_hz_offline":len(point)/wall,"peak_rss_kib":mem,
        "paper_position_rmse_m":4.35,"paper_relative_error_rmse_percent":10.8,
    }
    with (out/"ORIGINAL_METHOD_REPRODUCTION_RESULTS.csv").open("w") as stream:
        writer=csv.DictWriter(stream,fieldnames=result,lineterminator="\n")
        writer.writeheader()
        writer.writerow(result)
        writer.writerow({"dataset":"GEODE_Shield1","protocol":"AUTHOR_ONLINE_GEOMETRY_ODOMETRY","status":"BLOCKED_DATA",
                         "paper_position_rmse_m":.256,"paper_relative_error_rmse_percent":2.1})
    (run/"metrics.json").write_text(json.dumps(result,indent=2)+"\n")
    (out/"AUTHOR_DIAGNOSTIC_ALIGNMENT.json").write_text(json.dumps({"rotation":R.tolist(),"translation":t.tolist(),
        "note":"whole-run rigid position alignment for odometry only. No scaling. Not used by fixed candidates."},indent=2)+"\n")
    np.savetxt(out/"AUTHOR_ENWIDE_ODOMETRY.tum",trajectory,fmt="%.9f")
    fig,axes=plt.subplots(1,2,figsize=(11,4),constrained_layout=True)
    axes[0].plot(ref[valid,0],ref[valid,1],label="MS60",color="#34495e")
    axes[0].plot(fixed[:,0],fixed[:,1],label="BIEVR-LIO",color="#c45a31")
    axes[0].set(xlabel="Reference X (m)",ylabel="Reference Y (m)",aspect="equal",title="Rigid-aligned online odometry")
    axes[0].legend()
    axes[1].plot(trajectory[valid,0]-start,delta,color="#c45a31")
    axes[1].axvspan(20.004,33.007,color="#537d9c",alpha=.15)
    axes[1].set(xlabel="Time from frozen evaluation start (s)",ylabel="Position error (m)",title="Independent MS60 position")
    fig.savefig(out/"AUTHOR_ENWIDE_ODOMETRY.png",dpi=145)
    plt.close(fig)
    figure, panels=plt.subplots(1,2,figsize=(11,4.7),constrained_layout=True)
    for panel, at in zip(panels, (20,33)):
        scans={name:sorted(run.glob(f"{at:03d}_{name}_*.npy")) for name in ("fine","coarse","registered")}
        selected={name:np.load(files[0]) for name,files in scans.items() if files}
        for name,color in (("registered","#a9a9a9"),("coarse","#3b78a4"),("fine","#da672a")):
            cloud=selected[name]
            center=np.median(selected["fine"],axis=0)
            take=np.abs(cloud-center).max(axis=1)<9.
            data=(cloud[take]-center)[::3 if name=="registered" else 1]
            panel.scatter(data[:,0],data[:,2],s=.8 if name=="registered" else 2,c=color,alpha=.75,label=name)
        panel.set(xlabel="Local x (m)",ylabel="Local z (m)",title=f"Actual author point selections at ≈{at} s",aspect="equal")
        panel.legend(fontsize=7)
    figure.savefig(out/"AUTHOR_MID_SAMPLING_ENWIDE.png",dpi=145)
    print(json.dumps(result, indent=2))


if __name__=="__main__":
    main()
