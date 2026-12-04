"""Produce corridor evidence from genuine sensor returns and actual spatial selections."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from experiment import readrows
from verify_theory import load_map


def plot(run, work, docs):
    case=work/"early/f1350"
    pose=np.loadtxt(case/"baseline_pose.tsv")
    candidates=readrows(docs/"MULTI_HYPOTHESIS_CONSTRAINT_RESULTS.csv")
    slot=next(i for i,row in enumerate(candidates) if row["fraction"]=="0.5" and row["arm"]=="D5")
    selected=np.loadtxt(case/f"select{slot}.txt",dtype=int)
    source=np.loadtxt(case/"base.xyz")
    transformed=source@pose[:3,:3].T+pose[:3,3]
    raw=load_map(work/"scans/scan1350.pcd")
    target=load_map(run/"ndt_map_v015.pcd")
    crop=target[np.linalg.norm(target-pose[:3,3],axis=1)<12.]
    visible=np.linalg.norm(transformed-pose[:3,3],axis=1)<12.
    rng=np.random.default_rng(45101)
    raw_ids=np.sort(rng.choice(len(raw),3000,replace=False))
    np.savez_compressed(docs/"fusionportable_frame1350_evidence.npz",
                         raw_xyz=np.array(raw[raw_ids]),raw_sample_valid_index=raw_ids,
                         ndt_source_xyz=source.astype(np.float32),ndt_source_ids=np.arange(len(source)),
                         retained_source_ids=selected,local_map_xyz=np.array(crop),map_from_lidar=pose)
    kept=visible.copy()
    kept[:]=False
    kept[selected]=True
    fig, axes=plt.subplots(1,2,figsize=(11,4.2),layout="constrained")
    ax=axes[0]
    ax.scatter(*crop[:,:2].T,s=1,c="#bfbfbf",label="Leica target crop")
    ax.scatter(*transformed[visible&~kept,:2].T,s=1,c="#cc6644",label="Removed")
    ax.scatter(*transformed[visible&kept,:2].T,s=1,c="#136a92",label="Retained, D5 50%")
    x,y=pose[:2,3]
    ax.arrow(x,y,1.3,0,width=.045,color="black",length_includes_head=True)
    ax.scatter([x,x-1.85],[y,y],marker="x",c="black",label="R5 peak locations (approx.)")
    ax.set(xlabel="Map x (m)",ylabel="Map y (m)",aspect="equal",title="FusionPortable frame 1350")
    ax.legend(fontsize=7)
    ax=axes[1]
    curves=readrows(docs/"RESOLUTION_CURVES.csv")
    for name in ("HIGH_GRID","NATIVE","LOW_GRID","TARGET_LEAF_ONLY","SOURCE_LEAF_ONLY"):
        pair=[(float(r["offset_m"]),float(r["reward"])) for r in curves if r["frame"]=="1350" and r["configuration"]==name]
        offset,reward=np.array(pair).T
        ax.plot(offset,reward/reward.max(),label=name)
    ax.set(xlabel="Weak-axis shift (m)",ylabel="Reward / same curve max",title="Grid and leaf size controls")
    ax.legend(fontsize=7)
    fig.savefig(docs/"frame1350_geometry_and_weak_axis.png",dpi=130)
    fig,ax=plt.subplots(figsize=(7,5),layout="constrained")
    rows=[r for r in readrows(run/"full_stream/track/trajectory.csv") if None not in r.values()]
    position=np.array([[float(r[f"state{j}3"]) for j in range(3)] for r in rows])
    ax.plot(*position[:,:2].T,color="#8298a7",lw=.7,label="Native replay in map frame")
    ax.plot(*position[1350:1411,:2].T,color="#b54821",lw=1.7,label="Frames 1350–1410")
    ax.set(xlabel="Map x (m)",ylabel="Map y (m)",aspect="equal",title="Recorded poses up to the decoder error")
    ax.legend()
    fig.savefig(docs/"native_replay_map_trajectory.png",dpi=130)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("run","work","docs"):
        p.add_argument(name,type=Path)
    plot(*vars(p.parse_args()).values())
