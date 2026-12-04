"""Draw recorded recovery and the actual shared-source geometry of candidate pairs."""
import csv
import gzip
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

d=Path(sys.argv[1])
rawroot=Path("run/t5_recovery")
def read(path):
    with gzip.open(path,"rt") as f:return list(csv.DictReader(f))
def columns(data,names):
    return np.array([[float(r[n]) for n in names] for r in data])
def pcd(data,path):
    data=np.asarray(data,dtype="<f4")
    with path.open("wb") as f:
        f.write(("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                 f"WIDTH {len(data)}\nHEIGHT 1\nPOINTS {len(data)}\nDATA binary\n").encode())
        data.tofile(f)
def read_xyzi(path):
    with path.open("rb") as f:
        while True:
            raw=f.readline()
            if not raw or f.tell()>4096:raise ValueError(path)
            if raw.strip()==b"DATA binary":break
        return np.fromfile(f,dtype="<f4").reshape(-1,4)[:,:3]
frames=("1350","1740","3720","4215")
fig,axes=plt.subplots(len(frames),2,figsize=(12,9.5),squeeze=False,layout="constrained")
for ax,frame in zip(axes,frames):
    local=d/"geometry_points"/f"{frame}_support.csv.gz"
    if not local.is_file():continue
    rows=read(local)
    keep=np.array([r["chosen"]=="1" for r in rows])
    legal=np.array([float(r["margin_m2"])>0 for r in rows])
    for a,key,title in zip(ax,"ab",["base","alternative"]):
        q=columns(rows,[f"{key}_{i}" for i in "xyz"])
        a.scatter(q[~keep,0],q[~keep,1],s=1,c="#92a3aa",label="removed")
        a.scatter(q[keep&~legal,0],q[keep&~legal,1],s=1.6,c="#258e87",label="kept")
        a.scatter(q[keep&legal,0],q[keep&legal,1],s=6,c="#e67827",label="positive margin")
        a.set_aspect("equal");a.set_title(f"{frame} · {title}");a.set_xlabel("map X (m)");a.set_ylabel("map Y (m)")
    if frame in ("1350","4215"):
        scan=Path("run/t1_constraint_theory/scans/scan1350.pcd") if frame=="1350" else Path("run/t4_bias_aware/scans/scan4215.pcd")
        p=read_xyzi(scan)[np.array([int(r["id"]) for r in rows])]
        pcd(p[keep],d/f"frame{frame}_retained_returns.pcd")
        pcd(p[~keep],d/f"frame{frame}_removed_returns.pcd")
axes[0,0].legend(markerscale=2,ncol=3,loc="best")
fig.savefig(d/"physical_candidate_evidence.png",dpi=145);plt.close(fig)

rows=read(d/"CAUSAL_TRAJECTORIES.csv.gz")
windows=["dev1347","test1910","test2420"]
fig,axes=plt.subplots(len(windows),2,figsize=(11,8),squeeze=False,layout="constrained")
for ax,window in zip(axes,windows):
    group=[r for r in rows if r["window"]==window]
    if not group:continue
    for arm in "ABCDEFG":
        ref=[r for r in group if r["arm"]==arm and r["protocol"]=="STATE_0"]
        branch=[r for r in group if r["arm"]==arm and r["protocol"]=="STATE_1.9"]
        if not ref or not branch:continue
        base=columns(ref,["state03","state13","state23"])
        run=columns(branch,["state03","state13","state23"])
        ax[0].plot(run[:,0],run[:,1],label=arm)
        ax[1].plot(np.arange(len(run))-12,run[:,0]-base[:,0],label=arm)
    ax[0].set_title(window);ax[0].set_xlabel("map X (m)");ax[0].set_ylabel("map Y (m)")
    ax[1].axvline(0,color="#778087",linestyle="--",linewidth=.8)
    ax[1].set_xlabel("scan index from state injection")
    ax[1].set_ylabel("map X vs unperturbed run (m)")
axes[0,0].legend(ncol=4)
fig.savefig(d/"causal_recovery.png",dpi=150);plt.close(fig)
