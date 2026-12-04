"""Plot shared physical correspondence sites and actual UKF trajectories."""
import csv
import gzip
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

d=Path(sys.argv[1])
def table(f):
    with f.open() as source:return list(csv.DictReader(source))

rows=[r for r in table(d/"PHYSICAL_SUPPORT_POINT_PAIRS.csv") if r["perturb_m"]=="0.1"]
def columns(data,names):
    return np.array([[float(r[n]) for n in names] for r in data])
def reshape(pts):
    return pts - pts.mean(axis=0)
xyz=columns(rows,["source_x","source_y","source_z"])
target=columns(rows,["map_x","map_y","map_z"])
keep=np.array([r["chosen"]=="1" for r in rows])
bad=~keep
fig,ax=plt.subplots(1,2,figsize=(11,4.5),layout="constrained")
for a,(i,j) in zip(ax,[(0,1),(0,2)]):
    a.scatter(target[:,i],target[:,j],s=1,c="#8195a0",alpha=.30,label="Leica target")
    a.scatter(xyz[bad,i],xyz[bad,j],s=2,c="#de7136",alpha=.45,label="not selected")
    a.scatter(xyz[keep,i],xyz[keep,j],s=2,c="#137f81",alpha=.63,label="selected")
    a.set_aspect("equal");a.set_xlabel("map X (m)");a.set_ylabel(f"map {'YZ'[j-1]} (m)")
ax[0].legend(loc="best",markerscale=3)
fig.suptitle("FusionPortable 1350 · reliability selection on measured returns")
fig.savefig(d/"physical_support.png",dpi=170);plt.close(fig)

pairs=table(d/"PHYSICAL_MODE_GEOMETRY.csv")
if pairs:
    frames=sorted({r["frame"] for r in pairs})
    fig,axes=plt.subplots(len(frames),2,figsize=(11,3*len(frames)),squeeze=False,layout="constrained")
    for ax,frame in zip(axes,frames):
        data=[r for r in pairs if r["frame"]==frame]
        slot=min({r["slot"] for r in data},key=lambda k:-sum(r["slot"]==k and r["selected"]=="1" for r in data))
        data=[r for r in data if r["slot"]==slot]
        flag=np.array([r["selected"]=="1" for r in data])
        for a,part in zip(ax,"ab"):
            q=columns(data,[f"q{part}{j}" for j in "xyz"])
            p=columns(data,[f"scan_{part}_{j}" for j in "xyz"])
            a.scatter(q[:,0],q[:,1],s=2,c="#8195a0",label="Leica target",alpha=.45)
            a.scatter(p[flag,0],p[flag,1],s=4,c="#007f79",label="difference supports",alpha=.65)
            a.set_aspect("equal");a.set_xlabel("map X (m)");a.set_ylabel("map Y (m)")
            a.set_title(f"{frame} · {'base' if part=='a' else 'alternative slot '+slot}")
    axes[0,0].legend()
    fig.savefig(d/"physical_mode_geometry.png",dpi=170);plt.close(fig)

with gzip.open(d/"CAUSAL_TRAJECTORIES.csv.gz","rt") as source:rows=list(csv.DictReader(source))
windows=sorted({x["window"] for x in rows})
fig,axes=plt.subplots(len(windows),2,figsize=(11,2.65*len(windows)),squeeze=False,layout="constrained")
for ax,window in zip(axes,windows):
    base=[r for r in rows if r["window"]==window and r["arm"]=="A"]
    reference=columns(base,["state03","state13","state23"])
    for arm in "ABCDEFG":
        arm_rows=[r for r in rows if r["window"]==window and r["arm"]==arm]
        if not arm_rows:continue
        pts=columns(arm_rows,["state03","state13","state23"])
        ax[0].plot(pts[:,0],pts[:,1],label=arm)
        ax[1].plot(np.arange(len(pts)),1000*(pts[:,0]-reference[:,0]),label=arm)
    ax[0].set_title(window);ax[0].set_xlabel("map X (m)");ax[0].set_ylabel("map Y (m)")
    ax[1].set_ylabel("map X relative to A (mm)");ax[1].set_xlabel("scan index")
axes[0,0].legend(ncol=4)
fig.savefig(d/"causal_trajectories.png",dpi=150);plt.close(fig)
