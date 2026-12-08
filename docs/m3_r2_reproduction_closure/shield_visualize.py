#!/usr/bin/env python3
"""Show actual Shield1 native point decisions and an independent author-MID inspection."""
import argparse
import json
from pathlib import Path
import struct
import subprocess

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    p=argparse.ArgumentParser()
    p.add_argument("run",type=Path)
    p.add_argument("binary",type=Path)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    poses=np.loadtxt(a.run/"trajectory.tum")
    figures=[]
    outputs={}
    for seconds in (20,60,110):
        files={s:sorted(a.run.glob(f"{seconds:03d}_{s}_*.npy")) for s in ("fine","coarse","registered")}
        if any(not f for f in files.values()):
            continue
        anchor_stamp=int(files["registered"][0].stem.split("_")[-1])*1e-9
        window=poses[abs(poses[:,0]-anchor_stamp)<3]
        if len(window)<3:
            continue
        center=poses[np.argmin(abs(poses[:,0]-anchor_stamp)),1:4]
        _,_,basis=np.linalg.svd(window[:,1:3]-window[:,1:3].mean(0))
        along=basis[0,:]
        across=np.array([-along[1],along[0]])
        frame=np.array([[*along,0.],[*across,0.],[0.,0.,1.]])
        with (a.run/f"mid_{seconds}.bin").open("wb") as stream:
            for t in (seconds-5,seconds,seconds+5):
                for snapshot in sorted(a.run.glob(f"{t:03d}_registered_*.npy")):
                    cloud=np.load(snapshot)
                    local=(cloud-center)@frame.T
                    valid=(abs(local[:,0])<8.) & (abs(local[:,1])<5.) & (abs(local[:,2])<5.)
                    crop=np.asarray(cloud[valid],dtype="<f4")
                    if len(crop):
                        stream.write(struct.pack("<I",len(crop)))
                        crop.tofile(stream)
        csv=a.run/f"mid_{seconds}.csv"
        subprocess.run([str(a.binary),str(a.run/f"mid_{seconds}.bin"),str(csv)],check=True)
        q=np.loadtxt(csv,delimiter=",",skiprows=1)
        local=(q[:,:3]-center)@frame.T
        valid=(q[:,4]>0)& (q[:,3]>0)
        selector={k:(np.load(v[0])-center)@frame.T for k,v in files.items()}
        outputs[seconds]={"source":"native online ROS snapshot, author BIEVR offline unit-weight inspection",
                          "local_geometry_points":len(q),"positive_mid_points":int(valid.sum()),
                          "mid_median_m":float(np.median(q[valid,3])) if valid.any() else None,
                          "native_fine":len(selector["fine"]),"native_coarse":len(selector["coarse"])}
        figures.append((seconds,q,local,valid,selector))
    if not figures:
        raise RuntimeError("No paired Shield1 clouds")
    fig,axes=plt.subplots(len(figures),3,squeeze=False,figsize=(13,len(figures)*3.4),constrained_layout=True)
    for row,(seconds,q,local,valid,selector) in enumerate(figures):
        for name,color,size in (("registered","#929695",.7),("coarse","#5471a6",1.5),("fine","#da6734",2)):
            xyz=selector[name]
            legal=(abs(xyz[:,0])<8.)&(abs(xyz[:,1])<5.)&(abs(xyz[:,2])<5.)
            axy=xyz[legal][::3 if name=="registered" else 1]
            axes[row,0].scatter(axy[:,0],axy[:,1],s=size,c=color,label=name,alpha=.67)
        axes[row,0].set(xlabel="Along (m)",ylabel="Across (m)",title=f"≈{seconds}s · online point categories",aspect="equal")
        axes[row,0].legend(fontsize=6)
        axes[row,1].scatter(local[::3,1],local[::3,2],s=1,c="#67737b",alpha=.45)
        axes[row,1].set(xlabel="Across (m)",ylabel="Height (m)",title="Observed cross-section",aspect="equal")
        v=q[valid,3]*1000
        dots=axes[row,2].scatter(local[valid,0],local[valid,2],c=v,s=2,cmap="magma",vmax=np.quantile(v,.98) if len(v) else 1.)
        axes[row,2].set(xlabel="Along (m)",ylabel="Height (m)",title="Offline author MID on actual points",aspect="equal")
        fig.colorbar(dots,ax=axes[row,2],label="MID (mm)")
    fig.savefig(a.output/"SHIELD1_STRUCTURE_AND_MID.png",dpi=145)
    (a.output/"SHIELD1_STRUCTURE_RECEIPT.json").write_text(json.dumps(outputs,indent=2)+"\n")


if __name__=="__main__":
    main()
