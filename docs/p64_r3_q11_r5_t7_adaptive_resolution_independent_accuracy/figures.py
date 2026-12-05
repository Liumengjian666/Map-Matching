"""Create reproducible static plots from real scan and trajectory records."""
import argparse
import gzip
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from independent import rows


def plots(work,out):
    rr=work/"independent"
    curves=rr/"W3_DENSE_OBJECTIVE_CURVES.csv"
    p=rr/"W3_REAL_SURFACE_CORRESPONDENCES.csv"
    out.joinpath(curves.name).write_bytes(curves.read_bytes())
    out.joinpath(p.name+".gz").write_bytes(gzip.compress(p.read_bytes(),mtime=0))
    ref=next(x for x in rows(out/"INDEPENDENT_REFERENCE_MANIFEST.csv") if x["region"]=="W3" and x["frame"]=="35")
    acc=rows(out/"INDEPENDENT_ACCURACY_RESULTS.csv")
    cloud=rows(p)
    colors={"COARSE":"#206885","FINE":"#d66629"}
    fig,ax=plt.subplots(2,2,figsize=(10.,7.1),constrained_layout=True)
    pcd=[]
    for col,seed in enumerate((-.10,.10)):
        for k,layer in enumerate(colors):
            r=[x for x in rows(curves) if float(x["seed_m"])==seed and x["layer"]==layer]
            x=[1000*(float(q["offset_m"])+seed) for q in r]
            c=colors[layer]
            ax[0,col].plot(x,[float(q["actual_cost"])*10000 for q in r],c=c,label=layer+" reassociated")
            ax[0,col].plot(x,[float(q["fixed_cost"])*10000 for q in r],c=c,ls=":",label=layer+" fixed")
            best=next(q for q in acc if q["region"]=="W3" and q["frame"]=="35" and float(q["weak_seed_m"])==seed
                      and float(q["bound_m"])==.12 and q["method"]==("A0_COARSE","A1_FINE")[k])
            ax[0,col].axvline(1000*(seed+float(best["step"])),color=c,alpha=.5)
            entries=[q for q in cloud if q["layer"]==layer and float(q["seed_m"])==seed]
            stride=max(1,len(entries)//500)
            coords=np.array([np.fromstring(q["actual_map"],sep=";") for q in entries[::stride]])
            axs=ax[1,col]
            axs.scatter(coords[:,1],coords[:,2],s=4,label=layer,alpha=.50,c=c,linewidths=0)
            pcd.extend(np.c_[coords,np.full(len(coords),col*2+k)])
        anchor=float(ref["reference_weak_from_anchor_m"])*1000
        ax[0,col].axvline(anchor,c="#303030",ls="--",label="OptiTrack")
        ax[0,col].axvspan((seed-.12)*1000,(seed+.12)*1000,color="#9aa1a9",alpha=.08)
        ax[0,col].set(title=f"W3 frame 35 · initial weak shift {seed*1000:+.0f} mm",
                      xlabel="Weak offset from causal anchor (mm)",ylabel="Clipped point-plane loss (cm²)")
        ax[0,col].legend(fontsize=6.5,ncol=2,frameon=False)
        ax[1,col].set(xlabel="Map Y (m)",ylabel="Map Z (m)",title="Actual map samples behind the fitted patches")
        ax[1,col].legend(frameon=False,fontsize=7)
    fig.savefig(out/"W3_weak_curves_and_surfaces.png",dpi=125)
    plt.close(fig)
    pts=np.asarray(pcd)
    header=("VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
            f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA ascii")
    np.savetxt(out/"W3_actual_map_samples.pcd",pts,fmt="%.5f %.5f %.5f %d",header=header,comments="")
    r=rows(out/"DIRECTIONAL_UPDATE_RESULTS.csv")
    fig,ax=plt.subplots(1,2,figsize=(9.1,3.8),constrained_layout=True)
    for a,region in zip(ax,("development","transfer")):
        for mode in "ABDJK":
            g=[q for q in r if q["window"]==region and q["arm"]==mode and float(q["perturbation_m"])==1.9]
            a.plot([int(x["frame"]) for x in g],[float(x["weak_delta_vs_zero_native_m"]) for x in g],label=mode)
        a.axvline(12,color="0.65",ls=":")
        a.set(title=region.capitalize(),xlabel="Lidar scan index",ylabel="Weak displacement vs native zero branch (m)")
        a.legend(frameon=False,fontsize=8)
    fig.savefig(out/"causal_directional_tracks.png",dpi=125)
    plt.close(fig)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("work",type=Path)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    plots(a.work,a.output)
