"""Generate immutable scientific figures from independently evaluated traces."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from evaluate import rows

ARMS=("A","ICP","GICP","MRNDT","D0","E0","T10")
NAMES=dict(A="Native NDT",ICP="Point-plane ICP",GICP="PCL GICP",MRNDT="Multi-resolution NDT",
           D0="Full candidate bank",E0="Shared profile E0",T10="Frozen T10")
WINDOWS=("turn","east","west","loop_independent")
COLOR=dict(zip(ARMS,["#345f76","#914c1d","#247151","#857753","#81576e","#377b84","#c24654"]))
STYLE=dict(zip(ARMS,["-","-","-","--",":","-.", "--"]))


def draw(folder):
    results=rows(folder/"TIMESERIES.csv")
    summary=rows(folder/"INDEPENDENT_ACCURACY_RESULTS.csv")
    complete={(q["window"],q["arm"]) for q in summary if q.get("output_ratio")=="1.0"}

    def pick(window,trial,arm):
        return [r for r in results if (r["window"],r["trial"],r["arm"])==(window,trial,arm)]

    def array(records,field):
        return np.array([float(row[field]) for row in records])

    def save(fig,name):
        fig.savefig(folder/(name+".png"),dpi=175,bbox_inches="tight")
        plt.close(fig)

    fig,axes=plt.subplots(2,2,figsize=(10,7),layout="constrained")
    for ax,window in zip(axes.flat,WINDOWS):
        ref=pick(window,"normal","A")
        if ref:ax.plot(array(ref,"ref_x"),array(ref,"ref_y"),color="#1c2630",lw=2.2,label="OptiTrack")
        for arm in ARMS:
            if (window,arm) not in complete: continue
            t=pick(window,"normal",arm)
            ax.plot(array(t,"x"),array(t,"y"),color=COLOR[arm],ls=STYLE[arm],lw=1.1,label=NAMES[arm])
        ax.set(title=window.replace("_"," "),xlabel="Map x (m)",ylabel="Map y (m)",aspect="equal")
        ax.grid(alpha=.18)
    axes.flat[0].legend(loc="best",fontsize=7)
    fig.suptitle("Independent localization trajectories in the fixed prior map")
    save(fig,"trajectories")

    fig,axes=plt.subplots(4,1,figsize=(10,10),layout="constrained")
    for ax,window in zip(axes,WINDOWS):
        for arm in ARMS:
            if (window,arm) not in complete:continue
            t=pick(window,"normal",arm)
            ax.plot(array(t,"t_s"),100*array(t,"ape_m"),label=NAMES[arm],color=COLOR[arm],ls=STYLE[arm],lw=1)
        ax.set(title=window.replace("_"," "),xlabel="Reference time (s)",ylabel="Translation APE (cm)")
        ax.grid(alpha=.2)
    axes[0].legend(ncol=4,fontsize=7)
    fig.suptitle("Absolute position error without trajectory alignment")
    save(fig,"error_over_time")

    fig,axes=plt.subplots(3,2,figsize=(10,9),sharex=True,layout="constrained")
    for i,window in enumerate(WINDOWS[:3]):
        for j,trial in enumerate(["X-1.5","X1.5"]):
            ax=axes[i,j]
            for arm in ARMS:
                t=pick(window,trial,arm)
                if not t:continue
                ax.plot(array(t,"t_s"),array(t,"weak_signed_m"),label=NAMES[arm],color=COLOR[arm],ls=STYLE[arm])
            ax.axhspan(-.2,.2,color="#348c73",alpha=.09)
            ax.set(title=window+" · "+trial+" m",xlabel="Time (s)",ylabel="Signed map-X error (m)")
            ax.grid(alpha=.2)
    axes[0,0].legend(ncol=2,fontsize=7)
    fig.suptitle("Longitudinal component against OptiTrack, controlled initial-state shifts")
    save(fig,"directional_error")

    fig,ax=plt.subplots(figsize=(8,5),layout="constrained")
    for arm in ARMS:
        group=[q for q in summary if q["arm"]==arm and q.get("output_ratio")=="1.0"]
        if not group:continue
        ax.scatter([float(q["scan_median_ms"]) for q in group],
                   [100*float(q["ate_rmse_m"]) for q in group],s=53,
                   label=NAMES[arm],c=COLOR[arm],alpha=.88)
    ax.set(xlabel="C++ scan median (ms)",ylabel="Independent ATE RMSE (cm)",title="Accuracy and processing cost per complete normal window")
    ax.axvline(100,color="#273c4b",ls=":",label="100 ms scan period")
    ax.grid(alpha=.2); ax.legend(fontsize=8)
    save(fig,"accuracy_runtime")

    fig,axes=plt.subplots(2,1,figsize=(9,6),layout="constrained")
    independent=pick("west","normal","T10")
    if independent:
        t=array(independent,"t_s")
        states=np.array([int(r["risk"] or 0) for r in independent])
        axes[0].step(t,states,where="post",color="#345f76")
        marks=np.flatnonzero(np.array([r["switch"]=="1" for r in independent]))
        axes[0].scatter(t[marks],states[marks],color="#c24654",label="Submitted switch")
    timed=[r for r in rows(folder/"FROZEN_FUSIONPORTABLE_PATH_TIMING.csv") if r["injection_m"]=="1.9"]
    if timed:
        t=np.array([(int(r["stamp_ns"])-int(timed[0]["stamp_ns"]))/1e9 for r in timed])
        states=np.array([int(r["risk"] or 0) for r in timed])
        axes[1].step(t,states,where="post",color="#345f76")
        for label,color in [("probe","#247151"),("full","#c24654")]:
            keep=np.array([r["path"]==label for r in timed])
            axes[1].scatter(t[keep],states[keep],c=color,label=label.title())
        choose=np.array([r["switch"]=="1" for r in timed])
        axes[1].scatter(t[choose],states[choose],facecolors="none",edgecolors="#1c2630",s=90,label="Submitted switch")
        axes[1].legend(fontsize=8)
    for ax,title in zip(axes,("Independent IILABS west, no perturbation",
                              "Frozen FusionPortable engineering diagnostic, +1.90 m")):
        ax.set(title=title,ylim=(-.15,2.35),yticks=[0,1,2],xlabel="Time (s)",ylabel="Risk state")
        ax.grid(alpha=.2)
    save(fig,"risk_events")


if __name__=="__main__":
    p=argparse.ArgumentParser(); p.add_argument("folder",type=Path)
    draw(p.parse_args().folder)
