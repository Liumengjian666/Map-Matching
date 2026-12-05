"""Publish measured cloud subsets, candidate poses and registered objective curves."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from collect import FRAMES, read


def representatives(indices, n):
    return indices[np.linspace(0, len(indices) - 1, min(n, len(indices)), dtype=int)]


def ascii_cloud(path, points):
    n = len(points)
    header = (
        "VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA ascii"
    )
    np.savetxt(path, points, fmt="%.5f %.5f %.5f %.0f", header=header, comments="")


def evidence(run, out):
    fig, axes = plt.subplots(2, 3, figsize=(11.8, 6.7), layout="constrained")
    for f, ax in zip(FRAMES, axes.flat):
        path = run / "final_matched" / str(f) / "physical_beams.npz"
        if not path.is_file():
            ax.set_title(f"Frame {f} · no shared support")
            ax.set_axis_off()
            continue
        with np.load(path) as beam:
            points = beam["fine_a"]
            selected = beam["selected"]
            idx = representatives(np.arange(len(points)), 4200)
            ax.scatter(points[idx, 0], points[idx, 1], c=np.where(selected[idx], "#117d8a", "#cc8435"),
                       s=1.8, alpha=.72, linewidths=0)
            poses = read(run / "poses" / f"final{f}.csv")
            for guide in [r for r in poses if r["kind"] == "A" or r["kind"].startswith("B_")]:
                x, y = float(guide["x"]), float(guide["y"])
                ax.scatter(x, y, s=23, c="#3c2f57")
                ax.annotate(guide["kind"].split("_")[0], (x,y), (4,3), textcoords="offset points")
            ax.set_title(f"Frame {f}")
            ax.set_aspect("equal")
            ax.set_xlabel("Map X (m)")
            ax.set_ylabel("Map Y (m)")
            if f in (1350, 4215):
                sample = [representatives(np.flatnonzero(selected), 350),
                          representatives(np.flatnonzero(~selected), 350)]
                for mask, suffix in enumerate(("retained","removed")):
                    d = sample[mask]
                    raw_cloud = np.c_[beam["source"][d], beam["ids"][d]]
                    ascii_cloud(out/f"frame{f}_{suffix}_returns.pcd", raw_cloud)
                support = [np.c_[beam[key][idx[::5]], np.full(len(idx[::5]), k)]
                           for k,key in enumerate(("coarse_a","coarse_b","fine_a","fine_b"))]
                ascii_cloud(out/f"frame{f}_candidate_surfaces.pcd", np.concatenate(support))
    fig.suptitle("Actual supported intersections · retained (teal) / removed (ochre)")
    fig.savefig(out / "physical_candidate_evidence.png", dpi=110)
    plt.close(fig)


def detail(run,out):
    fig, axes = plt.subplots(2, 2, figsize=(9.0,6.4), layout="constrained")
    for row,f in enumerate((1350,4215)):
        folder = run / "final_matched" / str(f)
        path = folder / "physical_beams.npz"
        blocks = read(folder / "structure_loss.csv")
        high = next((r for r in blocks if r["block"] == "0" and r["source"] == "RAW"), None)
        if not path.is_file() or high is None:
            for ax in axes[row]:
                ax.set_axis_off()
            continue
        center = np.array([float(high["map_"+x]) for x in ("x","y","z")])
        with np.load(path) as b:
            select = np.flatnonzero(np.linalg.norm(b["fine_a"]-center,axis=1)<.32)
            pick = representatives(select,1600)
            for col, side in enumerate(("a","b")):
                ax = axes[row,col]
                c = b["coarse_"+side][pick]
                q = b["fine_"+side][pick]
                ax.scatter(c[:,0],c[:,2],s=6,linewidths=0,alpha=.52,color="#335875",label="Native target")
                ax.scatter(q[:,0],q[:,2],s=4,linewidths=0,alpha=.60,color="#cb7224",label="35 mm map")
                ax.set(xlabel="Map X (m)",ylabel="Map Z (m)",title=f"{f} · mapped support at {side.upper()}")
                ax.set_aspect("equal",adjustable="datalim")
                ax.legend(frameon=False,fontsize=7)
    fig.suptitle("Coarse and fine surface predictions for the same measured returns")
    fig.savefig(out/"physical_resolution_detail.png",dpi=110)
    plt.close(fig)


def curves(run,out):
    fig, axes = plt.subplots(2,2,figsize=(9.4,6.4),layout="constrained")
    colors={"TARGET":"#1b4a62","10CM":"#21918c","35MM":"#d3682e","RAW":"#695080"}
    for col,f in enumerate((1350,4215)):
        native = [r for r in read(run / "poses" / f"final{f}.csv") if r["kind"]=="FULL_PROFILE"]
        axes[0,col].plot([float(r["u_m"]) for r in native], [float(r["ndt_cost"]) for r in native],
                         color=colors["TARGET"], linewidth=1.4)
        axes[0,col].set(xlabel="Weak offset (m)",ylabel="Native NDT cost", title=f"Frame {f} · DIRECT7")
        r = [x for x in read(run/"final_matched"/str(f)/"curves.csv")
             if x["residual"]=="RAY" and float(x["seed_m"])<0]
        for layer,color in colors.items():
            data = [x for x in r if x["layer"]==layer]
            if data:
                axes[1,col].plot([float(x["u_m"])*1000 for x in data],
                                 [float(x["loss"])*10000 for x in data],label=layer,color=color)
        axes[1,col].set(xlabel="Offset from causal anchor (mm)",ylabel="Clipped ray loss (cm²)",
                        title=f"Frame {f} · shared start support")
        if r:
            axes[1,col].legend(frameon=False, fontsize=7)
    fig.savefig(out / "native_and_fine_objectives.png", dpi=110)
    plt.close(fig)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    evidence(a.run,a.out)
    curves(a.run,a.out)
    detail(a.run,a.out)
