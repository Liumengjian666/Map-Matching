#!/usr/bin/env python3
"""Archive a measured map cutout and the true classified source points."""
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from map_assets import read_pcd, write_pcd


def xyz(path):
    with path.open("rb") as file:
        for line in file:
            if line.strip() == b"DATA binary":
                return np.memmap(path, dtype="<f4", mode="r", offset=file.tell()).reshape(-1, 3)
    raise ValueError(path)


def main():
    work, base = map(Path, sys.argv[1:])
    out = Path(__file__).resolve().parent
    run = work / "run"
    coarse = read_pcd(base / "enwide_survey_aided/target/map.pcd")[:, :3]
    groups = [xyz(run / f"map_ring/{name}.pcd") for name in ("A", "B")]
    metric = np.load(run / "map_ring/metrics.npy", mmap_mode="r")
    with (run / "fixtures/candidate_provenance.csv").open() as stream:
        row = next(row for row in csv.DictReader(stream) if row["case"]=="ENWIDE244" and row["candidate"]=="native")
    center = np.asarray([float(row[f"pose{i}3"]) for i in range(3)])
    near=(np.linalg.norm(metric[:,:3]-center,axis=1)<5)&(metric[:,-1]>0)
    support=metric[near]
    if not len(support):
        raise ValueError("No mapped overlap near frozen frame")
    # Deterministic visualization choice within actual overlap, using the median
    # support position. This choice never affects classifications or scoring.
    middle=np.median(support[:,:3],axis=0)
    origin=support[np.argmin(np.linalg.norm(support[:,:3]-middle,axis=1)),:3]
    layers=[coarse,*groups,support[:,:3]]
    cut=lambda values: np.asarray(values[np.linalg.norm(values-origin,axis=1)<.85])
    fig, axes=plt.subplots(1,3,figsize=(11,3.9),sharex=True,sharey=True,constrained_layout=True)
    outputs=[]
    # Vertical projection across the local tunnel wall, using fixed map axes.
    for index,(ax,points,label,color) in enumerate(zip(
            [*axes[:2],axes[2],axes[2]],layers,
            ["Frozen 15 cm map","TunnelS group A (5 cm)","TunnelS group B (5 cm)","Repeated-surface matches"],
            ["#666666","#2c7bb6","#a66183","#00a070"])):
        part=cut(points)
        coordinates=part-origin
        ax.scatter(coordinates[:,1],coordinates[:,2],s=8 if index==3 else 4,c=color,label=f"{label} ({len(part)})",alpha=.7)
        ax.set(xlabel="Relative map y (m)",aspect="equal",xlim=(-.85,.85),ylim=(-.85,.85))
        outputs.append(np.column_stack([part,np.full(len(part),index)]))
    axes[0].set_ylabel("Relative map z (m)")
    for ax in axes:
        ax.legend(loc="lower left",fontsize=6)
    fig.savefig(out/"ENWIDE_COARSE_FINE_PHYSICAL_CUTOUT.png",dpi=155)
    plt.close(fig)
    write_pcd(out/"ENWIDE_ACTUAL_MAPPING_CUTOUT.pcd",np.concatenate(outputs))
    source=pd.read_csv(run/"fixed/points.csv")
    source=source[(source["case"]=="ENWIDE244")&(source["map"]=="annular15")&(source.resolution==1.)]
    source[["source_id","x","y","z","patch","reliability","information","difference","value","selected"]].to_csv(
        out/"ENWIDE244_STRUCTURE_INDICES.csv.gz",index=False,compression={"method":"gzip","mtime":0})


if __name__=="__main__":
    main()
