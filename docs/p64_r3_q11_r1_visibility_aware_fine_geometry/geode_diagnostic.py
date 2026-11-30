"""Sensor geometry repeatability in real GEODE tunnel scans without a certified prior."""
import argparse
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from inherited import Q8, read_pcd, rows, transform, pcd, write, vector
from geometry import Geometry


def t(row):
    return np.array([[float(row[f"state{i}{j}"]) for j in range(4)] for i in range(4)])


def run(out):
    out.mkdir(exist_ok=True,parents=True)
    log=[]
    for case in ("G1","G2","G3"):
        trajectory=rows(Q8/"native"/case/"trajectory.csv")
        first=None
        for f in (8,9,10):
            p=read_pcd(Q8/"inputs"/case/f"scan_{f:02d}.pcd")
            p=p[(np.linalg.norm(p,axis=1)>=.4)&(np.linalg.norm(p,axis=1)<=12.)]
            _,ix=np.unique(np.floor(p/.055),axis=0,return_index=True)
            p=p[np.sort(ix)]
            features=Geometry(p).describe(np.arange(len(p)))
            v=features["valid"]
            n=features["normal"][v]
            eig,U=np.linalg.eigh(n.T@n)
            detail=features["fine"]
            points=transform(p[detail],t(trajectory[f]))
            if first is None:
                first=points
                d=np.zeros(len(points))
                pcd(out/f"{case}_frame8_feature_proposals.pcd",p[detail])
            else:
                d=cKDTree(first).query(points)[0]
            log.append(dict(case=case,scope="TEMPORAL_REPEATABILITY_IN_UNQUALIFIED_MAP_FRAME",
                            index=f,source_points=len(p),proposals=int(detail.sum()),
                            weak_translation_ratio=eig[0]/sum(eig),weak_sensor_axis=vector(U[:,0]),
                            repeats_within_5cm=int((d<.05).sum()),
                            median_repeat_distance_m=np.median(d),
                            prior_contract="COMPRESSED_ADJACENT_SLAM_GEOMETRY_ONLY",
                            confirmed_conflicts=0,status="PCA_PROPOSALS_PHYSICAL_CLASS_UNVERIFIED"))
    write(out/"geometry.csv",log)


if __name__=="__main__":
    a=argparse.ArgumentParser()
    a.add_argument("out",type=Path)
    run(a.parse_args().out)
