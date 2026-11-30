"""Non-blocking two-resolution first-surface audit of positive Hilti pairs."""
import argparse
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree
from fine import read_pcd, rows, write, subsample
from core import transform

REF=Path("/home/jian/p64_r3_q11_r1_ws")
sys.path.append(str(REF/"docs/p64_r3_q11_r1_visibility_aware_fine_geometry"))
from ray_model import PointMap


def run(event,raw,map_path,out):
    obs=np.load(raw)
    slots=np.loadtxt(event/"slots.tsv",ndmin=2)
    winners=rows(event/"fine_ranking.csv")
    best=int(next(w["index"] for w in winners if w["rank"]=="1"))
    origin=slots[:,4:].reshape(-1,4,4)[:,:3,3].mean(0)
    q=read_pcd(map_path)
    q=q[np.linalg.norm(q-origin,axis=1)<9]
    table=[]
    for ix in sorted({best,int(np.argmax(slots[:,2]))}):
        pose=slots[ix,4:].reshape(4,4)
        positive=[p for p in rows(event/"correspondences.csv") if int(p["index"])==ix and p["inlier"]=="1"]
        if not positive:
            continue
        local=np.array([[float(p[a]) for a in ("px","py","pz")] for p in positive])
        best_p=next(w for w in winners if int(w["index"])==ix)
        fitted=np.fromstring(best_p["pose"],sep=";").reshape(4,4)
        local=transform(local,np.linalg.inv(fitted))
        d,j=cKDTree(obs["end"]).query(local)
        j=j[d<=.04]
        o=transform(obs["origin"][j],pose)
        unit=obs["direction"][j]@pose[:3,:3].T
        real=obs["raw_range_m"][j]
        p0=PointMap(q).cast(o,unit,real)
        p1=PointMap(subsample(q,.085)).cast(o,unit,real)
        both=p0.stable & p1.stable
        consistent=np.zeros(len(j),bool)
        consistent[both]=abs(p1.depth[both]-p0.depth[both])<=.03
        gap=abs(p0.depth[consistent]-real[consistent])
        table.append(dict(slot=ix,positive_pairs=len(positive),actual_beam_joins=len(j),
                          fine_grid_supported=int(p0.stable.sum()),coarse_grid_supported=int(p1.stable.sum()),
                          both_supported=int(both.sum()),consistent_depth=int(consistent.sum()),
                          median_agreed_return_error_m=float(np.median(gap)) if len(gap) else "",
                          confirmed_conflict=0,status="COVERAGE_UNKNOWN_NONBLOCKING"))
    write(out,table)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for n in ("event","raw","map","out"):
        p.add_argument(n,type=Path)
    a=p.parse_args()
    run(a.event,a.raw,a.map,a.out)
