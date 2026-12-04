"""Replay frozen R4 geometry on T4 conditional modes with shared source returns."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from guided import map_difference,pool_select
from surface import Bank,blocks,read_pcd

p=argparse.ArgumentParser(description=__doc__)
for name in ("scan","tile","bank","output"):p.add_argument(name,type=Path)
a=p.parse_args()
source=read_pcd(a.scan)
range_m=np.linalg.norm(source,axis=1)
valid=np.flatnonzero(np.isfinite(source).all(1)&(range_m>=.42)&(range_m<=8))
_,unique=np.unique(np.floor(source[valid]/.035),axis=0,return_index=True)
source=source[valid[np.sort(unique)]]
with a.bank.open() as file:rows=list(csv.DictReader(file))
center=next(r for r in rows if float(r["u_m"])==0.)
def vector(row):return np.array([float(row[k]) for k in ("x","y","z","rx","ry","rz")])
def matrix(x):
    T=np.eye(4);T[:3,3]=x[:3];T[:3,:3]=Rotation.from_euler("XYZ",x[3:]).as_matrix();return T
out=[]
for alt in rows:
    u=float(alt["u_m"])
    if alt["is_mode"]!="1" or not u:continue
    x=vector(center);y=vector(alt);poses=np.array([matrix(x),matrix(y)])
    # The profile introduces a transverse correction. Recover the frozen axis from its input chart.
    ctx=np.loadtxt(a.bank.parent.parent/"probes"/f'{center["frame"]}.txt').reshape(-1)
    axis=ctx[6:]/np.linalg.norm(ctx[6:])
    right=np.r_[poses[0,:3,:3].T@axis,[0.,0.,0.]]
    bank=Bank([a.tile])
    geom,detail,_,physical,_,priority,_,_=map_difference(bank,poses,right,source,poses[0],np.arange(2),np.array([0.,1.]))
    common=geom[0]["hit"]&geom[1]["hit"]
    structure=detail.any(axis=0)
    modes_to_score={}
    for seed in (45101,45102,45103):
        try:
            result=pool_select(source,common&structure,priority,physical,seed)
        except ValueError:
            continue
        if seed==45101:modes_to_score.update(result)
        if "D2" in result:modes_to_score[f"D2_{seed}"]=result["D2"]
    modes_to_score["FULL_COMMON"]=np.flatnonzero(common)
    lab=blocks(source,.24)
    for method,ids in modes_to_score.items():
        active=np.unique(lab[ids])
        if len(active)==0:continue
        means=[]
        for g in geom:
            clipped=np.minimum(.01,np.square(g["e"][ids]))
            averages=[np.mean(clipped[lab[ids]==k]) for k in active]
            means.append(float(np.mean(averages)))
        relative=(means[0]-means[1])/max(means[0],1e-12)
        out.append(dict(frame=center["frame"],u_m=u,method=method,common_source=len(ids),blocks=len(active),
                        base_clipped_cost=means[0],alt_clipped_cost=means[1],relative_loss_improvement=relative,
                        support="FROZEN_R4_DIFFERENCE_ON_COMMON_T4_RETURN_POOL",actual_truth_label="UNVERIFIED"))
if out:
    with a.output.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(out[0]),lineterminator="\n");w.writeheader();w.writerows(out)
