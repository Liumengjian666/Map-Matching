"""Bounded disjoint-observation joint refinement on identifiable ray controls."""
import argparse
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from inherited import CONFIG, delta, transform, vector, rows, write
from synthetic_rays import scene, render, emissions


def refit(case,seed,start):
    prior,actual,missing=scene(case)
    rng,o,d,_=emissions(case,seed)
    gt, seen, _ = render(actual,o,d)
    o,d,depth=o[seen], d[seen], gt[seen]
    z=depth+rng.normal(0,.012 if case=="C7" else .003,len(depth))
    src=o+z[:,None]*d
    start=start.copy()
    start[:3,3]+=[.018,.012,-.009]
    start[:3,:3]=Rotation.from_rotvec([.004,-.002,.001]).as_matrix()
    org=transform(o,start)
    beams=d@start[:3,:3].T
    stack=np.stack([r.intersection(org,beams) for r in prior])
    j=np.argmin(stack,axis=0)
    lengths=np.min(stack,axis=0)
    common=np.isfinite(lengths)&(abs(z-lengths)<.04)
    # Each correspondence is from the first predicted surface at the
    # selected candidate. Two residual groups partition the original beams.
    ids=np.flatnonzero(common)
    n=np.eye(3)[[r.axis for r in prior]][j[ids]]
    target=org[ids]+beams[ids]*lengths[ids,None]
    fine=np.array([r.feature for r in prior])[j[ids]]
    fine_ids=np.flatnonzero(fine)
    # R4 strong rows have zero longitudinal derivative, even if their regions
    # are over-represented by a large surface. Fine beams are separate IDs.
    must_be_disjoint=np.intersect1d(ids[fine],ids[~fine])
    assert not len(must_be_disjoint)
    if not len(fine_ids):
        return [dict(case=case,seed=seed,arm="R4",status="NOT_RUN_NO_FINE")]
    tolerance=.022
    subset=src[ids]

    def residual(T, joint=False):
        # Analytic range to the fixed certified plane, with finite nearby
        # corresponding support inherited from the initial selected mode.
        pp=transform(subset,T)
        e=np.einsum("ij,ij->i",pp-target,n)
        if joint:
            ray_dir=d[ids[fine]]@T[:3,:3].T
            inc=np.einsum("ij,ij->i",ray_dir,n[fine])
            denom=np.maximum(.25,abs(inc))
            e[fine]/=denom
        return e

    outputs=[]
    all_basis=np.eye(6)
    for name,basis,joint in (("R0",None,False),("R2",all_basis[:,:1],False),("R3",all_basis,False),
                              ("R4",all_basis,True)):
        if basis is None:
            t=start
            iterations=0
        else:
            def objective(x):
                return residual(start@delta(basis@x,5.),joint)
            lower=np.full(basis.shape[1],-.024)
            upper=np.full(basis.shape[1],.024)
            opt=least_squares(objective,np.zeros(basis.shape[1]),bounds=(lower,upper),loss="huber",
                              f_scale=tolerance,max_nfev=30)
            t=start@delta(basis@opt.x,5.)
            iterations=opt.nfev
        before=start[:3,3]
        terminal=t[:3,3]
        outputs.append(dict(case=case,seed=seed,arm=name,status="ANALYTIC_RAY_CONTROL",
                            weak_m=abs(terminal[0]),strong_m=np.linalg.norm(terminal[1:]),
                            rotation_deg=Rotation.from_matrix(t[:3,:3]).magnitude()*180/np.pi,
                            winner_grid_m=start[0,3]-.018,mode_preserved=abs(before[0]-terminal[0])<.025,
                            fine_correspondences=int(fine.sum()),strong_correspondences=int((~fine).sum()),
                            evaluations=iterations,initial_rms_m=np.sqrt(np.mean(residual(start,joint)**2)),
                            final_rms_m=np.sqrt(np.mean(residual(t,joint)**2)),pose=vector(t)))
    return outputs


def main(controls,out):
    result=[]
    for row in rows(controls/"NEGATIVE_CONTROL_RESULTS.csv"):
        if row["arm"]!="V5" or row["outcome"]!="SELECTED":
            continue
        seed=int(row["seed"])
        t=np.eye(4)
        t[0,3]=float(row["selected"])
        result.extend(refit(row["case"],seed,t))
    write(out,result)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("holdout",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    main(a.holdout,a.out)
