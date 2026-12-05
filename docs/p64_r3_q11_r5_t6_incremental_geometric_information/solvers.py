"""The same clipped weak-axis solver is used for all map and residual controls."""
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import minimize

from beam_surface import Pose, VALID

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/"p64_r3_q11_r5_t3_strong_fine_coupling"))
from fine_offline import exact_line

CLIP=.10


def offset(pose,axis,delta):
    return Pose(pose.R,pose.t+axis*delta)


def terms(observation,beam,pose,axis,model):
    n=observation["n"]
    r=observation["error"]
    a=n@axis
    slope=np.einsum("ni,ni->n",n,beam@pose.R.T)
    if model=="POINT_PLANE":
        return r*slope,a
    return r,a/slope


def weights(points):
    ids=np.floor(points/.24).astype(np.int32)
    _,labels,count=np.unique(ids,axis=0,return_inverse=True,return_counts=True)
    w=1/count[labels]
    return w/w.sum()


def cost(values,w):
    return float(w@np.minimum(values**2,CLIP**2))


def solve(surface,beams,origins,ranges,points,pose,axis,ids,query,model,reassociate):
    w=weights(points[ids])
    a,b=terms(query,beams[ids],pose,axis,model)
    first=exact_line(a,b,w,.12)
    h=float(w@((abs(a)<CLIP)*b*b))
    final=first
    if reassociate:
        turn=offset(pose,axis,first)
        current=surface.query(beams,origins,ranges,turn,ids)
        good=current["status"]==VALID
        if good.sum()>=30 and w[good].sum()>=.65:
            p,q=terms({k:v[good] for k,v in current.items()},beams[ids[good]],turn,axis,model)
            # Symmetric interval optimization is translated to the asymmetric remaining interval.
            lo,hi=-.12-first,.12-first
            midpoint=(lo+hi)/2
            final=first+midpoint+exact_line(p+midpoint*q,q,w[good],.12)
    replay=offset(pose,axis,final)
    follow=surface.query(beams,origins,ranges,replay,ids)
    keep=follow["status"]==VALID
    if keep.any():
        rez,_=terms({k:v[keep] for k,v in follow.items()},beams[ids[keep]],replay,axis,model)
        after=cost(rez,w[keep]/w[keep].sum())
        before=cost(a[keep],w[keep]/w[keep].sum())
    else:
        after=before=np.nan
    return final,h,keep.mean(),before,after,[(u,cost(a+u*b,w)) for u in np.linspace(-.12,.12,17)]


def strong_controls(surface,beam,origin,range_,points,anchor,axis,conditional,ids,perturb):
    lateral=np.cross([0.,0.,1.],axis)
    lateral=lateral/np.linalg.norm(lateral)
    rad=np.deg2rad(.20)
    pose=Pose(Rotation.from_rotvec(np.array([0.,0.,rad])).as_matrix()@anchor.R,
              anchor.t+perturb*axis+.02*lateral)
    current=surface.query(beam,origin,range_,pose,ids)
    mask=current["status"]==VALID
    ids=ids[mask]
    if len(ids)<30:return []
    fit={k:v[mask] for k,v in current.items()}
    w=weights(points[ids])
    r,b=terms(fit,beam[ids],pose,axis,"POINT_PLANE")
    n=fit["n"]
    # Small chart around the injected physical pose only.
    world=points[ids]@pose.R.T
    J=np.c_[b,n@lateral,np.einsum("ni,ni->n",n,np.cross([0.,0.,1.],world))*5**-1]
    line=exact_line(r,b,w,.12)
    reg=minimize(lambda u:cost(r+J@u,w)+.005*np.dot(u[1:],u[1:]),np.zeros(3),
                 bounds=[(-.12,.12),(-.02,.02),(-5*rad,5*rad)],method="L-BFGS-B")
    trial=[]
    for u,coarse in conditional:
        if abs(u-perturb)>.12+1e-9:continue
        q=surface.query(beam,origin,range_,coarse,ids)
        trial.append((u,coarse,q))
    common=np.logical_and.reduce([row[2]["status"]==VALID for row in trial]) if trial else np.zeros(len(ids),bool)
    scores=[]
    if common.sum()>=30:
        for u,coarse,q in trial:
            rr,_=terms({k:v[common] for k,v in q.items()},beam[ids[common]],coarse,axis,"POINT_PLANE")
            scores.append((cost(rr,w[common]/w[common].sum()),u,coarse))
    rows=[("FIXED",perturb+line,.02,rad,len(ids)),
          ("REGULARIZED",perturb+reg.x[0],.02+reg.x[1],rad+reg.x[2]/5,len(ids))]
    if scores:
        _,u,coarse=min(scores,key=lambda x:x[0])
        df=coarse.t-anchor.t;pitch=(Rotation.from_matrix(coarse.R@anchor.R.T)).as_rotvec()
        rows.append(("CONDITIONAL",u,np.linalg.norm(df-axis*(axis@df)),np.linalg.norm(pitch),int(common.sum())))
    return rows
