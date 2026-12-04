"""Local weak refinement, cross-mode evidence and relative coarse guards."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.linalg import null_space
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from fixture import records,write
from guided import map_difference,pool_select
from ndt_model import Grid,derivatives
from surface import Bank,blocks,read_pcd

MODES=("FIXED_STRONG","BOUNDED_JOINT","FULL_6D")
CLIP=.10


def matrix(x):
    t=np.eye(4)
    t[:3,:3]=Rotation.from_euler("XYZ",x[3:]).as_matrix()
    t[:3,3]=x[:3]
    return t


def terms(x,points,n,q):
    p,J,_=derivatives(x,points,1)
    return np.einsum("ni,ni->n",p-q,n),np.einsum("ni,nij->nj",n,J)


def exact_line(a,b,w,radius=.12):
    """Sweep the piecewise-quadratic clipped loss over a closed interval."""
    left=-radius;right=radius
    nz=np.abs(b)>1e-12
    root=(-CLIP-a[nz])/b[nz]
    tail=(CLIP-a[nz])/b[nz]
    enter=np.minimum(root,tail);leave=np.maximum(root,tail)
    mark=np.column_stack((enter,leave)).ravel()
    q=np.c_[w[nz]*b[nz]**2,2*w[nz]*a[nz]*b[nz],w[nz]*(a[nz]**2-CLIP**2)]
    shift=(q[:,None,:]*np.array([1.,-1.])[None,:,None]).reshape(-1,3)
    live=(abs(a+b*left)<CLIP)
    live[nz]=(enter<=left)&(leave>left)
    base=np.sum(w)*CLIP**2
    coeff=np.array([np.sum(w[live]*b[live]**2),np.sum(2*w[live]*a[live]*b[live]),
                    base+np.sum(w[live]*(a[live]**2-CLIP**2))])
    use=(mark>left)&(mark<right)
    order=np.argsort(mark[use],kind="stable")
    edges=np.r_[left,mark[use][order],right]
    cs=np.vstack((coeff,coeff+np.cumsum(shift[use][order],axis=0)))
    z=np.clip(np.divide(-cs[:,1],2*cs[:,0],out=edges[:-1].copy(),where=cs[:,0]>1e-12),edges[:-1],edges[1:])
    values=cs[:,0]*z*z+cs[:,1]*z+cs[:,2]
    options=np.r_[z[np.argmin(values)],left,right,0.]
    return min(options,key=lambda u:w@np.minimum(CLIP**2,(a+b*u)**2))


def fit(x,pts,n,q,weights,axis,S,mode):
    w=np.r_[axis,[0.,0.,0.]]
    a,J=terms(x,pts,n,q)
    if mode=="FIXED_STRONG":
        return x+w*exact_line(a,J@w,weights)
    M=np.column_stack((S,w))
    def loss(v):
        r,K=terms(x+M@v,pts,n,q)
        return weights@np.minimum(r*r,CLIP**2), (2*weights*r*(np.abs(r)<CLIP))@K@M
    if mode=="BOUNDED_JOINT":
        lim=np.r_[[.020/np.sqrt(2)]*2,[5*np.deg2rad(.2)/np.sqrt(3)]*3,.12]
    else:
        lim=np.r_[[.10]*5,.12]
    z=minimize(loss,np.zeros(6),jac=True,bounds=list(zip(-lim,lim)),method="L-BFGS-B",
               options=dict(maxiter=15,ftol=1e-11,gtol=1e-7))
    return x+M@z.x


def guard(grid,points,x,S,u,fine):
    def evaluate(s):
        f,g,_=grid.eval(x+u+S@s,points,1)
        return f.mean(),g.mean(0)@S
    optimum=minimize(evaluate,np.zeros(5),jac=True,method="L-BFGS-B",
                     bounds=[(-.12,.12)]*5,options=dict(maxiter=12))
    prof=x+u+S@optimum.x
    d=fine-prof
    change=grid.eval(fine,points,0)[0].mean()-optimum.fun
    ok=np.linalg.norm(d[:3])<=.020 and np.linalg.norm(d[3:])<=np.deg2rad(.2) and change<=.002
    return ok,change,optimum.success


def run(a):
    d=a.conditional/f"f{a.frame}"
    ctx=json.loads((d/"context.json").read_text())
    axis=np.array(ctx["axis"]);w=np.r_[axis,[0.,0.,0.]]
    D=np.diag([1.,1.,1.,.2,.2,.2])
    S=D@null_space(w[None,:])
    source=read_pcd(a.scan)
    r=np.linalg.norm(source,axis=1)
    ids=np.flatnonzero((r>.42)&(r<8))
    reduced=np.unique(np.floor(source[ids]/.035).astype(int),axis=0,return_index=True)[1]
    source_ids=ids[np.sort(reduced)]
    points=source[source_ids]
    bank=Bank([a.tile])
    grid=Grid.load(d/"export.cells",1.)
    strong_src=np.loadtxt(d/"export.xyz")
    profiles=records(d/"conditional.csv")
    cases={r["arm"]:np.array(json.loads(r["pose"])) for r in profiles if float(r["u_m"])==0. and r["arm"] in ("C0","C1","C5")}
    geom=[]; ref=[]; cross=[]; viz=[]
    for coarse,x in cases.items():
        for perturb in (-.10,.10):
            start=perf_counter()
            seed=x+perturb*w
            poses=np.array([matrix(seed-.10*w),matrix(seed),matrix(seed+.10*w)])
            right_axis=np.r_[poses[1,:3,:3].T@axis,[0.,0.,0.]]
            z,_,_,physical,_,_,_,_=map_difference(bank,poses,right_axis,points,poses[1],np.arange(3),np.array([0.,1.,0.]))
            current=z[1]
            priority=(current["n"]@axis)**2*(abs(current["e"])<CLIP)
            masks=pool_select(points,current["hit"],priority,physical,45101)
            # Preserve identical randomly drawn quotas from the R4 implementation.
            for q in (45102,45103):
                random=pool_select(points,current["hit"],priority,physical,q)
                if "D2" in random:masks[f"D2_{q}"]=random["D2"]
            legal=masks["D0"]
            labels=blocks(points,.24)
            mass=np.bincount(labels[legal])
            before_time=perf_counter()-start
            for method,ids in masks.items():
                if len(ids)<12:continue
                arm=method.replace("D","F",1)
                p,q,n=points[ids],current["q"][ids],current["n"][ids]
                weights=1/np.maximum(mass[labels[ids]],1);weights=weights/weights.sum()
                r,J=terms(seed,p,n,q)
                L=np.column_stack((S,w))
                K=(J@L)*np.sqrt(weights*(abs(r)<CLIP))[:,None]
                H=K.T@K
                cond=float(H[5,5]-H[5,:5]@np.linalg.pinv(H[:5,:5],hermitian=True)@H[:5,5])
                before=weights@np.minimum(r*r,CLIP*CLIP)
                tick=perf_counter()
                y=fit(seed,p,n,q,weights,axis,S,"FIXED_STRONG")
                rr,_=terms(y,p,n,q)
                aerr=[abs(w@(y-x)),float(w@(y-seed))]
                geom.append(dict(frame=a.frame,coarse=coarse,perturb_m=perturb,arm=arm,points=len(ids),
                   detail=int(current["detail"][ids].sum()),blocks=len(np.unique(labels[ids])),raw_Hww=H[5,5],conditional_Hww=cond,
                   weak_error_before_m=abs(perturb),weak_error_after_m=aerr[0],weak_correction_m=aerr[1],
                   score_before=before,score_after=weights@np.minimum(rr*rr,CLIP**2),
                   setup_s=before_time,refine_s=perf_counter()-tick,anchor="RELATIVE_COARSE_REFERENCE"))
                if method in ("D0","D5"):
                    for mode in MODES:
                        v=y if mode==MODES[0] else fit(seed,p,n,q,weights,axis,S,mode)
                        u=w@(v-x)
                        check=guard(grid,strong_src,x,S,u*w,v)
                        rr,_=terms(v,p,n,q)
                        shift=v-seed
                        ref.append(dict(frame=a.frame,coarse=coarse,arm=arm,perturb_m=perturb,mode=mode,
                            weak_error_after_m=abs(u),strong_delta_m=np.linalg.norm(shift[:3]-axis*(w@shift)),
                            rotation_change_deg=np.rad2deg(np.linalg.norm(shift[3:])),same_u_cost_delta=check[1],
                            condition_guard_pass=check[0],coarse_optimizer_success=check[2],
                            fine_cost_before=before,fine_cost_after=weights@np.minimum(rr**2,CLIP**2),pose=json.dumps(v.tolist())))
            if a.frame==1350 and coarse=="C1" and perturb>0:
                for j in legal[::max(1,len(legal)//700)]:
                    viz.append(dict(source_id=int(source_ids[j]),p=json.dumps(current["p"][j].tolist()),
                           q=json.dumps(current["q"][j].tolist()),detail=bool(current["detail"][j]),
                           weak_information=priority[j],candidate_difference=physical[j]))
    if ctx["weak_actual_mode"]:
        x=cases["C0"]
        poses=np.array([matrix(x),matrix(x+w*ctx["weak_alternate"])])
        right_axis=np.r_[poses[0,:3,:3].T@axis,[0.,0.,0.]]
        z,_,_,physical,_,_,_,_=map_difference(bank,poses,right_axis,points,poses[0],np.arange(2),np.array([1.,0.]))
        valid=z[0]["hit"]&z[1]["hit"]
        ids=pool_select(points,valid,(z[0]["n"]@axis)**2,physical,45101)
        for arm,idx in ids.items():
            for kind in ("COMPLETE_COMMON","FINE_COMMON"):
                i=idx if kind=="COMPLETE_COMMON" else idx[(z[0]["detail"]|z[1]["detail"])[idx]]
                if not len(i):continue
                lab=blocks(points[i],.24)
                mass=np.bincount(lab)
                ww=1/mass[lab];ww=ww/ww.sum()
                qa,qb=[float(ww@(1.-np.minimum(CLIP**2,zz["e"][i]**2)/CLIP**2)) for zz in z]
                cross.append(dict(frame=a.frame,arm=arm.replace("D","F",1),eligibility=kind,alternate_m=ctx["weak_alternate"],
                   common_points=len(i),common_blocks=len(mass[mass>0]),score_base=qa,score_alternate=qb,
                   preference=("BASE" if qa>1.1*qb else "ALTERNATE" if qb>1.1*qa else "TIE") if len(i)>=8 and np.sum(mass>0)>=4 else "ABSTAIN",
                   true_mode="UNAVAILABLE"))
    else:
        cross.append(dict(frame=a.frame,arm="NONE",eligibility="NO_SECOND_NATIVE_MODE",alternate_m="",common_points=0,common_blocks=0,
                          score_base="",score_alternate="",preference="NOT_RUN",true_mode="UNAVAILABLE"))
    a.output.mkdir(parents=True,exist_ok=True)
    for name,rows in (("fine",geom),("refinement",ref),("cross",cross),("fine_evidence",viz)):
        if rows:write(a.output/f"{name}_{a.frame}.csv",rows)
    print(a.frame,len(geom),len(ref),len(cross),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("conditional","scan","tile","output"):p.add_argument(name,type=Path)
    p.add_argument("frame",type=int)
    a=p.parse_args();run(a)
