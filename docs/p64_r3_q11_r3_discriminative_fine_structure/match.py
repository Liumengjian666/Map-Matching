"""Mode ranking from independently verified local surface details."""
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.optimize import minimize_scalar, least_squares
from scipy.spatial import cKDTree

from model import extracted, Map, read_pcd, pcd, write, subsample, delta, chart, transform, blocks, quota_random, voxel, rows

ARMS=("D0","D1","D2","D3","D4","D5","D6","R0","R1","R2","R3","J0","J1","J2","J3","J4")
TAU=.095


def propose(src, bank, t, a):
    p=src["p"][a]
    dist,j=bank.fine_tree.query(transform(p,t),k=min(10,len(bank.fine)),distance_upper_bound=.23)
    if dist.ndim==1:
        dist,j=dist[:,None],j[:,None]
    valid=np.isfinite(dist)
    q=bank.fine[np.where(valid,j,0)]
    f=np.einsum("ij,ikj->ik",src["hist"][a],bank.hist[q])
    n=(src["n"][a]@t[:3,:3].T)
    align=np.einsum("ij,ikj->ik",n,bank.n[q])
    src_sig=src["sig"][a,None]
    h=src_sig[:,:,0]-np.sign(align)*bank.sig[q,0]
    bend=src_sig[:,:,1]-bank.sig[q,1]
    geom=(abs(h)<.054)&(abs(bend)<.34)
    good=valid&(f>=.68)&(abs(align)>=.68)&geom
    quality=f*abs(align)*np.exp(-.5*((h/.035)**2+(bend/.30)**2+(dist/.20)**2))
    col=np.argmax(np.where(good,quality,-1.),axis=1)
    b=np.flatnonzero(good.any(1))
    d=q[b,col[b]]
    w=quality[b,col[b]]
    order=np.argsort(-w,kind="stable")
    _, uniq=np.unique(d[order],return_index=True)
    ids=order[np.sort(uniq)]
    return a[b[ids]],d[ids],w[ids]


def trial(src,bank,initial,pred,weak,pairs,subset,kind,anchor_relative=True,solve=True):
    take=np.isin(pairs[0],subset)
    a,b,w=(v[take] for v in pairs)
    p,q,n=src["p"][a],bank.p[b],bank.n[b]
    x0=chart(pred,initial,5)
    def pose(u):
        return pred@delta(x0+weak*u,5.) if anchor_relative else initial@delta(weak*u,5.)
    def vector(u):
        return transform(p,pose(u))-q
    def residual(u):
        e=vector(u)
        return (e*n).sum(1) if kind=="plane" else np.linalg.norm(e,axis=1)
    def cost(u):
        return float(w@np.minimum(residual(u)**2,TAU**2))
    shift=0.
    if len(a)>=4 and solve:
        # Refine a bounded continuous SE(3) chart. Seed a local search from
        # the best of nine actual objective evaluations for truncated loss.
        u=np.linspace(-.055,.055,9)
        i=np.argmin([cost(v) for v in u])
        lo,hi=u[max(0,i-1)],u[min(8,i+1)]
        r=minimize_scalar(cost,method="bounded",bounds=(lo,hi),options={"xatol":.001})
        shift=min((0.,float(u[i]),float(r.x)),key=cost)
    out=pose(shift)
    err=np.linalg.norm(vector(shift),axis=1)
    residual_=abs(residual(shift))
    # Retain geometric proximity even for a point-plane residual.
    ok=(err<=.12)&(residual_<=TAU)
    quality=w*np.maximum(0.,1-(residual_/TAU)**2)*np.maximum(0.,1-(err/.12)**2)
    return out, a,b,ok,err,quality,shift


def selections(src,bank,slots,mode,pred,weak,props,ids):
    if len(ids)<6:
        return {"D0":ids,"D1":ids,"D2":ids,"D3":ids,"D6":ids,"R2":ids},False
    labels=blocks(src["p"][ids],.75)
    p=src["p"]
    n=len(ids)//2
    count=len(p)
    plane=np.zeros(count)
    point=np.zeros(count)
    ws=np.zeros(count)
    group_ids=np.unique(mode)
    sig=[]
    for m in group_ids:
        ix=int(np.argmax(np.where(mode==m,slots[:,2],-np.inf)))
        t=slots[ix,4:].reshape(4,4)
        x=chart(pred,t,5.)
        a,b,w=props[ix]
        derivative=(transform(p[a],pred@delta(x+weak*.001,5.))-
                    transform(p[a],pred@delta(x-weak*.001,5.)))/.002
        plane[a]+=w*np.einsum("ij,ij->i",derivative,bank.n[b])**2
        point[a]+=w*np.sum(derivative**2,axis=1)
        ws[a]+=1
        v=np.full(count,np.nan)
        v[a]=abs(bank.sig[b,0])+(.08*(1-bank.sig[b,1]))
        sig.append(v)
    plane/=np.maximum(ws,1)
    point/=np.maximum(ws,1)
    by_weak=np.argsort(-plane[ids],kind="stable")[:n]
    out={"D0":ids,"D1":ids[voxel(p[ids],n)],"D2":ids[quota_random(labels,by_weak,np.random.default_rng(35101))],
         "D3":ids[by_weak],"R2":ids[np.argsort(-point[ids],kind="stable")[:n]]}
    from core import stratified
    out["D6"]=ids[stratified(blocks(p[ids],.32),plane[ids],n)]
    sig=np.stack(sig)
    finite=np.isfinite(sig)
    spread=np.max(np.where(finite,sig,-np.inf),axis=0)-np.min(np.where(finite,sig,np.inf),axis=0)
    comparable=(finite.sum(0)>=2)&(spread>=.015)
    if comparable[ids].sum()>=6:
        # True two-sided signed-detail support only; missing matches supply no evidence.
        score=np.where(comparable,spread,0)
        joint=score*np.sqrt(plane)
        out["D4"]=ids[np.argsort(-score[ids],kind="stable")[:n]]
        out["D5"]=ids[np.argsort(-joint[ids],kind="stable")[:n]]
    return out,bool("D4" in out)


def coupled(src,bank,pred,t,weak,a,b,style):
    x=chart(pred,t,5.)
    _,_,V=np.linalg.svd(weak[None])
    S=V[1:].T
    p=src["p"]
    start=transform(p,t)
    dist,j=bank.tree.query(start)
    mask=(dist<.16)
    if style!="J2":
        mask &= ~np.isin(np.arange(len(p)),a)
    full=np.flatnonzero(mask)[::max(1,int(mask.sum())//1600)]
    if len(full)<12 or len(a)<4:
        return t
    nfull=bank.n[j[full]]
    qfull=bank.p[j[full]]
    def residual(y):
        T=pred@delta(x+S@y[:5]+weak*y[5],5.)
        strong_pose=pred@delta(x+S@y[:5],5.) if style=="J3" else T
        d=(transform(p[full],strong_pose)-qfull)*nfull
        if style=="J2":
            return d.sum(1)
        weak_pose=pred@delta(x+weak*y[5],5.) if style=="J3" else T
        f=(transform(p[a],weak_pose)-bank.p[b])*bank.n[b]
        if style=="J3":
            return np.r_[d.sum(1)/np.sqrt(len(full)), f.sum(1)/np.sqrt(len(a))]
        return np.r_[d.sum(1)/np.sqrt(len(full)), f.sum(1)*.7/np.sqrt(len(a))]
    d=.025 if style!="J4" else .015
    opt=least_squares(residual,np.zeros(6),bounds=(-d,d),loss="soft_l1",f_scale=.025,max_nfev=12)
    return pred@delta(x+S@opt.x[:5]+weak*opt.x[5],5.)


def run(event,source,bank,arm="D0",audit=False,write_winner=True):
    start=perf_counter()
    slots=np.loadtxt(event/"slots.tsv",ndmin=2)
    poses=slots[:,4:].reshape(-1,4,4)
    file=event/"pred.tsv"
    pred=np.loadtxt(file).reshape(4,4) if file.is_file() else poses[np.argmin(abs(slots[:,1]))]
    if np.max(np.linalg.norm(poses[:,:3,3]-bank.view,axis=1))>1.6:
        write(event/"summary.csv",[dict(status="OUTSIDE_CACHED_VIEW",source_s=0.,match_s=0.,wall_s=perf_counter()-start)])
        return
    weak=np.loadtxt(event/"axis.tsv")
    raw=read_pcd(source)
    rad=np.linalg.norm(raw,axis=1)
    p=subsample(raw[(rad>.45)&(rad<7.)],.07)
    if len(p)<20 or len(bank.fine)<12:
        return
    src,tfeat=extracted(p,np.zeros(3))
    t0=perf_counter()
    ids=np.flatnonzero(src["accepted"])
    if len(ids)<4:
        write(event/"summary.csv",[dict(status="NO_PHYSICAL_SUPPORT",source_s=tfeat,match_s=0.,wall_s=perf_counter()-start)])
        return
    mode=slots[:,0].astype(int)
    props=[propose(src,bank,t,ids) for t in poses]
    masks,supported=selections(src,bank,slots,mode,pred,weak,props,ids)
    tselect=perf_counter()
    labels=blocks(p,.32)
    denom=len(np.unique(labels[ids]))
    ranks=[]
    receipts=[]
    for requested in (ARMS if audit else (arm,)):
        kind="point" if requested in ("R0","R2","J1") else "plane"
        maskname={"R0":"D3","R1":"D3","R3":"D0","J0":"D3","J1":"D3","J2":"D3","J3":"D3","J4":"D3"}.get(requested,requested)
        if maskname not in masks:
            ranks.append(dict(arm=requested,status="NO_TWO_SIDED_DETAIL"))
            continue
        mask=masks[maskname]
        alternatives=[]
        for i,t in enumerate(poses):
            pick,a,b,g,err,quality,shift=trial(src,bank,t,pred,weak,props[i],mask,kind,
                                                     anchor_relative=requested!="J1",solve=requested!="J0")
            mass=np.zeros(labels.max()+1)
            np.maximum.at(mass,labels[a[g]],quality[g])
            score=mass.sum()/max(1,denom)
            alternatives.append((i,score,pick,a,b,g,err,shift))
        alternatives.sort(key=lambda x:(-x[1],x[0]))
        ix,sc,pick,a,b,g,err,shift=alternatives[0]
        other=next((v for v in alternatives if mode[v[0]]!=mode[ix]),None)
        block=len(np.unique(labels[a[g]]))
        ok=block>=4 and (other is None or sc>1.10*other[1])
        if requested in ("J2","J3","J4") and len(a[g])>=4:
            pick=coupled(src,bank,pred,pick,weak,a[g],b[g],requested)
        for r,(i,score,T,aa,bb,gg,ee,uu) in enumerate(alternatives,1):
            ranks.append(dict(arm=requested,index=i,rank=r,mode=mode[i],score=score,blocks=len(np.unique(labels[aa[gg]])),
                 pairs=len(aa),inliers=int(gg.sum()),points=len(mask),shift=uu,selected=r==1 and ok,
                 status="MATCHED" if ok else "AMBIGUOUS",
                 pose=";".join(map(str,(pick if r==1 else T).ravel())),initial=";".join(map(str,poses[i].ravel())),
                 residual=kind,elapsed_s=perf_counter()-tselect))
        if requested==arm:
            terminal=transform(p[a[g]],pick)
            if len(terminal):
                for v,q_,aa,bb in zip(terminal,bank.p[b[g]],a[g],b[g]):
                    receipts.append(dict(source_id=int(aa),map_id=int(bb),px=v[0],py=v[1],pz=v[2],
                                         qx=q_[0],qy=q_[1],qz=q_[2],signed_offset_scan=src["sig"][aa,0],
                                         signed_offset_map=bank.sig[bb,0],map_roughness=bank.sig[bb,2]))
                pcd(event/"matches_scan.pcd",terminal)
                pcd(event/"matches_map.pcd",bank.p[b[g]])
            pcd(event/"retained.pcd",transform(p[mask],pick))
            removed=np.setdiff1d(ids,mask)
            if len(removed):
                pcd(event/"removed.pcd",transform(p[removed],pick))
            if ok and write_winner:
                (event/"winner.tsv").write_text(f"{ix} "+" ".join(map(str,pick.ravel()))+"\n")
    write(event/"ranking.csv",ranks)
    if receipts:
        write(event/"matches.csv",receipts)
    write(event/"summary.csv",[dict(status="RUN",source_points=len(p),source_proposals=int(src["proposals"].sum()),
          physical_signatures=len(ids),map_signatures=len(bank.fine),source_s=tfeat,match_s=tselect-t0,
          selection_refine_s=perf_counter()-tselect,wall_s=perf_counter()-start,cached_view_distance_m=np.max(
              np.linalg.norm(poses[:,:3,3]-bank.view,axis=1)),two_sided_difference=supported)])
