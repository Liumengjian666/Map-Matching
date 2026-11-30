"""Optional R2-class cached fallback, with the same selectable source pool."""
import numpy as np
from scipy.spatial import cKDTree
from model import features,read_pcd,subsample,blocks,quota_random,voxel,write,pcd,transform
from fine import match
from match import coupled


def broad(event,source,bank,arm):
    slots=np.loadtxt(event/"slots.tsv",ndmin=2)
    poses=slots[:,4:].reshape(-1,4,4)
    weak=np.loadtxt(event/"axis.tsv")
    pred=np.loadtxt(event/"pred.tsv").reshape(4,4)
    if np.max(np.linalg.norm(poses[:,:3,3]-bank.view,axis=1))>1.6:
        return
    p=read_pcd(source)
    rad=np.linalg.norm(p,axis=1)
    p=subsample(p[(rad>.45)&(rad<7.)],.07)
    if len(p)<20:
        return
    hist,n,f=features(p,np.zeros(3))
    src=np.flatnonzero(f["fine"])
    if len(src)<12:
        return
    labels=blocks(p,.32)
    priority=np.einsum("ij,ij->i",weak[:3]+np.cross(weak[3:]/5,p),n)**2
    order=np.argsort(-priority[src],kind="stable")[:len(src)//2]
    mask=src
    if arm=="D1":
        mask=src[voxel(p[src],len(order))]
    if arm=="D2":
        mask=src[quota_random(blocks(p[src],.75),order,np.random.default_rng(35101))]
    if arm in ("D3","J4"):
        mask=src[order]
    results=[]
    for i,t0 in enumerate(poses):
        (a,b,w,g,e),t,u=match(p,hist,n,mask,bank.p,bank.hist,bank.n,bank.tree,bank.proposals,t0,weak)
        mass=np.zeros(labels.max()+1)
        np.maximum.at(mass,labels[a[g]],w[g]*(1-e[g]/.105))
        results.append((float(mass.sum()),i,t,a[g],b[g],len(np.unique(labels[a[g]]))))
    results.sort(key=lambda x:(-x[0],x[1]))
    score,i,t,a,b,count=results[0]
    idx=int(slots[i,0])
    alt=next((x for x in results if int(slots[x[1],0])!=idx),None)
    if count>=4 and (alt is None or score>1.1*alt[0]):
        if arm=="J4":
            t=coupled(dict(p=p),bank,pred,t,weak,a,b,"J4")
        (event/"winner.tsv").write_text(f"{i} "+" ".join(map(str,t.ravel()))+"\n")
        write(event/"fallback_receipt.csv",[dict(arm=arm,index=i,mode=idx,score=score,blocks=count,
                                                points=len(mask),evidence="R2_BROAD_CACHE")])
        pcd(event/"retained.pcd",transform(p[mask],t))
        removed=np.setdiff1d(src,mask)
        if len(removed):
            pcd(event/"removed.pcd",transform(p[removed],t))
        pcd(event/"matches_scan.pcd",transform(p[a],t))
        pcd(event/"matches_map.pcd",bank.p[b])
