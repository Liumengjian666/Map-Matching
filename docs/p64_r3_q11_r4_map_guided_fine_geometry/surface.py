"""Finite locally supported map surfaces queried by immutable measured scan IDs."""
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"p64_r3_q11_r3_discriminative_fine_structure"))
from model import read_pcd, pcd, subsample, rows, write, transform, blocks
from core import delta, chart, quota_random, voxel


def neighborhood(p, anchors, radius, k=90, inner=0.):
    tree=cKDTree(p)
    d,i=tree.query(anchors,k=min(k,len(p)),distance_upper_bound=radius)
    found=np.isfinite(d)&(d>=inner)
    x=p[np.where(found,i,0)]
    count=found.sum(1)
    den=np.maximum(count,1)
    center=np.einsum("ijk,ij->ik",x,found)/den[:,None]
    a=(x-center[:,None])*found[:,:,None]
    eig,U=np.linalg.eigh(a.transpose(0,2,1)@a/den[:,None,None])
    return center,U[:,:,0],np.maximum(eig,0)**.5,count


def surfaces(p,view):
    # Use a metric support grid to prevent a dense scanner patch from
    # exhausting the outer-ring neighbor budget. All centers are actual returns.
    a=subsample(p,.035)
    support=subsample(p,.028)
    outputs=[[],[],[],[],[],[]]
    for i in range(0,len(a),3000):
        q=a[i:i+3000]
        center,n,w,c=neighborhood(support,q,.115,k=32)
        b,m,outer,oc=neighborhood(support,q,.31,k=110,inner=.11)
        n*=np.where(((view-q)*n).sum(1)<0,-1,1)[:,None]
        m*=np.where(((view-q)*m).sum(1)<0,-1,1)[:,None]
        h=np.einsum("ij,ij->i",q-b,m)
        cosine=abs((m*n).sum(1))
        good=(c>=6)&(w[:,0]<=.020)&(w[:,1]>=.014)
        detail=good&(oc>=12)&(outer[:,0]<=.026)&(outer[:,1]>=.040)&((abs(h)>=.021)|(cosine<=.86))
        for aux,val in zip(outputs,(n,m,h,w[:,0],good,detail)):
            aux.append(val)
    i=cKDTree(a).query(p)[1]
    n,m,h,noise,stable,detail=(np.concatenate(v)[i] for v in outputs)
    live=np.linalg.norm(p-a[i],axis=1)<=.056
    return dict(p=p,normal=n,base=m,offset=h+np.einsum("ij,ij->i",p-a[i],m),roughness=noise,stable=stable&live,detail=detail&live,
                view=np.asarray(view))


def cache_file(points,view,out):
    t=perf_counter()
    attrs=surfaces(points,view)
    np.savez(out,**attrs)
    d=attrs["detail"]
    write(out.with_suffix(".csv"),[dict(file=out.name,points=len(points),stable=int(attrs["stable"].sum()),
        proposals=int(d.sum()),blocks=len(np.unique(blocks(points[d],.22))) if d.any() else 0,
        preprocess_s=perf_counter()-t,bytes=out.stat().st_size)])


class Bank:
    def __init__(self,tiles):
        t=perf_counter()
        self.tiles=[]
        for fn in tiles:
            with np.load(fn) as f:
                part={k:f[k] for k in f.files}
            part["tree"]=cKDTree(part["p"])
            part["lo"]=part["p"].min(0)
            part["hi"]=part["p"].max(0)
            part["file"]=fn.name
            self.tiles.append(part)
        self.load_s=perf_counter()-t

    def visible(self,cloud,pose,bounded=True):
        p=transform(cloud,pose)
        count=len(p)
        hit=np.zeros(count,bool)
        detail=np.zeros(count,bool)
        dist=np.full(count,np.inf)
        q=np.zeros_like(p)
        nv=np.zeros_like(p)
        bv=np.zeros_like(p)
        hm=np.zeros(count)
        rough=np.full(count,np.inf)
        tile_ids=np.full(count,-1)
        indices=np.full(count,-1)
        for tile_num,tile in enumerate(self.tiles):
            near=np.flatnonzero(((p>=tile["lo"]-.18)&(p<=tile["hi"]+.18)).all(1))
            if not len(near):
                continue
            limit=np.nextafter(.17,np.inf) if bounded else np.inf
            s,j=tile["tree"].query(p[near],k=1,distance_upper_bound=limit)
            found=np.isfinite(s)
            j=np.where(found,j,0)
            good=found&(s<=.17)&(s<dist[near])&tile["stable"][j]
            ix=near[good]
            jj=j[good]
            q[ix]=tile["p"][jj]
            nv[ix]=tile["normal"][jj]
            bv[ix]=tile["base"][jj]
            hm[ix]=tile["offset"][jj]
            rough[ix]=tile["roughness"][jj]
            dist[ix]=s[good]
            hit[ix]=True
            detail[ix]=tile["detail"][jj]
            tile_ids[ix]=tile_num
            indices[ix]=jj
        e=np.einsum("ij,ij->i",p-q,nv)
        # Reject grazing/behind-surface observations and distant tangent projections.
        incidence=np.abs(np.einsum("ij,ij->i",p-pose[:3,3],nv))/np.maximum(np.linalg.norm(cloud,axis=1),1e-6)
        tangent=np.sqrt(np.maximum(0.,dist**2-e**2))
        hit &= (incidence>.18)&(tangent<=.10)&(abs(e)<=.14)
        detail &= hit
        return dict(hit=hit,detail=detail,p=p,q=q,n=nv,base=bv,hm=hm,rough=rough,
                    e=e,s=dist,tiles=tile_ids,targets=indices,coverage=bool(np.isfinite(dist).any()))
