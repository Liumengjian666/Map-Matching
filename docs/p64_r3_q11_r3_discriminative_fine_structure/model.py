"""Cached local surfaces and signed structure signatures."""
import os
import sys
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
sys.path[:0]=[str(ROOT/"p64_r3_q11_r2_fine_geometric_evidence_and_hypothesis_coupling")]
from fine import features,subsample,read_pcd,pcd,write,rows
from core import delta, chart, transform, blocks, quota_random, voxel


def detail(p, normals, proposals, tree):
    """Fit an annular background sheet over existing samples."""
    support=subsample(p,.035)
    annulus=cKDTree(support) if len(support)<len(p) else tree
    ids=np.flatnonzero(proposals)
    signature=np.zeros((len(p),4))
    qualified=np.zeros(len(p),bool)
    for start in range(0,len(ids),1600):
        ix=ids[start:start+1600]
        ds,nn=annulus.query(p[ix],k=min(112,len(support)),distance_upper_bound=.31)
        valid=(ds>=.11)&np.isfinite(ds)
        q=support[np.where(valid,nn,0)]
        m=valid.sum(1)
        mean=np.einsum("nki,nk->ni",q,valid)/np.maximum(1,m[:,None])
        z=(q-mean[:,None])*valid[:,:,None]
        w,e=np.linalg.eigh((z.transpose(0,2,1)@z)/np.maximum(1,m[:,None,None]))
        b=e[:,:,0]
        b*=np.where((b*normals[ix]).sum(1)<0,-1,1)[:,None]
        h=((p[ix]-mean)*b).sum(1)
        nu=abs((normals[ix]*b).sum(1))
        rough=np.sqrt(np.maximum(0,w[:,0]))
        scale=np.maximum(0,w[:,1])**.5
        ok=(m>=12)&(rough<=.022)&(scale>=.027)&((abs(h)>=.022)|(nu<=.86))
        qualified[ix]=ok
        signature[ix]=np.c_[h,nu,rough,scale]
    return signature,qualified


def extracted(p,viewpoint):
    t=perf_counter()
    hist,n,fields=features(p,viewpoint)
    tree=cKDTree(p)
    sig,accepted=detail(p,n,fields["fine"],tree)
    return dict(p=p,hist=hist,n=n,sig=sig,accepted=accepted,
                proposals=fields["fine"],view=np.asarray(viewpoint)),perf_counter()-t


def cache(map_path,out,view,radius,leaf):
    a=perf_counter()
    raw=read_pcd(map_path)
    p=subsample(raw[np.linalg.norm(raw-view,axis=1)<radius],leaf)
    attrs,t=extracted(p,view)
    prep=perf_counter()-a
    np.savez(out,**attrs)
    import hashlib
    # Record a digest of the original input separately from the cached block.
    write(out.with_suffix(".csv"),[dict(cache=out.name,raw_file=str(map_path),points=len(p),fine=int(attrs["accepted"].sum()),
               roi_radius_m=radius,leaf_m=leaf,describe_s=t,prep_s=prep,bytes=out.stat().st_size)])


class Map:
    def __init__(self,path):
        t=perf_counter()
        with np.load(path) as f:
            for k in f.files:
                setattr(self,k,f[k])
        self.tree=cKDTree(self.p)
        self.fine=np.flatnonzero(self.accepted)
        self.fine_tree=cKDTree(self.p[self.fine])
        self.load_s=perf_counter()-t
