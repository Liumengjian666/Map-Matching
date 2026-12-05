"""Matched support surface estimates and a measurement-independent ray proposal."""
from collections import namedtuple
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree

Labels=("OUTSIDE_MAP","NO_ENDPOINT_NEAR","FEW_SUPPORT_POINTS","MIXED_OR_ROUGH",
        "GRAZING","DEPTH_WINDOW","OUTSIDE_PATCH","NO_MEASURED_SUPPORT","VALID","AMBIGUOUS_SURFACE")
VALID=8
Pose=namedtuple("Pose","R t")


def unit_beams(points,origins):
    direction=points-origins
    length=np.linalg.norm(direction,axis=1)
    direction/=np.maximum(length[:,None],1e-9)
    return direction,length


def voxel_ids(points,leaf,ids=None):
    ids=np.arange(len(points)) if ids is None else ids
    if not leaf:return ids
    _,keep=np.unique(np.floor(points[ids]/leaf).astype(np.int32),axis=0,return_index=True)
    return ids[np.sort(keep)]


def results(count):
    return dict(status=np.zeros(count,np.uint8),depth=np.full(count,np.nan),error=np.full(count,np.nan),
                incidence=np.full(count,np.nan),rough=np.full(count,np.nan),count=np.zeros(count,np.uint16),
                key=np.full(count,-1,np.int32),point=np.full((count,3),np.nan),n=np.full((count,3),np.nan))


class Surface:
    def __init__(self,cloud,leaf, radius=.16, neighbors="ALL",legacy=False):
        self.p=np.ascontiguousarray(cloud,dtype=np.float64)
        self.tree=cKDTree(self.p)
        self.lo=self.p.min(0)-.16
        self.hi=self.p.max(0)+.16
        self.radius=max(.10,2.3*leaf) if legacy else radius
        self.cap=48 if legacy or neighbors=="CAP48" else 0
        self.spatial=neighbors=="SPACE035"
        self.support_distance=max(.028,.8*leaf) if legacy else .08
        self.valid=np.full(len(cloud),-1,dtype=np.int8)
        # Physical frames are cached by the actual map point ID.
        self.fits={}

    def fit(self,keys):
        missing=np.unique(keys[self.valid[keys]<0])
        for s in range(0,len(missing),320):
            ids=missing[s:s+320]
            if self.cap:
                _,nodes=self.tree.query(self.p[ids],k=self.cap,distance_upper_bound=self.radius)
                nearby=[x[x<len(self.p)] for x in nodes]
            else:
                nearby=self.tree.query_ball_point(self.p[ids],self.radius,return_sorted=True)
            for j,near in zip(ids,nearby):
                patch=self.p[near]
                if self.spatial:patch=patch[voxel_ids(patch,.035)]
                count=len(patch)
                if count<8:
                    self.valid[j]=2
                    continue
                q=patch.mean(0);rel=patch-q
                vals,basis=np.linalg.eigh(rel.T@rel/count)
                if vals[1]<.00015 or vals[0]>.12*vals[1] or vals[0]>.025**2:
                    self.valid[j]=3
                    continue
                extents=rel@basis[:,1:]
                rough=np.sqrt(max(vals[0],0.))
                self.fits[j]=(q,basis,extents.min(0),extents.max(0),rough,count)
                self.valid[j]=VALID

    def query(self,direction,origin,ranges,pose,ids,proposals=None):
        n=len(ids);out=results(n)
        o=origin[ids]@pose.R.T+pose.t
        v=direction[ids]@pose.R.T
        z=ranges[ids]
        endpoint=o+z[:,None]*v
        if proposals is None:
            inside=np.flatnonzero(np.all((endpoint>=self.lo)&(endpoint<=self.hi),axis=1))
            dist,found=self.tree.query(endpoint[inside],distance_upper_bound=.23)
            out["status"][inside]=1
            use=np.isfinite(dist)
            ix=inside[use];keys=found[use]
        else:
            ix=np.flatnonzero(proposals>=0);keys=proposals[ix]
            out["status"][:]=1
        if len(ix)==0:return out
        self.fit(keys)
        out["key"][ix]=keys
        out["status"][ix]=self.valid[keys]
        ok=self.valid[keys]==VALID
        if not ok.any():return out
        ix=ix[ok];keys=keys[ok]
        q,B,lo,hi,r,count=map(np.asarray,zip(*(self.fits[k] for k in keys)))
        normal=B[:,:,0]
        nv=np.einsum("ni,ni->n",normal,v[ix]);absnv=abs(nv)
        dot=np.einsum("ni,ni->n",normal,q-o[ix])
        depth=np.divide(dot,nv,out=np.full_like(dot,np.nan),where=absnv>=.25)
        intersection=o[ix]+depth[:,None]*v[ix]
        margin=np.einsum("nji,nj->ni",B[:,:,1:],intersection-q)
        error=z[ix]-depth
        out["status"][ix]=np.select(
            [absnv<.25,~np.isfinite(depth)|(depth<=.42)|(abs(error)>.22),
             np.any((margin<lo+.008)|(margin>hi-.008),axis=1)],
            [4,5,6],default=VALID)
        live=out["status"][ix]==VALID
        dist,_=self.tree.query(intersection[live],distance_upper_bound=self.support_distance)
        out["status"][ix[live][~np.isfinite(dist)]]=7
        for name,data in (("depth",depth),("error",error),("incidence",absnv),("rough",r),("count",count),
                          ("n",normal),("point",intersection)):
            out[name][ix]=data
        return out

    def independent(self,direction,origin,ranges,pose,ids):
        """Enumerate finite local surfaces along the posed ray with a fixed depth schedule."""
        o=origin[ids]@pose.R.T+pose.t
        v=direction[ids]@pose.R.T
        out=results(len(ids))
        proposals=np.arange(.50,15.01,.16)
        probe=o[:,None,:]+v[:,None,:]*proposals[None,:,None]
        d,k=self.tree.query(probe,distance_upper_bound=.13)
        for i,key_row in enumerate(k):
            keys=np.unique(key_row[np.isfinite(d[i])])
            if not len(keys):continue
            # Fit each independent map proposal and reject separate depth hypotheses.
            self.fit(keys)
            hypotheses=[]
            for key in keys[self.valid[keys]==VALID]:
                q,B,lo,hi,_,_=self.fits[key]
                nv=B[:,0]@v[i]
                if abs(nv)<.25:continue
                depth=(B[:,0]@(q-o[i]))/nv
                if not .42<depth<15.05:continue
                p=o[i]+depth*v[i]
                xy=B[:,1:].T@(p-q)
                if np.any(xy<lo+.008) or np.any(xy>hi-.008):continue
                distance,_=self.tree.query(p,distance_upper_bound=self.support_distance)
                if np.isfinite(distance):hypotheses.append((depth,key))
            if not hypotheses:continue
            if max(x[0] for x in hypotheses)-min(x[0] for x in hypotheses)>.08:
                out["status"][i]=9
                continue
            center=min(hypotheses)[1]
            one=self.query(direction,origin,ranges,pose,ids[i:i+1],np.array([center]))
            for name in out:out[name][i]=one[name][0]
        return out
