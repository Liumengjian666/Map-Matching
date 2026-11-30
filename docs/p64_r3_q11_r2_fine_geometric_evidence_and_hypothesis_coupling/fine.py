"""Positive-only local geometry registration on a fixed candidate bank."""
import argparse
import os
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
from scipy.optimize import minimize_scalar
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
PRIOR = HERE.parent/"p64_r3_q11_strong_subspace_fine_geometric_discrimination"
sys.path.insert(0,str(PRIOR))
from assets import pcd, read_pcd, rows, write, vector
from core import delta, blocks, quota_random, transform, voxel
from geometry import Geometry

CONFIG = dict(leaf=.07, normal_radius=.16, histogram_radius=.29, max_association=.23,
              normal_cos=.68, histogram_cos=.68, inlier_m=.105, weak_window=.055,
              min_blocks=4, mode_margin=.10, block=.32)


def subsample(x,leaf):
    _, ix=np.unique(np.floor(x/leaf),axis=0,return_index=True)
    return x[np.sort(ix)]


def features(points, viewpoint):
    import open3d as o3d
    cloud=o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=CONFIG["normal_radius"],max_nn=32))
    cloud.orient_normals_towards_camera_location(viewpoint)
    normals=np.asarray(cloud.normals).copy()
    histogram=o3d.pipelines.registration.compute_fpfh_feature(
        cloud,o3d.geometry.KDTreeSearchParamHybrid(radius=CONFIG["histogram_radius"],max_nn=56))
    d=np.asarray(histogram.data).T.copy()
    # Root histograms with cosine similarity implement a normalized
    # Bhattacharyya coefficient, independent of neighborhood sample count.
    d=np.sqrt(np.maximum(d,0.))
    d/=np.maximum(np.linalg.norm(d,axis=1,keepdims=True),1e-10)
    geom=Geometry(points).describe(np.arange(len(points)))
    return d,normals,geom


def match(p,feat,n,selected,q,qfeat,qn,tree, qfine, pose, weak):
    if not len(selected):
        return tuple(np.empty(0,dtype=d) for d in (int,int,float,bool,float)),pose.copy(),0.
    source=p[selected]
    world=transform(source,pose)
    ds, j=tree.query(world,k=min(12,len(q)),distance_upper_bound=CONFIG["max_association"])
    if ds.ndim==1:
        ds,j=ds[:,None],j[:,None]
    v=np.isfinite(ds)
    j=np.where(v,j,0)
    hist=np.einsum("ij,ikj->ik",feat[selected],qfeat[j])
    nn=np.abs(np.einsum("ij,ikj->ik",n[selected]@pose[:3,:3].T,qn[j]))
    safe=v & qfine[j] & (hist>=CONFIG["histogram_cos"]) & (nn>=CONFIG["normal_cos"])
    quality=hist*nn*np.exp(-.5*(ds/.15)**2)
    best=np.argmax(np.where(safe,quality,-1.),axis=1)
    a=np.flatnonzero(safe.any(1))
    b=j[a,best[a]]
    value=quality[a,best[a]]
    # Unique map block correspondences prevent multiple queries reusing one feature.
    order=np.argsort(-value,kind="stable")
    _, unique=np.unique(b[order],return_index=True)
    unique=order[np.sort(unique)]
    a,b,value=a[unique],b[unique],value[unique]
    ids=selected[a]
    base=world[a]
    target=q[b]
    if not len(ids):
        return (ids,b,value,np.zeros(0,bool),np.empty(0)),pose.copy(),0.
    body=weak[:3]+np.cross(np.broadcast_to(weak[3:]/5,(len(ids),3)),p[ids])
    direction=body@pose[:3,:3].T
    residual=base-target
    # A small robust fitting problem within the same candidate neighborhood.
    def cost(s):
        err=np.linalg.norm(residual+s*direction,axis=1)
        return float(value@np.minimum(err**2,CONFIG["inlier_m"]**2))
    w=CONFIG["weak_window"]
    opt=minimize_scalar(cost,bounds=(-w,w),method="bounded",options={"xatol":.001})
    u=float(opt.x) if cost(opt.x)<cost(0) else 0.
    t=pose@delta(weak*u,5.)
    error=np.linalg.norm(transform(p[ids],t)-target,axis=1)
    good=error<=CONFIG["inlier_m"]
    return (ids,b,value,good,error),t,u


def run(folder,source,map_path,ablate=False):
    start=perf_counter()
    slots=np.loadtxt(folder/"slots.tsv",ndmin=2)
    weak=np.loadtxt(folder/"axis.tsv")
    poses=slots[:,4:].reshape(-1,4,4)
    assert weak.shape==(6,) and np.isclose(np.linalg.norm(weak),1.,atol=.02)
    p=read_pcd(source)
    distance=np.linalg.norm(p,axis=1)
    p=subsample(p[(distance>.45)&(distance<7.)],CONFIG["leaf"])
    origin=np.median(poses[:,:3,3],axis=0)
    if os.environ.get("R2_FINE_CROP"):
        q=np.load(os.environ["R2_FINE_CROP"])["points"]
    else:
        q=read_pcd(map_path)
    crop=np.linalg.norm(q-origin,axis=1)<8.2
    q=subsample(q[crop],CONFIG["leaf"])
    if min(len(p),len(q))<20:
        write(folder/"fine_summary.csv",[dict(status="EMPTY_ROI")])
        return
    feat,n,fields=features(p,np.zeros(3))
    qfeat,qn,qfields=features(q,origin)
    qfine=qfields["fine"]
    tree=cKDTree(q)
    selected=np.flatnonzero(fields["fine"])
    labels=blocks(p,CONFIG["block"])
    total_labels=max(1,len(np.unique(labels[selected])))
    t_feat=perf_counter()
    tracks=[]
    for t in poses:
        tracks.append(match(p,feat,n,selected,q,qfeat,qn,tree,qfine,t,weak))
    modes=slots[:,0].astype(int)
    rng=np.random.default_rng(72113)
    subsets={"FULL":selected}
    if ablate and len(selected)>=12:
        lim=len(selected)//2
        g=weak[:3]+np.cross(weak[3:]/5,p)
        sens=np.einsum("ij,ij->i",g,n)**2
        weak_idx=np.argsort(-sens[selected],kind="stable")[:lim]
        labs=blocks(p[selected],.75)
        subsets.update(VOXEL=selected[voxel(p[selected],lim)],
                       WEAK=selected[weak_idx],
                       SPACE_RANDOM=selected[quota_random(labs,weak_idx,rng)])
        # Variance of verified positive evidence across mode representatives.
        # Only use it when independent geometric matches qualify in two modes.
        mode_support=[]
        strong_modes=0
        for m in np.unique(modes):
            arr=np.zeros(len(p))
            for i in np.flatnonzero(modes==m):
                (a,b,value,good,error),_,_=tracks[i]
                arr[a[good]]=np.maximum(arr[a[good]],value[good])
            mode_support.append(arr)
            strong_modes+=len(np.unique(labels[arr>0]))>=CONFIG["min_blocks"]
        if strong_modes>=2:
            var=np.var(mode_support,axis=0)
            subsets["MODE_DIFF"]=selected[np.argsort(-var[selected],kind="stable")[:lim]]
    out=[]
    final=None
    details=[]
    for arm, mask in subsets.items():
        ranks=[]
        if arm=="FULL":
            fits=tracks
        else:
            fits=[match(p,feat,n,mask,q,qfeat,qn,tree,qfine,t,weak) for t in poses]
        for i,((a,b,value,good,error),t,u) in enumerate(fits):
            aa=a[good]
            bb=b[good]
            label=labels[aa]
            mass=np.zeros(labels.max()+1)
            # At most one vote per local spatial block.
            np.maximum.at(mass,label,value[good]*(1-error[good]/CONFIG["inlier_m"]))
            score=mass.sum()/total_labels
            rec=dict(arm=arm,index=i,mode=int(modes[i]),score=score,pairs=len(a),
                     inliers=len(aa),blocks=len(np.unique(label)),
                     median_inlier_m=float(np.median(error[good])) if good.any() else "",
                     weak_shift=u,pose=vector(t))
            ranks.append(rec)
            if arm=="FULL":
                pair_pose=transform(p[a],t)
                for ix,(src,tgt) in enumerate(zip(a,b)):
                    details.append([i,int(modes[i]),int(src),int(tgt),float(value[ix]),int(good[ix]),
                                    *pair_pose[ix],*q[tgt],float(error[ix])])
        ranked=sorted(ranks,key=lambda r:(-r["score"],r["index"]))
        best=ranked[0]
        alt=next((v for v in ranked if v["mode"]!=best["mode"]),None)
        qualified=best["blocks"]>=CONFIG["min_blocks"] and (alt is None or
                     best["score"]>(1+CONFIG["mode_margin"])*alt["score"])
        for rank,record in enumerate(ranked,1):
            record.update(rank=rank,selected=rank==1 and qualified)
            out.append(record)
        if arm=="FULL" and qualified:
            final=fits[best["index"]][1]
            with (folder/"winner.tsv").open("w") as f:
                print(best["index"],*final.ravel(),file=f)
            a,b,_,g,_=fits[best["index"]][0]
            evidence=transform(p[a[g]],final)
            pcd(folder/"matched_source.pcd",evidence)
            pcd(folder/"matched_map.pcd",q[b[g]])
    write(folder/"fine_ranking.csv",out)
    fields=["index","mode","source_id","target_id","quality","inlier","px","py","pz","qx","qy","qz","residual_m"]
    np.savetxt(folder/"correspondences.csv",np.asarray(details).reshape(-1,len(fields)),delimiter=",",
               fmt="%.9g",header=",".join(fields),comments="")
    write(folder/"fine_summary.csv",[dict(status="FINE_SELECTED" if final is not None else "AMBIGUOUS",
                slots=len(slots),modes=len(np.unique(modes)),scan_points=len(p),map_points=len(q),source_features=len(selected),
                map_features=int(qfine.sum()),extract_s=t_feat-start,wall_s=perf_counter()-start)])


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("folder",type=Path)
    parser.add_argument("source",type=Path)
    parser.add_argument("map",type=Path)
    parser.add_argument("--ablate",action="store_true")
    a=parser.parse_args()
    run(a.folder,a.source,a.map,a.ablate)
