"""Frozen positive matching, residual, caching and physical-scale studies."""
import json
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree
from model import HERE,Map,cache,extracted,subsample,read_pcd,write,rows,pcd,transform
from match import run
from assets import public_cases,matrix,Q10,R1
from run import digest
from fine import match as legacy_match, features

PARENT=Path("/home/jian/p64_r3_q11_r2_ws/run/r2/fixed")
PRIOR=HERE.parent/"p64_r3_q11_strong_subspace_fine_geometric_discrimination"


def score_legacy(case,root,bank):
    slot=np.loadtxt(PARENT/case.name/"slots.tsv",ndmin=2)
    pose=slot[:,4:].reshape(-1,4,4)
    view=np.median(pose[:,:3,3],axis=0)
    ids=np.flatnonzero(np.linalg.norm(bank.p-view,axis=1)<8.2)
    q=bank.p[ids]
    start=perf_counter()
    fd,nd,dd=features(q,view)
    fresh_s=perf_counter()-start
    p=read_pcd(case.scan)
    p=subsample(p[(np.linalg.norm(p,axis=1)>.45)&(np.linalg.norm(p,axis=1)<7.)],.07)
    d,n,s=features(p,np.zeros(3))
    at=np.flatnonzero(s["fine"])
    tree=cKDTree(q)
    w=np.loadtxt(PARENT/case.name/"axis.tsv")
    from model import blocks
    labs=blocks(p,.32)
    results={}
    start=perf_counter()
    for variant,desc,normal,fine in (("FRESH_VIEW",fd,nd,dd["fine"]),("CACHED_VIEW",bank.hist[ids],bank.n[ids],bank.proposals[ids])):
        scores=[]
        for t in pose:
            (a,b,value,g,e),_,_=legacy_match(p,d,n,at,q,desc,normal,tree,fine,t,w)
            mass=np.zeros(labs.max()+1)
            np.maximum.at(mass,labs[a[g]],value[g]*(1-e[g]/.105))
            scores.append(mass.sum())
        results[variant]=np.array(scores)
    cosine=np.sum(fd*bank.hist[ids],axis=1)
    sign=np.sum(nd*bank.n[ids],axis=1)
    return dict(case=case.name,stage="LEGACY_FPFH_IDENTICAL_POINTS",
                fresh_map_s=fresh_s,paired_score_s=perf_counter()-start,points=len(ids),
                normal_sign_flip=int((sign<0).sum()),hist_cos_p05=np.percentile(cosine,5),
                fresh_top=int(np.argmax(results["FRESH_VIEW"])),cache_top=int(np.argmax(results["CACHED_VIEW"])),
                raw_score_delta_max=float(np.max(abs(results["FRESH_VIEW"]-results["CACHED_VIEW"]))))


def scale_study(out):
    # Freeze one local crop at the published R2 f55 matching witness centroid.
    f=Path("/home/jian/p64_r3_q11_r2_ws/run/r2/causal_R2_FINE/r2_55")
    x=rows(f/"correspondences.csv")
    chosen=next(r["index"] for r in rows(f/"fine_ranking.csv") if r["rank"]=="1")
    matches=[r for r in x if r["index"]==chosen and r["inlier"]=="1"]
    center=np.median([[float(r[k]) for k in ("qx","qy","qz")] for r in matches],axis=0)
    local=[]
    raw=np.memmap(R1/"full_map/products/local.xyzf",mode="r",dtype="<f4").reshape(-1,3)
    for i in range(0,len(raw),250000):
        p=raw[i:i+250000]
        use=np.all(abs(p-center)<.60,axis=1)
        if use.any():
            local.append(np.asarray(p[use],float))
    cloud=np.concatenate(local)
    record=[]
    view=np.array([106.9,33.9,-.45])
    for label,points in (("RAW_SCAN_MAP",cloud),("3.5CM",subsample(cloud,.035)),("7CM",subsample(cloud,.07))):
        t,sec=extracted(points,view)
        keep=t["accepted"]
        record.append(dict(case="Hilti55_local_map_patch",scale=label,points=len(points),detail=int(keep.sum()),
                         center=";".join(map(str,center)),time_s=sec,
                         offset_p90_m=np.percentile(abs(t["sig"][keep,0]),90) if keep.any() else ""))
        if keep.any():
            pcd(out/f"scale_{label}.pcd",points[keep])
    write(out/"PHYSICAL_SCALE.csv",record)


def main(root,out):
    out.mkdir(exist_ok=True,parents=True)
    cfg=json.loads((PRIOR/"protocol.json").read_text())
    timings=[]
    for case in public_cases(cfg):
        short=case.name[:2].lower() if case.name.startswith("W") else "hilti"
        target=root/f"{short}.npz"
        if not target.is_file():
            cache(case.fine_map,target,case.origin[:3,3],9.,.07)
        bank=Map(target)
        event=out/case.name
        event.mkdir(exist_ok=True)
        for n in ("slots.tsv","axis.tsv"):
            (event/n).write_bytes((PARENT/case.name/n).read_bytes())
        np.savetxt(event/"pred.tsv",case.origin)
        run(event,case.scan,bank,arm="D3",audit=True,write_winner=False)
        timings.append(dict(case=case.name,stage="FROZEN_WORKER",load_and_index_s=bank.load_s,
                            **rows(event/"summary.csv")[0]))
        if case.name in ("W1_-0.30","Hilti_55"):
            timings.append(score_legacy(case,root,bank))
        print(case.name,flush=True)
    write(out/"cache_audit.csv",timings)
    scale_study(out)


if __name__=="__main__":
    main(*map(Path,sys.argv[1:]))
