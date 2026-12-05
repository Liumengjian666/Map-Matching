"""Fixed historical candidate re-evaluation with explicit reference and mode limits."""
import argparse
import gzip
from pathlib import Path
import shutil

import numpy as np

from independent import rows, write
from localization import Surface, query, valid, weights, robust_cost, voxel_ids, uniform_voxel_budget
from audit import select_adaptive, group_ids
from verify_theory import load_map


def extract(asset,name,cache):
    src=asset/(name+".pcd.gz")
    out=cache/(name+".pcd")
    if not out.exists():
        with gzip.open(src,"rb") as f,out.open("wb") as g:
            shutil.copyfileobj(f,g)
    return load_map(out)


def compare(path,cache,out):
    cache.mkdir(parents=True,exist_ok=True)
    assets=path/"r3_fixed_assets"
    bank={r["candidate_id"]:r for r in rows(path/"fixed_candidate_manifest.csv")}
    output=[]
    for pair in rows(path/"fixed_candidate_pairs.csv"):
        aid,bid=pair["candidate_a"],pair["candidate_b"]
        ma,mb=bank[aid],bank[bid]
        identity=lambda row: np.array([[float(row[f"T{i}{j}"]) for j in range(4)] for i in range(4)])
        a,b=identity(ma),identity(mb)
        axis=b[:3,3]-a[:3,3];axis/=np.linalg.norm(axis)
        source=extract(assets,ma["frame"]+"_source_native_0p1m",cache)
        approximations=[]
        for leaf in (.15,.055):
            states=[]
            for key,T in ((aid,a),(bid,b)):
                cloud=extract(assets,key+"_local_map_raw",cache)
                tile=Surface(cloud[voxel_ids(cloud,leaf)],leaf,radius=.24)
                # The historical assets are in the candidate's sensor coordinate.
                states.append(query(tile,source,T[:3,:3].T@axis))
            approximations.append(states)
        coarse_a,coarse_b=approximations[0]
        fine_a,fine_b=approximations[1]
        common=np.flatnonzero(np.logical_and.reduce([valid(v) for v in (coarse_a,coarse_b,fine_a,fine_b)]))
        role={"H307_correct_wrong":"ELIGIBLE_DEVELOPMENT_PROXY_COUPLED",
              "H515_boundary_rank":"RANK_MISORDER_GRID_ONLY_MODE_UNCERTIFIED",
              "H307_native_competitors":"SEPARATED_TWO_WRONG_REFERENCE"}[pair["pair_id"]]
        base=dict(case=ma["frame"],pair=pair["pair_id"],reference="KOIDE_BATCH_LIDAR_IMU_MAP_RELATED_PROXY",
                  candidate_a=aid,candidate_b=bid,translation_separation_m=pair["translation_m"],rotation_separation_deg=pair["rotation_deg"],
                  a_reference_m=ma["translation_error_m"],b_reference_m=mb["translation_error_m"],
                  a_reference_deg=ma["rotation_error_deg"],b_reference_deg=mb["rotation_error_deg"],
                  a_native_score=ma["native_mean"],b_native_score=mb["native_mean"],
                  classification=role, common=len(common))
        if len(common)<30:
            output.append(dict(base, method="ALL",decision="INSUFFICIENT_SHARED_SUPPORT"))
            continue
        cA,cB,fA,fB=[q[common] for q in (coarse_a,coarse_b,fine_a,fine_b)]
        # With separately framed normals we use absolute point-plane distances.
        def signals(x,y):
            gap=abs(abs(x[:,0])-abs(y[:,0]))
            sigma=.015+np.maximum(x[:,2],y[:,2])
            beta=.008+np.maximum(x[:,2],y[:,2])
            return gap**2/(2*sigma**2),np.maximum(0,gap**2-2*beta*gap)/(2*sigma**2)
        ic,mc=signals(cA,cB);iff,mf=signals(fA,fB)
        grp=group_ids(fA[:,6:9],fA[:,3:6])
        K=len(common)//2
        use=mf>1.10*mc
        arms=[
            ("COARSE_FULL",np.arange(len(common)),np.zeros(len(common),bool)),
            ("FINE_FULL",np.arange(len(common)),np.ones(len(common),bool)),
            ("FINE_VOXEL",uniform_voxel_budget(source[common],K),np.ones(len(common),bool)),
            ("T6_INCREMENT",select_adaptive(grp,np.maximum(0.,iff-ic),K),np.ones(len(common),bool)),
            ("ABSOLUTE_FINE",select_adaptive(grp,iff,K),np.ones(len(common),bool)),
            ("ADAPTIVE",select_adaptive(grp,np.maximum(mc,np.where(use,mf,0.)),K),use),
        ]
        for method,ix,expr in arms:
            w=weights(source[common[ix]])
            ea,eb=np.where(expr,fA[:,0],cA[:,0])[ix],np.where(expr,fB[:,0],cB[:,0])[ix]
            la,lb=robust_cost(ea,w),robust_cost(eb,w)
            _,labels=np.unique(grp[ix],return_inverse=True)
            terms=np.bincount(labels,weights=w*(np.minimum(eb**2,.01)-np.minimum(ea**2,.01)))
            top=int(np.argmax(abs(terms)))
            rem=terms.sum()-terms[top]
            strong=abs(lb-la)>.10*max(la,lb) and (lb-la)*rem>0 and len(terms)>=3
            output.append(dict(base, method=method,budget=len(ix),fine_count=int(expr[ix].sum()),a_loss=la,b_loss=lb,
                                    without_best_group=rem,decision=("A" if la<lb else "B") if strong else "AMBIGUOUS",
                                    qualifier="ABS_POINT_PLANE_EMPIRICAL_MARGIN"))
    write(out,output)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("path","cache","out"):
        p.add_argument(key,type=Path)
    args=p.parse_args()
    compare(**vars(args))
