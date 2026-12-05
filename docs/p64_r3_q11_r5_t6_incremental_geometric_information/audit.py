"""Audit real beam IDs through all support, information and budget stages."""
import argparse
import csv
import heapq
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from beam_surface import Labels, Pose, Surface, VALID, unit_beams, voxel_ids
from solvers import CLIP, cost, offset, solve, strong_controls, terms, weights
from verify_theory import load_map

LEVELS=(("TARGET",.15),("10CM",.10),("35MM",.035),("RAW",.018))
SAMPLING=(("RAW",0.),("35MM",.035),("50MM",.05),("10CM",.10),("12CM",.12))
SEEDS=(45101,45102,45103)


def table(path):
    with path.open() as f:return list(csv.DictReader(f))

def write(path,data):
    if not data:return
    with path.open("w",newline="") as f:
        out=csv.DictWriter(f,fieldnames=list(data[0]),lineterminator="\n")
        out.writeheader();out.writerows(data)


def pose(row):
    return Pose(Rotation.from_euler("XYZ",[float(row[k]) for k in ("rx","ry","rz")]).as_matrix(),
                np.array([float(row[k]) for k in ("x","y","z")]))


def mask(projection):
    return projection["status"]==VALID


def compress(p,ids):
    return {k:v[ids] for k,v in p.items()}


def eps(p,q):
    return .015+2*np.maximum(p["rough"]/p["incidence"],q["rough"]/q["incidence"])


def increment(A,B,C,D):
    dc=B["depth"]-A["depth"]
    df=D["depth"]-C["depth"]
    gap=(D["depth"]-B["depth"])-(C["depth"]-A["depth"])
    np.testing.assert_allclose(df,dc+gap,atol=1e-10,rtol=0)
    i=dc*dc/(2*eps(A,B)**2);j=df*df/(2*eps(C,D)**2)
    return dc,df,gap,i,j


def group_ids(points,normals,step=.25):
    normal=np.argmax(abs(normals),axis=1)
    dist=points[np.arange(len(points)),normal]
    z=np.where(normal==2,0,np.floor(points[:,2]/.9))
    groups=np.c_[normal,np.floor(dist/step),z]
    return np.unique(groups,axis=0,return_inverse=True)[1]


def select_adaptive(groups,quality,k):
    queues=[ids[np.argsort(-quality[ids],kind="stable")] for ids in partition(groups)]
    heap=[(-quality[ids[0]],g,0) for g,ids in enumerate(queues)]
    heapq.heapify(heap)
    selected=[]
    while len(selected)<k:
        _,g,j=heapq.heappop(heap)
        selected.append(queues[g][j])
        if j+1<len(queues[g]):
            i=queues[g][j+1]
            heapq.heappush(heap,(-quality[i]/np.sqrt(2+j),g,j+1))
    return np.array(selected)


def partition(labels):
    _,ix,count=np.unique(labels,return_inverse=True,return_counts=True)
    return np.split(np.argsort(ix,kind="stable"),np.cumsum(count)[:-1])


def uniform_voxel_budget(points,k):
    """Use a sufficiently fine lattice and trim its representatives spatially."""
    lo,hi=0.,.24
    representatives=voxel_ids(points,lo)
    for _ in range(16):
        mid=(lo+hi)/2
        trial=voxel_ids(points,mid)
        if len(trial)>=k:
            lo,representatives=mid,trial
        else:
            hi=mid
    voxels=np.floor(points[representatives]/max(lo,1.e-7))
    order=np.lexsort((voxels[:,2],voxels[:,1],voxels[:,0]))
    return representatives[order[np.linspace(0,len(order)-1,k,dtype=int)]]


def scores(A,B,points,ids):
    p=points[ids]
    w=weights(p)
    ae=np.minimum(A["error"][ids]**2,CLIP**2)
    be=np.minimum(B["error"][ids]**2,CLIP**2)
    la=float(w@ae);lb=float(w@be)
    group=group_ids(A["point"][ids],A["n"][ids])
    g=np.bincount(group,weights=be-ae)/np.bincount(group)
    remain=g.sum()-g[np.argmax(abs(g))]
    decisive=len(ids)>=30 and len(g)>=3 and abs(lb-la)>.10*max(la,lb) and (lb-la)*remain>0
    return la,lb,len(g),float(remain),bool(decisive)


def evaluate(a):
    a.output.mkdir(parents=True,exist_ok=True)
    rows=table(a.native)
    if a.scan.suffix==".npz":
        with np.load(a.scan) as f:
            p=f["points"].astype(float);o=f["origin"].astype(float)
            raw=f["raw"].astype(float);deskew=bool(f["compensated"])
    else:
        p=np.asarray(load_map(a.scan),dtype=float);o=np.zeros_like(p);raw=p;deskew=False
    v,z=unit_beams(p,o)
    ids=np.flatnonzero(np.isfinite(z)&(z>=.42))
    axis=np.loadtxt(a.context)[6:9];axis/=np.linalg.norm(axis)
    Arow=next(x for x in rows if x["kind"]=="A")
    Brow=next(x for x in rows if x["kind"].startswith("B_"))
    A,B=pose(Arow),pose(Brow)
    use8=np.flatnonzero(z[ids]<=8.)
    use15=np.flatnonzero(z[ids]<=15.)
    # Original return IDs are indexed before the source resolution and range gates.
    masks={}
    for name,leaf in SAMPLING:
        selected=voxel_ids(p,leaf,ids)
        gate=np.isin(ids,selected,assume_unique=True)
        masks[name]=gate
    audit=[];source=[];distance=[];phys=[];incr=[];support=[];runtime=[];compare=[]
    projections={}
    layers={}
    for name,leaf in LEVELS:
        start=perf_counter()
        point=np.load(a.maps/(name+".npy"),mmap_mode="r")
        layers[name]=Surface(point,leaf,radius=.24)
        runtime.append(dict(frame=a.frame,stage=name+"_INDEX",elapsed_s=perf_counter()-start))
        start=perf_counter()
        obj=layers[name]
        x=obj.query(v,o,z,A,ids);y=obj.query(v,o,z,B,ids)
        projections[name]=(x,y)
        runtime.append(dict(frame=a.frame,stage=name+"_ALL_RAW_RAYS",elapsed_s=perf_counter()-start))
        print(f"{a.frame} {name} full-beam queries complete",flush=True)
        both=mask(x)&mask(y)
        for tag,lim in (("8M",8.),("15M",15.),("MAP_COVERAGE",np.inf)):
            inside=z[ids]<=lim
            pool=np.flatnonzero(inside&both)
            if len(pool):
                w=axis
                weak=float(np.sum((x["n"][pool]@w)**2))
                coarse_x=np.mean(abs(x["depth"][pool]-y["depth"][pool]))
                wide=np.count_nonzero(abs(x["n"][pool]@axis)>.60)
            else:weak=coarse_x=wide=0.
            distance.append(dict(frame=a.frame,layer=name,range=tag,raw_range_legal=int(inside.sum()),
                                 map_endpoint_inside_a=int((inside&(x["status"]!=0)).sum()),valid_a=int((inside&mask(x)).sum()),
                                 valid_b=int((inside&mask(y)).sum()),pair_common=len(pool),weak_curvature_sum=weak,
                                 strong_axis_facing=int(wide),mean_absolute_range_gap_m=coarse_x))
            for sample,on in masks.items():
                q=inside&on
                fit=np.flatnonzero(q&both)
                source.append(dict(frame=a.frame,layer=name,range=tag,source=sample,source_count=int(q.sum()),
                    a_valid=int(np.count_nonzero(q&mask(x))),b_valid=int(np.count_nonzero(q&mask(y))),pair_common=len(fit),
                    weak_curvature_sum=float(np.sum((x["n"][fit]@axis)**2)),
                    median_abs_gap_m=np.median(abs(x["depth"][fit]-y["depth"][fit])) if len(fit) else ""))
        nearby=use8[masks["10CM"][use8]]
        for tag,radius,policy in (("MATCHED",.24,"ALL"),("SMALL",.10,"ALL"),("MID",.16,"ALL"),
                                  ("CAPPED",.24,"CAP48"),("SPACE035",.24,"SPACE035"),("T5_CONFIG_PORT",.16,"ALL")):
            start=perf_counter()
            # New support radius/cap, exactly the same map KD index and physical points.
            if tag=="MATCHED":
                m,n=compress(x,nearby),compress(y,nearby)
            else:
                from copy import copy
                test=copy(obj)
                test.radius=max(.10,2.3*leaf) if tag=="T5_CONFIG_PORT" else radius
                test.cap=48 if tag=="T5_CONFIG_PORT" or policy=="CAP48" else 0
                test.spatial=policy=="SPACE035"
                test.support_distance=max(.028,.8*leaf) if tag=="T5_CONFIG_PORT" else .08
                test.fits={};test.valid=np.full(len(obj.p),-1,dtype=np.int8)
                m=test.query(v,o,z,A,ids[nearby]);n=test.query(v,o,z,B,ids[nearby])
            valid=mask(m)&mask(n)
            phys.append(dict(frame=a.frame,layer=name,variant=tag,radius_m=(max(.10,2.3*leaf) if tag=="T5_CONFIG_PORT" else radius),
                cap=(48 if tag in ("CAPPED","T5_CONFIG_PORT") else 0),input_rays=len(nearby),
                valid_a=int(mask(m).sum()),valid_b=int(mask(n).sum()),common=int(valid.sum()),
                median_neighbors_a=np.median(m["count"][mask(m)]) if mask(m).any() else "",
                median_roughness_a_m=np.median(m["rough"][mask(m)]) if mask(m).any() else "",
                mean_abs_gap_m=np.mean(abs(m["depth"][valid]-n["depth"][valid])) if valid.any() else "",
                elapsed_s=perf_counter()-start))
    ca,cb=projections["TARGET"]
    common_all=np.logical_and.reduce([mask(x)&mask(y) for x,y in projections.values()])
    for name in ("10CM","35MM","RAW"):
        x,y=projections[name]
        c_ok=mask(ca)&mask(cb);f_ok=mask(x)&mask(y)
        for tag,go in (("A_SHARED",c_ok&f_ok),("B_NATIVE_COARSE",c_ok),("B_NATIVE_FINE",f_ok),("C_FINE_ONLY",f_ok&~c_ok)):
            for bound in (8.,15.,np.inf):
                q=np.flatnonzero(go&(z[ids]<=bound))
                if not len(q):continue
                fake=lambda row:mask(row).all()
                m,n,p1,p2=[compress(l,q) for l in (ca,cb,x,y)]
                raw_dc=n["depth"]-m["depth"] if fake(m) and fake(n) else None
                raw_df=p2["depth"]-p1["depth"] if fake(p1) and fake(p2) else None
                vr=float(np.median(abs(raw_dc))) if raw_dc is not None else ""
                vf=float(np.median(abs(raw_df))) if raw_df is not None else ""
                base=dict(frame=a.frame,layer=name,pool=tag,range="MAP" if np.isinf(bound) else str(int(bound)),count=len(q),
                          coarse_gap_abs_median_m=vr,fine_gap_abs_median_m=vf)
                if raw_dc is not None and raw_df is not None:
                    dc,df,delta,ic,j=increment(m,n,p1,p2)
                    i=j-ic
                    base.update(delta_abs_median_m=np.median(abs(delta)),I_coarse=np.mean(ic),I_fine=np.mean(j),
                                I_delta=np.mean(i),positive=int((i>0).sum()),negative=int((i<0).sum()),
                                weak_coarse_H=np.sum((m["n"]@axis)**2),weak_fine_H=np.sum((p1["n"]@axis)**2))
                else:base.update(delta_abs_median_m="",I_coarse="",I_fine="",I_delta="",positive="",negative="",weak_coarse_H="",weak_fine_H="")
                incr.append(base)
        exclusive=np.flatnonzero(f_ok&~c_ok&(z[ids]<=15.))
        diverse=voxel_ids(p,.30,ids[exclusive])
        sub=diverse[np.linspace(0,len(diverse)-1,min(160,len(diverse)),dtype=int)] if len(diverse) else diverse
        start=perf_counter()
        da=layers[name].independent(v,o,z,A,sub);db=layers[name].independent(v,o,z,B,sub)
        draw=np.searchsorted(ids,sub)
        status=mask(da)&mask(db)
        stable=status&(abs(da["depth"]-x["depth"][draw])<.03)&(abs(db["depth"]-y["depth"][draw])<.03)
        support.append(dict(frame=a.frame,layer=name,fine_exclusive_15m=len(exclusive),target_stratified_probe=len(sub),
            independent_pair_legal=int(status.sum()),agrees_with_endpoint_30mm=int(stable.sum()),
            ambiguous_surface=int(((da["status"]==9)|(db["status"]==9)).sum()),
            elapsed_s=perf_counter()-start,provenance="MERGED_MAP_REPEAT_SUPPORT_ONLY"))
    fine_a,fine_b=projections["35MM"]
    shared=np.flatnonzero(mask(ca)&mask(cb)&mask(fine_a)&mask(fine_b)&(z[ids]<=8.))
    if len(shared)<30:
        for name,group in (("source",source),("range",distance),("matched",phys),("increment",incr),
                           ("exclusive",support),("runtime",runtime)):
            write(a.output/(name+".csv"),group)
        (a.output/"summary.json").write_text(json.dumps(dict(frame=a.frame,deskew=deskew,raw_rays=len(ids),
          shared_audit_8m=len(shared),status="INSUFFICIENT_SHARED_LEGAL_RAYS"),indent=2)+"\n")
        return
    initial=np.flatnonzero(masks["RAW"]&(z[ids]<=8.)&mask(fine_a)&mask(fine_b))
    reference_id=voxel_ids(p,.10,ids[initial])
    stat=np.searchsorted(ids,reference_id)
    fitted=layers["35MM"]
    ca0,cb0,fa0,fb0=[compress(q,shared) for q in (ca,cb,fine_a,fine_b)]
    dc,df,delta,I0,I1=increment(ca0,cb0,fa0,fb0)
    points=p[ids[shared]]
    blocks=np.floor(points/.24).astype(np.int32)
    _,lex=np.unique(blocks,axis=0,return_inverse=True)
    section=partition(lex);quota=[max(1,len(s)//2) for s in section];K=sum(quota)
    eligible=uniform_voxel_budget(points,K)
    key=(fa0["n"]@axis)**2
    margin=np.maximum(0,df*df-2*eps(fa0,fb0)*abs(df))
    groups=group_ids(fa0["point"],fa0["n"])
    method={"S0":np.arange(len(shared)),"S1":eligible,
            "S3":np.argsort(-key,kind="stable")[:K],
            "S4":np.concatenate([q[np.argsort(-margin[q],kind="stable")[:k]] for q,k in zip(section,quota)]),
            "S5":select_adaptive(groups,np.maximum(0.,I1-I0),K)}
    for seed in SEEDS:
        rng=np.random.default_rng(seed)
        method[f"S2_{seed}"]=np.concatenate([rng.choice(q,k,replace=False) for q,k in zip(section,quota)])
    for name,subset in method.items():
        la,lb,g,leave,ok=scores(fa0,fb0,points,subset)
        # Both pose estimates use identical retained measured returns and the same finite reassociation solver.
        errors=[]
        for u in (-.10,.10):
            T=offset(A,axis,u);sel=ids[shared[subset]]
            query=fitted.query(v,o,z,T,sel);q=mask(query)
            if q.sum()<30:continue
            du,*_=solve(fitted,v,o,z,p,T,axis,sel[q],compress(query,q),"POINT_PLANE",True)
            errors.append(abs(du+u))
        audit_points=np.unique(groups[subset])
        compare.append(dict(frame=a.frame,method=name,points=len(subset),budget=K,physical_groups=len(audit_points),
            coarse_I_mean=np.mean(I0[subset]),fine_I_mean=np.mean(I1[subset]),I_gain_mean=np.mean((I1-I0)[subset]),
            nonpositive=int(((I1-I0)[subset]<=0.).sum()),loss_a=la,loss_b=lb,largest_structure_removed_delta=leave,
            qualification=ok,preference="A_PROXY" if lb>la else "B",median_relative_refine_error_m=np.median(errors) if errors else ""))
    selected=np.zeros(len(shared),bool);selected[method["S5"]]=True
    qmin=20
    for k in np.unique(groups):
        q=groups==k
        if q.sum()<qmin:continue
        ind=shared[q]
        for sample in ("RAW","35MM","50MM","10CM","12CM"):
            counts=int(masks[sample][ind].sum())
            audit.append(dict(frame=a.frame,structure=int(k),mode="COARSE_FINE_SHARED_8M",source=sample,
                    raw_real_rays=int(q.sum()),retained_after_sampling=counts,passes_distance_8m=int(q.sum()),
                    passes_map_support=int(q.sum()),enters_discrimination=int(selected[q].sum()),
                    enters_refine_query=int(np.isin(ind,stat).sum()),unknown_reasons="SEE_STAGE_COUNTS"))
    for layer in projections:
        x,y=projections[layer]
        for side,row in (("A",x),("B",y)):
            for depth_range,cut in (("8M",z[ids]<=8.),("15M",z[ids]<=15.),("MAP",np.ones(len(ids),bool))):
                for k,label in enumerate(Labels):
                    n=np.count_nonzero(cut&(row["status"]==k))
                    audit.append(dict(frame=a.frame,structure=layer,mode=side+"_"+depth_range,source="RAW",
                        raw_real_rays=int(cut.sum()),retained_after_sampling=int(cut.sum()),passes_distance_8m="",
                        passes_map_support=n if k==VALID else "",enters_discrimination="",enters_refine_query="",unknown_reasons=f"{label}={n}"))
    # Trace physical neighborhoods from the actual mapped intersection back to
    # measured returns, including rejected rays and returns discarded by voxelization.
    blocks_world=np.floor(fa0["point"]/.30).astype(np.int32)
    _,geom_labels=np.unique(blocks_world,axis=0,return_inverse=True)
    physical_blocks=partition(geom_labels)
    ranked=[q for q in physical_blocks if len(q)>=15]
    ranked=sorted(ranked,key=lambda q:-float(np.median(np.abs(delta[q]))))[:8]
    world=p[ids]@A.R.T+A.t
    actual_selected=ids[shared[method["S5"]]]
    stages=[]
    for k,cell in enumerate(ranked):
        q0=np.median(fa0["point"][cell],axis=0)
        rays=np.flatnonzero(np.linalg.norm(world-q0,axis=1)<=.30)
        for source_name,sm in masks.items():
            kept=rays[sm[rays]]
            range_gate=kept[z[ids[kept]]<=8.]
            near=range_gate[fine_a["status"][range_gate]>=2]
            mapped=range_gate[mask(fine_a)[range_gate]]
            two=range_gate[(mask(fine_a)&mask(fine_b))[range_gate]]
            selected_ids=ids[two][np.isin(ids[two],actual_selected,assume_unique=True)]
            result=[]
            for u in (-.10,.10):
                q=fitted.query(v,o,z,offset(A,axis,u),selected_ids)
                result.append(int(mask(q).sum()))
            stages.append(dict(frame=a.frame,block=k,source=source_name,map_x=q0[0],map_y=q0[1],map_z=q0[2],
                  original_returns=len(rays),source_voxel_kept=len(kept),in_range=len(range_gate),
                  proposed_fine_surface=len(near),grazing=int((fine_a["status"][range_gate]==4).sum()),
                  finite_outside=int((fine_a["status"][range_gate]==6).sum()),
                  supported_A=len(mapped),common_B=len(two),actual_S5_selected=len(selected_ids),
                  goes_to_solver_minus_100mm=result[0],goes_to_solver_plus_100mm=result[1],
                  median_abs_increment_m=np.median(abs(delta[cell])),
                  geometry_label="EVIDENCE_REGION_MERGED_MAP"))
    compare_correspondence=[]
    for name in ("TARGET","35MM","RAW"):
        m,n=projections[name]
        # Fixed spatial representatives from a shared pool. No outcome-ranking is used.
        representatives=voxel_ids(p,.33,ids[shared])
        sample=representatives[np.linspace(0,len(representatives)-1,min(110,len(representatives)),dtype=int)]
        ha=layers[name].independent(v,o,z,A,sample);hb=layers[name].independent(v,o,z,B,sample)
        idx=np.searchsorted(ids,sample);legal=mask(ha)&mask(hb)
        endpoint=mask(m)[idx]&mask(n)[idx]
        conflicting=legal&endpoint&((abs(ha["depth"]-m["depth"][idx])>.03)|(abs(hb["depth"]-n["depth"][idx])>.03))
        compare_correspondence.append(dict(frame=a.frame,layer=name,input_rays=len(sample),endpoint_legal=int(endpoint.sum()),
            independent_legal=int(legal.sum()),ambiguity=int(((ha["status"]==9)|(hb["status"]==9)).sum()),
            both_legal=int((endpoint&legal).sum()),changed_prediction_gt_30mm=int(conflicting.sum()),
            no_first_surface_certificate=True))
    write(a.output/"structure_loss.csv",stages)
    write(a.output/"correspondence.csv",compare_correspondence)
    # Compact custody of every common ray at 8 m and its actual selection decision.
    np.savez_compressed(a.output/"physical_beams.npz",ids=ids[shared],source=points.astype("f4"),
        coarse_a=ca0["point"].astype("f4"),coarse_b=cb0["point"].astype("f4"),
        fine_a=fa0["point"].astype("f4"),fine_b=fb0["point"].astype("f4"),
        depth_and_change=np.c_[ca0["depth"],cb0["depth"],fa0["depth"],fb0["depth"],delta,I0,I1].astype("f4"),selected=selected,group=groups)
    local=[];curves=[];strong=[]
    local_pool=voxel_ids(p,.10,ids[use8])
    for u in (-.10,.10):
        seed=offset(A,axis,u)
        same={k:s.query(v,o,z,seed,local_pool) for k,s in layers.items()}
        intersection=np.logical_and.reduce([mask(x) for x in same.values()])
        subset=local_pool[intersection]
        if len(subset)<30:continue
        for name,obj in layers.items():
            row=compress(same[name],intersection)
            for residual in ("POINT_PLANE","RAY"):
                for requery in (False,True):
                    begin=perf_counter()
                    d,H,kept,c0,c1,profile=solve(obj,v,o,z,p,seed,axis,subset,row,residual,requery)
                    local.append(dict(frame=a.frame,layer=name,perturbation_m=u,residual=residual,reassociated=int(requery),
                       common_start=len(subset),final_shift_m=d,remaining_error_m=abs(d+u),signed_error_m=d+u,initial_H=H,
                       kept_fraction=kept,shared_before=c0,shared_after=c1,elapsed_s=perf_counter()-begin))
                    if not requery:
                        for du,value in profile:
                            curves.append(dict(frame=a.frame,layer=name,seed_m=u,residual=residual,u_m=u+du,loss=value,common=len(subset)))
        for name,u_out,trans,rot,cnt in strong_controls(fitted,v,o,z,p,A,axis,
               [(float(r["u_m"]),pose(r)) for r in rows if r["kind"]=="LOCAL_CONDITION"],subset,u):
            strong.append(dict(frame=a.frame,method=name,weak_seed_m=u,weak_error_m=abs(u_out),
                               strong_lateral_m=trans,strong_rotation_deg=np.rad2deg(rot),legal_points=cnt))
    candidate=[]
    for r in rows:
        if r["kind"]!="INJECTED_H3_MODE":continue
        u=float(r["u_m"])
        candidate.append((abs(u),float(r["ndt_cost"]),r))
    closest=min(candidate,key=lambda row:row[0])
    best=min(candidate,key=lambda t:t[1])
    cls="COVERAGE_FAILURE" if closest[0]>.20 else ("NATIVE_MISORDER_PROXY" if best[0]>.20 else "NATIVE_RECOVERS_PROXY")
    ctrl=[dict(frame=a.frame,perturbation_m=1.9,candidates=len(candidate),closest_to_unperturbed_m=closest[0],
               native_selected_distance_to_unperturbed_m=best[0],native_proxy_class=cls,
               fine_comparison="NOT_RUN_NO_NATIVE_MISORDER" if cls!="NATIVE_MISORDER_PROXY" else "PAIR_MISORDER_MEASURED",
               deskew=deskew,alternate_kind=Brow["kind"],alternate_u_m=Brow["u_m"])]
    if cls=="NATIVE_MISORDER_PROXY":
        qa,qb=[fitted.query(v,o,z,pose(r),reference_id) for r in (closest[2],best[2])]
        use=np.flatnonzero(mask(qa)&mask(qb))
        if len(use):
            la,lb,g,leave,ok=scores(qa,qb,p[reference_id],use)
            ctrl[0]["fine_comparison"]=("FINE_RESTORES_PROXY" if la<lb else "FINE_PREFERS_NATIVE") if ok else "GEOMETRY_AMBIGUOUS"
    for name,out in (("loss",audit),("source",source),("range",distance),("matched",phys),("increment",incr),("exclusive",support),
                     ("selection",compare),("local",local),("curves",curves),("strong",strong),("candidate",ctrl),("runtime",runtime)):
        write(a.output/(name+".csv"),out)
    summary=dict(frame=a.frame,deskew=deskew,raw_rays=len(ids),raw_input_returns=len(raw),shared_audit_8m=len(shared),
       strict_all_levels_common_8m=int(common_all[use8].sum()),native_proxy_class=cls,positive_increment_35mm_8m=int(np.sum(I1>I0)),
       source_width="immutable valid-return index within this scan")
    (a.output/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("scan","maps","native","context","output"):p.add_argument(k,type=Path)
    p.add_argument("frame",type=int)
    evaluate(p.parse_args())
