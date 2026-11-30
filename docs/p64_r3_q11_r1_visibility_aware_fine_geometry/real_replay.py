"""Independent candidates and measured ray provenance on archived public LiDAR."""
import argparse
import json
import resource
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree

from inherited import (HERE, CONFIG, PARENT, Q10, R1, read_pcd, rows, pcd,
                       write, matrix, vector, transform, blocks, voxel, quota_random)
from inherited import Case, public_cases, digest
from core import Native, bounded_search, delta, protected
from run import axes, geometry_pairs
from geometry import Geometry, variants
from ray_model import PointMap, Prediction, State, classify, costs, log_block_support


def heldout(raw_dir, library, cfg, output):
    rows_ = rows(R1/"qualified/replay_full/b/trajectory.csv")
    w = R1/"full_map/products"
    for f in CONFIG["heldout_hilti_frames"]:
        name=f"Hilti_{f}"
        raw = np.load(raw_dir/f"{name}.npz")
        rows_pose = rows_[f]
        pose = np.array([[float(rows_pose[f"pred{i}{j}"]) for j in range(4)] for i in range(4)])
        thin = np.flatnonzero(raw["raw_range_m"] <= 8.)
        xyz = raw["end"][thin]
        _, ids = np.unique(np.floor(xyz/.085),axis=0,return_index=True)
        id_raw=thin[np.sort(ids)]
        p=raw["end"][id_raw]
        file=output/f"{name}_source.pcd"
        pcd(file,p)
        # Score the original coordinates stored by PCD. Raw measured rays
        # and source IDs remain an immutable one-to-one join.
        p=read_pcd(file)
        case=Case(name,"TEMPORAL_HOLDOUT_NATIVE_PREDICTION",file,w/"map.pcd",w/"geometry_map.pcd",pose,None)
        geometry=local_map(case,p)
        n,valid=geometry_pairs(p,geometry,pose,cfg["geometry_correspondence_m"])
        if valid.sum()<6:
            yield case,np.empty((0,4,4)),np.array([],int),p,id_raw,(raw,geometry)
            continue
        from core import rows_at_source
        j=rows_at_source(p,n,pose,cfg["geometry_scale_m_per_rad"])*valid[:,None]
        _,S,weak=axes(j[valid],case,cfg["geometry_scale_m_per_rad"])
        native=Native(library,case.target,file)
        native.select(protected(j,S,blocks(p,cfg["spatial_block_m"]),len(p)//2))
        b=np.full(5,cfg["strong_bound_m_equivalent_per_coordinate"])
        def t(u,v):
            return pose@delta(weak*u+S@v,cfg["geometry_scale_m_per_rad"])
        v,_,_=bounded_search(lambda x:-native.score(t(0.,x))[0],np.zeros(5),(-b,b),cfg["strong_steps_m_equivalent"])
        poses=[]; ids_valid=[]
        for i,u in enumerate(cfg["weak_offsets_m_equivalent"]):
            v1,_,_=bounded_search(lambda x:-native.score(t(u,x))[0],v,(-b,b),[.02])
            candidate=t(u,v1)
            _,support=native.score(candidate)
            if support>=max(12,int(.2*(len(p)//2))):
                poses.append(candidate)
                ids_valid.append(i)
        native.close()
        yield case,np.array(poses),np.asarray(ids_valid),p,id_raw,(raw,geometry)


def local_map(case,p):
    cloud=read_pcd(case.fine_map)
    center=transform(p,case.origin)
    margin=1.6+np.linalg.norm(p,axis=1).max()*.12
    mask=((cloud>=center.min(0)-margin)&(cloud<=center.max(0)+margin)).all(1)
    return Geometry(cloud[mask])


def relative_beams(case,source,raw_dir):
    if case.name.startswith("Hilti"):
        raw = np.load(raw_dir/f"{case.name}.npz")
        d, idx=cKDTree(raw["end"]).query(source)
        select=d<=.04
        return select,raw["origin"][idx],raw["direction"][idx],raw["raw_range_m"][idx],raw["timestamp_ns"][idx],d,"RAW_TIME_ROTATION_DESKEW"
    # Frozen W scans are centroid-filtered by Q11. Recover only returns
    # that can be spatially associated to a prepared public Mid-360 scan.
    name=case.name.split("_")[0]
    p = read_pcd(Path("/home/jian/p64_r3_q3_ws/run")/name/"scan_35.pcd")
    d, idx=cKDTree(p).query(source)
    z=np.linalg.norm(p[idx],axis=1)
    valid=(d<=.04)&(z>=.4)&(z<=8.)
    return valid,np.zeros_like(source),p[idx]/np.maximum(z[:,None],1e-9),z,np.zeros(len(z),np.int64),d,"PREPARED_RETURN_NO_POINT_TIME"


def run_case(case, pose, candidate_ids, source, beams, geometry, cfg, out, tabs):
    start=perf_counter()
    key=case.name
    if not len(candidate_ids):
        tabs["CANDIDATE_RANKING_BLIND"].append(dict(case=key,arm="V2",status="NO_QUALIFIED_H1"))
        tabs["PHYSICAL_FINE_STRUCTURE_EVIDENCE"].append(dict(case=key,scope=case.category,status="NO_QUALIFIED_H1"))
        return
    valid,o,d,z,timeid,join_dist,provenance = beams
    ids=np.flatnonzero(valid)
    if not len(ids):
        tabs["PHYSICAL_FINE_STRUCTURE_EVIDENCE"].append(dict(case=key,scope=case.category,status="NO_MEASURED_BEAMS"))
        return
    source_desc=Geometry(source).describe(np.arange(len(source)))
    bundle=variants(source,source_desc,geometry,pose,case.origin,cfg["geometry_correspondence_m"])
    field=PointMap(geometry.xyz)
    fit_time=perf_counter()
    occ=[]; dif=[]; output={"V2":[],"V3":[],"V5":[]}
    for i,t in enumerate(pose):
        obs=field.cast(transform(o[ids],t),d[ids]@t[:3,:3].T,z[ids])
        # A point-only prior can suggest an occupied first patch. It has no
        # certified ray prefix and the analytic-hole audit showed false hits.
        measured_states,gap=classify(z[ids],obs,False)
        proposed,_=classify(z[ids],obs,True)
        masked=Prediction(obs.depth,obs.sigma,obs.stable,obs.feature,obs.covered)
        known, val=costs(z[ids],masked,measured_states,bundle["residual"][i,ids],bundle["masks"]["F2"][i,ids])
        for arm in output:
            output[arm].append(val[arm])
        occ.append(measured_states)
        dif.append(gap)
        tabs["RAY_VISIBILITY_VALIDATION"].append(dict(case=key,index=candidate_ids[i],input_ids=len(source),
                recovered_rays=len(ids),source_ray=provenance,join_p95_m=np.percentile(join_dist[ids],95),
                ray_preceding_conflict_proposals=int((proposed==State.CONFLICT).sum()),
                unknown=int((measured_states==State.UNKNOWN).sum())+len(source)-len(ids),
                matches=int((measured_states==State.MATCH).sum()),conflict_confirmed=int((measured_states==State.CONFLICT).sum()),
                occluded=int((measured_states==State.OCCLUDED).sum())))
    rays=np.stack(occ)
    joint=(rays==State.MATCH)|(rays==State.CONFLICT)
    prior_fine=bundle["masks"]["F2"][:,ids].any(0)
    source_active=source_desc["fine"][ids] | prior_fine
    signatures=np.stack(output["V2"])
    selections={"ALL":np.ones(len(ids),bool)}
    # Fixed nominal sensitivity from the same Q11 point-plane rows at T0.
    target_norm, v=geometry_pairs(source[ids],geometry,case.origin,cfg["geometry_correspondence_m"])
    from core import rows_at_source
    J=rows_at_source(source[ids],target_norm,case.origin,cfg["geometry_scale_m_per_rad"])*v[:,None]
    _,_,w=axes(J[v],case,cfg["geometry_scale_m_per_rad"])
    sensitivity=(J@w)**2
    basis=np.flatnonzero(source_active)
    half=len(basis)//2
    if half:
        choices={ "VOXEL":basis[voxel(source[ids][basis],half)],
                  "WEAK":basis[np.argsort(-sensitivity[basis],kind="stable")[:half]] }
        choices["EQUAL_SPATIAL_RANDOM"]=basis[quota_random(blocks(source[ids][basis],.75),
                    np.searchsorted(basis,choices["WEAK"]),np.random.default_rng(cfg["random_seed"]))]
        for name, chosen in choices.items():
            selections[name]=np.isin(np.arange(len(ids)),chosen)
    arms=[("V2",joint&source_active,signatures),("V3",joint,np.stack(output["V3"])),
          ("V5",joint&source_active,np.stack(output["V5"]))]
    for a,sub in selections.items():
        if a!="ALL":
            arms.append((a,joint & source_active & sub,signatures))
    for arm,mask, cost in arms:
        score,wins,top,paired=log_block_support(source[ids],mask,cost,candidate_ids)
        order=sorted(range(len(pose)),key=lambda i:(-wins[i],score[i],candidate_ids[i]))
        if arm=="V2":
            tabs["PAIRWISE_VISIBILITY"].extend(dict(case=key,arm=arm,**r) for r in paired)
        for rank,i in enumerate(order,1):
            tabs["CANDIDATE_RANKING_BLIND"].append(dict(case=key,scope=case.category,arm=arm,
                index=candidate_ids[i],rank=rank,pose=vector(pose[i]),score=score[i],wins=wins[i],
                comparable_observations=mask[i].sum(),selected=top==i,
                status="AMBIGUOUS" if top is None else "SELECTED"))
        if arm in selections or arm=="V2":
            tabs["REDUNDANCY_ABLATION"].append(dict(case=key,arm=arm,actual_points=int(mask.any(0).sum()),
                             input_subset_points=len(ids) if arm=="V2" else int(selections[arm].sum()),
                             support_blocks=len(np.unique(blocks(source[ids],.75)[mask.any(0)])),
                             status="AMBIGUOUS" if top is None else "SELECTED",chosen="" if top is None else candidate_ids[top]))
    shared=bundle["masks"]["FULL"].all(0)
    if shared.sum()>=12:
        ps=np.minimum(bundle["residual"][:,shared]**2,.12**2).mean(1)
        for rank,i in enumerate(np.argsort(ps,kind="stable"),1):
            tabs["CANDIDATE_RANKING_BLIND"].append(dict(case=key,scope=case.category,arm="V4",index=candidate_ids[i],
                rank=rank,pose=vector(pose[i]),score=ps[i],selected=rank==1,status="POINT_PLANE_BASELINE",
                comparable_observations=int(shared.sum())))
    depth_differences=np.stack(dif)
    finite=np.isfinite(depth_differences)
    wider=np.max(np.where(finite,depth_differences,-np.inf),axis=0)-np.min(np.where(finite,depth_differences,np.inf),axis=0)
    tabs["PHYSICAL_FINE_STRUCTURE_EVIDENCE"].append(dict(case=key,scope=case.category,source_points=len(source),
        verified_return_ids=len(ids),matched_source_fine_at_some_candidate=int(prior_fine.sum()),
        frozen_target_structure_intersection=int(bundle["masks"]["F2"][:,ids].all(0).sum()),
        finite_disagreement_rays=int(((finite.sum(0)>=2)&(wider>.06)).sum()),
        source_fine_proposals=int(source_active.sum()),status="PCA_PROPOSALS_PHYSICAL_CLASS_UNVERIFIED",
        confirmed_conflicts=0))
    if key in ("Hilti_55","Hilti_108","W1_-0.30"):
        vis=out/"vis"
        vis.mkdir(exist_ok=True)
        index=len(pose)//2
        for name in State:
            selected=ids[rays[index]==name]
            if len(selected):
                pcd(vis/f"{key}_{name.name.lower()}.pcd",transform(source[selected],pose[index]))
        pcd(vis/f"{key}_candidate_centers.pcd",pose[:,:3,3])
        obj=ids[source_active]
        if len(obj):
            pcd(vis/f"{key}_structure_proposals.pcd",transform(source[obj],pose[index]))
        np.savez_compressed(vis/f"{key}_beams.npz",id=ids,stamp=timeid[ids],origin=o[ids],direction=d[ids],
                            range=z[ids],indices=candidate_ids,state=rays,pose=pose)
    tabs["runtime_breakdown"].append(dict(case=key,stage="REAL_RANKING",total_s=perf_counter()-start,
                                         visibility_and_ranking_s=perf_counter()-fit_time,
                                         peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss))


def main(out, raw_dir, library):
    from collections import defaultdict
    out.mkdir(exist_ok=True,parents=True)
    cfg=dict(json.loads((HERE.parent/"p64_r3_q11_strong_subspace_fine_geometric_discrimination/protocol.json").read_text()))
    sealed=PARENT/"final"/"WEAK_SUBSPACE_HYPOTHESIS_GENERATION.csv"
    assert digest(sealed)==json.loads((PARENT/"final"/"seal.json").read_text())["tables"][sealed.name]
    frozen=rows(sealed)
    tabs=defaultdict(list)
    for case in public_cases(cfg):
        t=perf_counter()
        print(case.name,flush=True)
        data=[r for r in frozen if r["case"]==case.name and r["arm"]=="H1" and r["qualified"]=="True"]
        source=read_pcd(case.scan)
        poses=np.array([matrix(r["pose"]) for r in data])
        idx=np.array([int(r["index"]) for r in data])
        run_case(case,poses,idx,source,relative_beams(case,source,raw_dir),local_map(case,source),cfg,out,tabs)
        tabs["runtime_breakdown"].append(dict(case=case.name,stage="REAL_END_TO_END_REPLAY_WITH_CROP",total_s=perf_counter()-t))
    for case,poses,idx,p,id_raw,(raw,geometry) in heldout(raw_dir,library,cfg,out):
        print(case.name,flush=True)
        beams=(np.ones(len(p),bool),*(raw[k][id_raw] for k in ("origin","direction","raw_range_m","timestamp_ns")),
               np.zeros(len(p)),"RAW_TIME_ROTATION_DESKEW")
        run_case(case,poses,idx,p,beams,geometry,cfg,out,tabs)
    for name,data in tabs.items():
        write(out/f"{name}.csv",data)
    (out/"ranking.sha256").write_text(digest(out/"CANDIDATE_RANKING_BLIND.csv")+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("out",type=Path)
    parser.add_argument("raw",type=Path)
    parser.add_argument("library",type=lambda p:Path(p).resolve())
    a=parser.parse_args()
    main(a.out,a.raw,a.library)
