"""Blind point-plane estimates followed by an independent OptiTrack audit."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from localization import Surface, experiment, pose_matrix, query, robust_cost, valid, voxel_ids, weights
from verify_theory import load_map


REGIONS=("W1","W2","W3")
FRAMES=(16,24,35,44,52)
SEEDS=((0.,0.,0.),(-.10,0.,0.),(.10,0.,0.),(0.,.02,.20))
ROOT=Path("/home/jian")
Q8=ROOT/"p64_r3_q8_ws"
Q9=ROOT/"p64_r3_q9_ws"
Q3=ROOT/"p64_r3_q3_ws"
MAP_MANIFEST=ROOT/"rosbag/public_datasets/IILABS3D/nav_a_diff_omni_official_v1/gate2_048_diff_map_formal_01/MAP_MANIFEST.json"
EVENTS=Q8/"docs/p64_r3_q8_public_degenerate_fine_geometry/REAL_DEGENERATE_EVENT_MANIFEST.csv"
REF_HASH="4d2cb85d45765292f3c101d5d3ad39630138c125bc6c6536201fe803d3d49ea1"
BODY=lambda p:";".join(f"{v:.12g}" for v in np.asarray(p).ravel())


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def write(path,records):
    fields=list(dict.fromkeys(k for row in records for k in row))
    with path.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=fields,lineterminator="\n")
        w.writeheader()
        w.writerows(records)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dense_profile(surfaces, xyz, source, axis, seed, registered, out):
    cuts=np.linspace(-.30,.30,121)
    common=valid(registered[0][1])&valid(registered[1][1])
    ids=np.flatnonzero(common)
    w=weights(source[ids])
    curves=[]
    matches=[]
    for i,s in enumerate(surfaces):
        start=registered[i][1][ids]
        for u in cuts:
            q=query(s,xyz[ids]+u*axis,axis)
            ok=valid(q)
            keep=float(w[ok].sum())
            post=robust_cost(q[ok,0],w[ok]) if keep>=.65 else np.nan
            before=robust_cost(start[ok,0],w[ok]) if keep>=.65 else np.nan
            switches=float(np.mean(q[ok,9]!=start[ok,9])) if keep>=.65 else np.nan
            fixed=robust_cost(start[:,0]+u*start[:,1],w)
            curves.append(dict(layer=("COARSE","FINE")[i],seed_m=seed,offset_m=u,
                               fixed_cost=fixed,actual_cost=post,start_cost_same_ids=before,
                               common_support=keep,surface_switch_fraction=switches))
        selected=[r for r in curves if r["layer"]==("COARSE","FINE")[i] and np.isfinite(r["actual_cost"])]
        if not selected:
            continue
        u=min(selected,key=lambda r:r["actual_cost"])["offset_m"]
        q=query(s,xyz[ids]+u*axis,axis)
        ok=valid(q)
        pr=np.flatnonzero(ok)
        # Map representatives are original points; finite intersections are model estimates.
        for local in pr[np.linspace(0,len(pr)-1,min(900,len(pr)),dtype=int)]:
            k=ids[local]
            matches.append(dict(layer=("COARSE","FINE")[i],seed_m=seed,offset_m=u,id=int(k),source=BODY(xyz[k]+u*axis),
                                actual_map=BODY(s.p[int(q[local,9])]),plane_origin=BODY(q[local,6:9]),normal=BODY(q[local,3:6]),
                                r_m=q[local,0],J=q[local,1],roughness_m=q[local,2]))
    return curves,matches


def blind(out,regions,frames,repair=False):
    events={(r["case"],int(r["frame"])):r for r in rows(EVENTS)}
    for region in regions:
        print(region,"begin",flush=True)
        pair=Q9/"run/pairs"/region
        track=rows(Q8/"run/native"/region/"trajectory.csv")
        surfaces=[]
        begin=perf_counter()
        for file,size in (("low",.15),("dense",.055)):
            surfaces.append(Surface(load_map(pair/f"{file}_target.pcd"),size,radius=.24))
        index_elapsed=perf_counter()-begin
        for f in frames:
            rec=track[f]
            base=pose_matrix(rec)
            if f==35:
                x=np.loadtxt(pair/"seed.tsv")
                base=x[:16].reshape(4,4)
                axis=x[16:].copy()
                source=load_map(pair/"source.pcd")
            else:
                axis=np.fromstring(events[region,f]["physical_axis_world"],sep=";")
                source=load_map(Q3/"run"/region/f"scan_{f:02}.pcd")
                dist=np.linalg.norm(source,axis=1)
                source=source[voxel_ids(source,.055,np.flatnonzero((dist>.42)&(dist<=8.)))]
            if axis[np.argmax(abs(axis))]<0:
                axis*=-1
            axis/=np.linalg.norm(axis)
            data=[]
            details=[]
            curves=[]
            for perturb,lat,yaw in SEEDS:
                result,xyz,registered=experiment(surfaces,source,base,axis,perturb,lat,np.deg2rad(yaw),repair)
                lat_axis=np.cross([0.,0.,1.],axis)
                if np.linalg.norm(lat_axis)<.10:
                    lat_axis=np.cross([0.,1.,0.],axis)
                lat_axis/=np.linalg.norm(lat_axis)
                if not result:
                    continue
                for item in result:
                    out_pose=base.copy()
                    out_pose[:3,:3]=Rotation.from_rotvec([0.,0.,np.deg2rad(yaw)]).as_matrix()@base[:3,:3]
                    out_pose[:3,3]+=(perturb+item["step"])*axis+lat*lat_axis
                    data.append(dict(region=region,frame=f,stamp_ns=rec["stamp_ns"],block="DEVELOPMENT" if f==35 else "FIXED_NEW_FRAME",
                                     weak_seed_m=perturb,lateral_seed_m=lat,yaw_seed_deg=yaw,
                                     weak_axis=BODY(axis),base_pose=BODY(base),estimate=BODY(out_pose),
                                     physical_fraction=events[region,f]["f0"],ndt_ratio=events[region,f]["ndt_ratio"],
                                     map_index_build_s=index_elapsed,**item))
                if not repair and f==35 and region=="W3" and perturb in (-.10,.10) and lat==0.:
                    a,b=dense_profile(surfaces,xyz,source,axis,perturb,registered,out)
                    curves+=a
                    details+=b
            if curves:
                write(out/"W3_DENSE_OBJECTIVE_CURVES.csv",curves)
                write(out/"W3_REAL_SURFACE_CORRESPONDENCES.csv",details)
            if data:
                write(out/f"{region}_{f}_sealed.csv",data)
                (out/f"{region}_{f}.sha").write_text(digest(out/f"{region}_{f}_sealed.csv")+"\n")
                print(region,f,len(data),flush=True)


def assess(work,out,mocap,repair_work=None):
    import rosbag
    sys.path.insert(0,str(Q9/"docs/p64_r2_q1_candidate_search"))
    from prepare_inputs import interpolate
    assert digest(mocap)==REF_HASH
    manifest=json.loads(MAP_MANIFEST.read_text())
    assert manifest["verdict"]=="DIFF_ONLY_PRIOR_MAP_PRODUCED_AND_SEALED"
    transform=np.asarray(manifest["T_map_world"])
    lever=np.asarray(manifest["T_base_lidar"])
    trials={}
    for region in REGIONS:
        for f in FRAMES:
            path=work/f"{region}_{f}_sealed.csv"
            if path.exists():
                assert (work/f"{region}_{f}.sha").read_text().strip()==digest(path)
                trials[region,f]=rows(path)
                if repair_work is not None:
                    alt=repair_work/path.name
                    if alt.exists():
                        assert (repair_work/f"{region}_{f}.sha").read_text().strip()==digest(alt)
                        trials[region,f]+=rows(alt)
    times=[];obs=[]
    with rosbag.Bag(str(mocap)) as bag:
        for _,m,_ in bag.read_messages(topics=["/natnet_ros/eve/pose"]):
            assert m.header.frame_id=="world"
            x,q=m.pose.position,m.pose.orientation
            times.append(m.header.stamp.to_nsec())
            obs.append([x.x,x.y,x.z,q.x,q.y,q.z,q.w])
    times=np.asarray(times,dtype=np.int64)
    obs=np.asarray(obs)
    joined=[];cases=[]
    for region in REGIONS:
        for frame in FRAMES:
            key=region,frame
            if key not in trials:
                cases.append(dict(region=region,frame=frame,status="MISSING_MATCH_SUPPORT"))
                continue
            refkey=trials[key][0]
            stamp=int(refkey["stamp_ns"])
            base=np.fromstring(refkey["base_pose"],sep=";").reshape(4,4)
            w=np.fromstring(refkey["weak_axis"],sep=";")
            offset={t:interpolate(times,obs,stamp+t,False) for t in (0,-5_000_000,5_000_000)}
            if offset[0] is None:
                cases.append(dict(region=region,frame=frame,status="MOCAP_NO_BRACKET"))
                continue
            i=int(np.searchsorted(times, stamp))
            ref=transform@offset[0]@lever
            tests=[abs(w@((transform @ m @ lever)[:3,3]-ref[:3,3])) for m in offset.values() if m is not None]
            lever_test=.005*np.linalg.norm((ref[:3,:3].T@w)[:2])
            cases.append(dict(region=region,frame=frame,status="QUALIFIED",stamp_ns=stamp,block=refkey["block"],
                              physical_fraction=refkey["physical_fraction"],axis_map=refkey["weak_axis"],mocap_bracket_ns=int(times[i]-times[i-1]),
                              published_anchor=BODY(base),reference=BODY(ref),
                              reference_weak_from_anchor_m=float(w@(ref[:3,3]-base[:3,3])),
                              time_pm5ms_weak_m=max(tests),lever_xy_5mm_worst_weak_m=lever_test,
                              world_translation_5mm_worst_weak_m=.005))
            for r in trials[key]:
                p=np.fromstring(r["estimate"],sep=";").reshape(4,4)
                delta=p[:3,3]-ref[:3,3]
                weak=float(w@delta)
                r.update(weak_signed_m=weak,weak_abs_m=abs(weak),strong_m=np.linalg.norm(delta-weak*w),position_m=np.linalg.norm(delta),
                         attitude_deg=np.rad2deg(Rotation.from_matrix(ref[:3,:3].T@p[:3,:3]).magnitude()))
                joined.append(r)
    write(out/"INDEPENDENT_REFERENCE_MANIFEST.csv",cases)
    write(out/"INDEPENDENT_ACCURACY_RESULTS.csv",joined)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("action",choices=("fit","assess"))
    p.add_argument("work",type=Path)
    p.add_argument("--regions",nargs="+",default=REGIONS)
    p.add_argument("--frames",nargs="+",type=int,default=FRAMES)
    p.add_argument("--mocap",type=Path)
    p.add_argument("--out",type=Path)
    p.add_argument("--repair",action="store_true")
    p.add_argument("--repair-work",type=Path)
    a=p.parse_args()
    a.work.mkdir(parents=True,exist_ok=True)
    if a.action=="fit":
        blind(a.work,a.regions,a.frames,a.repair)
    else:
        assess(a.work,a.out,a.mocap,a.repair_work)
