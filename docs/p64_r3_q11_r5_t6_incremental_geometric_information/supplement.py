"""Compare identical point-plane refinements against independent IILABS OptiTrack."""
import argparse
import hashlib
import sys
from pathlib import Path

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

from beam_surface import Surface, VALID
from collect import read, write
from solvers import exact_line, weights
from verify_theory import load_map

STAMP = "4d2cb85d45765292f3c101d5d3ad39630138c125bc6c6536201fe803d3d49ea1"


def query(surface, endpoints, axis):
    gap, key = surface.tree.query(endpoints, distance_upper_bound=.18)
    initial = np.flatnonzero(np.isfinite(gap))
    keys = key[initial]
    surface.fit(keys)
    normal = np.full(len(endpoints), np.nan)
    residual = np.full(len(endpoints), np.nan)
    for i,j in zip(initial,keys):
        if surface.valid[j]!=VALID:
            continue
        p,b,lo,hi,_,_=surface.fits[j]
        n=b[:,0]
        d=endpoints[i]-p
        q=d@b[:,1:]
        if np.any(q<lo+.008) or np.any(q>hi-.008) or abs(d@n)>.12:
            continue
        normal[i]=n@axis
        residual[i]=d@n
    return residual,normal


def experiment(mocap, q8, q9, map_manifest, destination):
    import json
    sys.path.insert(0,str(q9/"docs/p64_r2_q1_candidate_search"))
    from prepare_inputs import interpolate
    assert hashlib.sha256(mocap.read_bytes()).hexdigest()==STAMP
    manifest=json.loads(map_manifest.read_text())
    assert manifest["verdict"]=="DIFF_ONLY_PRIOR_MAP_PRODUCED_AND_SEALED"
    T_map_world=np.asarray(manifest["T_map_world"])
    T_base_lidar=np.asarray(manifest["T_base_lidar"])
    intervals={}
    for case in ("W1","W2","W3"):
        row=read(q8/"run/native"/case/"trajectory.csv")[35]
        intervals[case]=int(row["stamp_ns"])
    ts,track=[],[]
    with rosbag.Bag(str(mocap)) as bag:
        for _,m,_ in bag.read_messages(topics=["/natnet_ros/eve/pose"]):
            assert m.header.frame_id=="world"
            x,q=m.pose.position,m.pose.orientation
            ts.append(m.header.stamp.to_nsec())
            track.append([x.x,x.y,x.z,q.x,q.y,q.z,q.w])
            if ts[-1]>max(intervals.values()):
                break
    ts,track=np.asarray(ts,dtype=np.int64),np.asarray(track)
    rows=[]
    for case,stamp in intervals.items():
        robot=interpolate(ts,track,stamp,False)
        assert robot is not None
        ref=T_map_world @ robot @ T_base_lidar
        index=int(np.searchsorted(ts,stamp))
        pair=q9/"run/pairs"/case
        values=np.loadtxt(pair/"seed.tsv")
        anchor=values[:16].reshape(4,4)
        axis=values[16:]
        axis/=np.linalg.norm(axis)
        points=load_map(pair/"source.pcd")
        at=points@anchor[:3,:3].T+anchor[:3,3]
        surfaces={name:Surface(load_map(pair/f"{file}_target.pcd"),leaf,radius=.24)
                  for name,file,leaf in (("LOW015","low",.15),("DENSE055","dense",.055))}
        for injected in (0.,-.10,.10):
            xyz=at+injected*axis
            data={name:query(surface,xyz,axis) for name,surface in surfaces.items()}
            common=np.logical_and.reduce([np.isfinite(val[0]) for val in data.values()])
            assert common.sum()>=30
            w=weights(points[common])
            for name,surface in surfaces.items():
                r,J=[arr[common] for arr in data[name]]
                first=exact_line(r,J,w,.12)
                rq,Jq=query(surface,xyz[common]+first*axis,axis)
                good=np.isfinite(rq)
                u=first
                if good.sum()>=30 and w[good].sum()>=.65:
                    within=-first
                    u=first+within+exact_line(rq[good]+within*Jq[good],Jq[good],w[good],.12)
                reference_error=anchor[:3,3]+(injected+u)*axis-ref[:3,3]
                initial_error=anchor[:3,3]+injected*axis-ref[:3,3]
                rref=Rotation.from_matrix(ref[:3,:3].T@anchor[:3,:3]).magnitude()
                rows.append(dict(case=case,prior="SEPARATE_DIFF_ACQUISITION",query="OMNI_MID360_Q9_EXPOSED",
                    stamp_ns=stamp,mocap_bracket_ns=int(ts[index]-ts[index-1]),
                    layer=name,controlled_seed_m=injected,common_points=int(common.sum()),
                    refreshed_points=int(good.sum()),step_m=u,
                    initial_weak_signed_m=float(initial_error@axis),final_weak_signed_m=float(reference_error@axis),
                    final_position_m=float(np.linalg.norm(reference_error)),rotation_deg=np.rad2deg(rref)))
    write(destination,rows)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for label in ("mocap","q8","q9","map_manifest","destination"):
        p.add_argument(label,type=Path)
    args=p.parse_args()
    experiment(**vars(args))
