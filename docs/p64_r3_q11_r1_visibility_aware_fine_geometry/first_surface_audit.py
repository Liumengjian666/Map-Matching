"""Offline first-surface calibration at Hilti dense reference poses."""
import argparse
from pathlib import Path
import json
import sys

import numpy as np

from inherited import Q10, R1, CONFIG, rows, Case, transform, write
from real_replay import local_map
from ray_model import PointMap, classify, State

sys.path.insert(0,str(Q10/"docs/p64_r3_q10_a_r1_complete_hilti"))
from reference_checks import read_reference, poses, interpolate


def audit(raw_directory,out):
    t, r=read_reference(Q10/"run/assets/exp18_corridor_lower_gallery_2_imu.txt")
    p=poses(r)
    ext=np.array(json.loads((R1/"qualified/input_full/input_summary.json").read_text())["T_I_L"])
    tracks=rows(R1/"qualified/replay_full/b/trajectory.csv")
    results=[]
    for i in [55]+CONFIG["heldout_hilti_frames"]:
        name=f"Hilti_{i}"
        b=np.load(raw_directory/f"{name}.npz")
        time=int(tracks[i]["stamp_ns"])
        known=interpolate(t,p,time)
        if known is None:
            results.append(dict(case=name,scope="DENSE_REFERENCE_DIAGNOSTIC_ONLY",status="NO_REFERENCE_BRACKET"))
            continue
        z0=b["raw_range_m"]
        keep=np.flatnonzero(z0<=8.)
        _, sel=np.unique(np.floor(b["end"][keep]/.085),axis=0,return_index=True)
        ids=keep[np.sort(sel)]
        z=z0[ids]
        o, d=b["origin"][ids],b["direction"][ids]
        for label,pose in (("CAUSAL_INITIAL_PREDICTION", np.array([[float(tracks[i][f"pred{a}{c}"]) for c in range(4)] for a in range(4)])),
                           ("DENSE_REFERENCE_DIAGNOSTIC_ONLY",known@ext)):
            geo_path=R1/"full_map/products/geometry_map.pcd"
            case=Case(name,label,geo_path,geo_path,geo_path,pose,None)
            geo=local_map(case,b["end"][ids])
            p0=PointMap(geo.xyz).cast(transform(o,pose),d@pose[:3,:3].T,z)
            _, d0=classify(z,p0,False)
            proposed,_=classify(z,p0,True)
            valid=p0.stable
            results.append(dict(case=name,scope=label,status="ASSOCIATION_APPEARANCE_AUDIT",
                source_rays=len(z),stable_first_patch=int(valid.sum()),
                depth_abs_median_m=np.nanmedian(abs(d0[valid])) if valid.any() else "",
                depth_abs_p95_m=np.percentile(abs(d0[valid]),95) if valid.any() else "",
                matches=int((proposed==State.MATCH).sum()),occluded=int((proposed==State.OCCLUDED).sum()),
                candidate_conflict_proposals=int((proposed==State.CONFLICT).sum()),reference_access="POST_SEAL_NO_RANKING"))
    write(out,results)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("raw",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    audit(a.raw,a.out)
