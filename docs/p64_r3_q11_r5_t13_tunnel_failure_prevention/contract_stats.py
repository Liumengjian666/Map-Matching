#!/usr/bin/env python3
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def pcd(path):
    raw=path.read_bytes()
    head,data=raw.split(b"DATA binary\n",1)
    fields=next(x.split()[1:] for x in head.splitlines() if x.startswith(b"FIELDS "))
    return np.frombuffer(data,"<f4").reshape(-1,len(fields))


def map_quality(folder,axis):
    norm=pcd(folder/"normals.pcd")
    xyz=norm[:,:3]
    facts={"points":len(xyz),"good_frozen_normals":int((norm[:,3]>=.5).sum()),
           "hashes":{n:hashlib.sha256((folder/n).read_bytes()).hexdigest() for n in ("map.pcd","normals.pcd")},
           "prior_axis_span_m":float(np.ptp(xyz@axis))}
    tree=cKDTree(xyz)
    totals=[0,0,0]
    ratio=[]
    for p in np.array_split(xyz,32):
        for k in tree.query_ball_point(p,.36):
            if len(k)<7:
                totals[0]+=1
                continue
            h=xyz[k].astype(float)
            h-=h.mean(axis=0)
            pair=np.linalg.eigvalsh(h.T@h/len(h))
            value=pair[0]/pair[1] if pair[1]>0 else np.inf
            if np.isfinite(value):ratio.append(value)
            totals[1 if value>.15 else 2]+=1
    facts.update(neighbors_lt7=totals[0],rough_ratio_over_threshold=totals[1],recomputed_accepted=totals[2],
                 rough_ratio_median=float(np.median(ratio)))
    return facts


def main():
    parse=argparse.ArgumentParser()
    parse.add_argument("t12",type=Path)
    args=parse.parse_args()
    b=args.t12
    d=json.loads((b/"enwide_contract/survey_fit.json").read_text())
    r=np.asarray(d["r_Gs_M"])
    axis=r.T@np.asarray(d["axis_Gs"])
    imu=np.loadtxt(b/"enwide_full_input_v2/imu.tsv")
    stamps=np.array([int(x.split()[0]) for x in (b/"enwide_full_input_v2/scans.tsv").read_text().splitlines()])/1e9
    def timing(i):
        within=imu[(imu[:,0]*1e-9>stamps[i-1])&(imu[:,0]*1e-9<=stamps[i])]
        return {"frame":i,"time_s":float(stamps[i]-stamps[0]),"gap_ms":float((stamps[i]-stamps[i-1])*1e3),
                "imu_count":len(within),"max_acc_mps2":float(max(np.linalg.norm(within[:,1:4],axis=1))) if len(within) else None}
    topics=[timing(i) for i in (220,221,222,223,224,249,257,258)]
    stationary=imu[(imu[:,0]*1e-9<stamps[0]+.5)]
    result={"map_axis":axis.tolist(),"survey_up_in_map_conditionally":r[2].tolist(),
            "aux":map_quality(b/"enwide_survey_aided/target",axis),
            "raw":map_quality(b/"enwide_full_target",axis),"timing":topics,
            "input_initial_0p5s_mean_acc_imu":stationary[:,1:4].mean(0).tolist(),
            "input_median_acc_mps2":float(np.median(np.linalg.norm(imu[:,1:4],axis=1))),
            "input_median_gyro_rps":float(np.median(np.linalg.norm(imu[:,4:],axis=1)))}
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    main()
