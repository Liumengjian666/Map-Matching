#!/usr/bin/env python3
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from analyze import data, read, packed, write, rmse


p=argparse.ArgumentParser()
p.add_argument("run",type=Path)
p.add_argument("t11",type=Path)
p.add_argument("out",type=Path)
a=p.parse_args()
results={}
for arm in ("P_IILABS","T10_IILABS"):
    folder=a.run/"runs"/arm
    rows, ns, pose, _, _=data(folder)
    source=(a.t11/"assets/west/reference.tsv").read_text().splitlines()
    ref={int(line.split()[0]):np.array(line.split()[2:],dtype=float).reshape(4,4) for line in source}
    error=np.array([p[:,3]-ref[i][:3,3] for i,p in zip(ns,pose)])
    run_time=np.array([float(x["total_s"])*1e3 for x in rows])
    truth=np.stack([ref[i][:3,:3] for i in ns])
    angle=np.rad2deg(np.arccos(np.clip((np.sum(pose[:,:,:3]*truth,axis=(1,2))-1)/2,-1,1)))
    results[arm]=dict(frames=len(rows),position_rmse_m=rmse(np.linalg.norm(error,axis=1)),
                      rotation_rmse_deg=rmse(angle),median_ms=np.median(run_time),p95_ms=np.quantile(run_time,.95))
for method,scope in (("P",a.run/"runs"),("T10",a.t11/"fusion_timing")):
    prior=(lambda b:scope/("P_FUSION"+("19" if b else "0"))) if method=="P" else (lambda b:scope/("1.9" if b else "0"))
    rows0,ns0,pose0,_,_=data(prior(False))
    rows1,ns1,pose1,_,_=data(prior(True))
    if not np.array_equal(ns0,ns1):raise ValueError("different paired sensor IDs")
    e=pose1[:,:,3]-pose0[:,:,3]
    results[method+"_FUSION"]=dict(frames=len(e),condition="historical paired +1.90 m injected, no independent GT",
                                  final_relative_map_x_m=float(e[-1,0]),final_relative_position_m=float(np.linalg.norm(e[-1])),
                                  final_relative_position_5frame_max_m=float(np.max(np.linalg.norm(e[-5:],axis=1))),
                                  actual_mode_updates=sum(int(x["submitted_switch"]) for x in read(prior(True)/"t5_events.csv")))
(a.out/"REGRESSION_RESULTS.json").write_text(json.dumps(results,indent=2)+"\n")
print(json.dumps(results,indent=2))
