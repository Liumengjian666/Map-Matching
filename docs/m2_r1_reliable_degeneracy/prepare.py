#!/usr/bin/env python3
"""Generate frozen fixed-frame inputs. No independent reference enters the C++ fixture."""
from pathlib import Path
import csv
import sys

root=Path(sys.argv[1])
out=Path(sys.argv[2])
runs=root/"m1_r1_ws/run"
t11=root/"p64_r3_q11_r5_t11_ws/run"
t12=root/"p64_r3_q11_r5_t12_ws/run"
t13=root/"p64_r3_q11_r5_t13_ws/run"
fusion=root/"p64_r3_q11_r5_ws/run/t3_strong_fine/window_1347"
items=[]
def add(area,ids,source,track,maps):
    with track.open() as f:
        trajectory=list(csv.DictReader(f))
    scandata=(source/"scans.tsv").read_text().splitlines()
    for label,target in maps:
        for j in ids:
            stamp,name=scandata[j].split()
            row=trajectory[j]
            if int(stamp)!=int(row["stamp_ns"]):
                raise ValueError("fixture time mismatch")
            for voxel in ((.5,1.,2.) if area=="ENWIDE" and j in (199,223,244,586) else (1.,)):
                for stage,prefix in (("PRE","pred"),("POST","ndt")) if voxel==1. else (("PRE","pred"),):
                    pose=[row[f"{prefix}{r}{c}"] for r in range(4) for c in range(4)]
                    items.append((label,voxel,j,stage,[f"{area}_{j}",j,label,voxel,stage,
                        str(target/"map.pcd"),str(target/"normals.pcd"),str(source/name),*pose]))
add("ENWIDE",(181,192,199,221,223,244,249,586),t12/"enwide_full_input_v2",runs/"runs/M0_ENWIDE/trajectory.csv",
    (("raw",t12/"enwide_full_target"),("aux",t12/"enwide_survey_aided/target")))
for region, frames in {"west":(30,130,270),"east":(30,90),"turn":(30,90)}.items():
    add(region,frames,t11/"assets"/region/"full",runs/f"runs/M0_{region}/trajectory.csv",
        (("iilabs",t13/"iilabs_map"),))
add("FUSION",(3,12,21),fusion,runs/"runs/M0_FUSION/trajectory.csv",(("fusion",t13/"fusion_map"),))
out.write_text("\n".join(" ".join(map(str,args)) for _,_,_,_,args in sorted(items))+"\n")
