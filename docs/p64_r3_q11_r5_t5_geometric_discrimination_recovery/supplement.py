"""Export matched-radius, full-motion, and event-cache diagnostics."""
import csv
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

run,d=map(Path,sys.argv[1:])
def read(f):
    with f.open() as src:return list(csv.DictReader(src))
def write(name,rs):
    if not rs:return
    with (d/name).open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rs[0]),lineterminator="\n")
        w.writeheader();w.writerows(rs)
def pose(rows):
    return np.array([[[float(r[f"state{i}{j}"]) for j in range(4)] for i in range(4)] for r in rows])
variants=[dict(**r,plane_radius_m=.24,max_neighbors="ALL_WITHIN_RADIUS")
          for f in sorted((run/"matched_radius").glob("*_multires.csv")) for r in read(f)]
write("MATCHED_RADIUS_GEOMETRY_RESULTS.csv",variants)
control=[]
for arm in "ABCDEFG":
    old=read(run/"replays"/"deskew_raw"/"STATE_0"/arm/"trajectory.csv")
    new=read(run/"replays"/"deskew"/"STATE_0"/arm/"trajectory.csv")
    if [r["stamp_ns"] for r in old]!=[r["stamp_ns"] for r in new]:raise ValueError(arm)
    a,b=pose(old),pose(new)
    delta=b[:,:3,3]-a[:,:3,3]
    angle=Rotation.from_matrix(np.transpose(a[:,:3,:3],(0,2,1))@b[:,:3,:3]).magnitude()*180/np.pi
    control.append(dict(arm=arm,scans=len(new),map_updates=sum(int(q["updates"]) for q in new),
                        raw_vs_deskew_x_rms_m=np.sqrt(np.mean(delta[:,0]**2)),
                        raw_vs_deskew_yz_rms_m=np.sqrt(np.mean((delta[:,1:]**2).sum(1))),
                        raw_vs_deskew_rotation_rms_deg=np.sqrt(np.mean(angle**2)),
                        relative_only=True))
write("DESKEW_CAUSAL_COMPARISON.csv",control)
timing=[]
for label in ("STATE_1.9","OPTIMIZER_1.9"):
    p=run/"replays"/"dev1347"/label/"F"
    q=run/"cache_replay"/label/"F"
    if not (q/"receipt.json").is_file():continue
    x,y=(read(i/"t5_events.csv") for i in (p,q))
    before=next(row for row in x if row["frame"]=="12")
    after=next(row for row in y if row["frame"]=="12")
    difference=np.max(abs(pose(read(p/"trajectory.csv"))-pose(read(q/"trajectory.csv"))))
    timing.append(dict(protocol=label,event=12,original_geometry_s=before["geom_s"],cache_geometry_s=after["geom_s"],
                       candidate_modes=after["modes"],max_pose_element_difference=difference,
                       identical_submissions=all(a["submitted_pose"]==b["submitted_pose"] for a,b in zip(x,y)),
                       qualification="ENGINEERING_REPLAY_SHARED_MACHINE"))
write("CACHE_EQUIVALENCE_AND_RUNTIME.csv",timing)
