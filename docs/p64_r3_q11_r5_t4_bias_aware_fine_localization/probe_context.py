"""Use historical map geometry and poses to seed independent diagnostic frames."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

p=argparse.ArgumentParser(description=__doc__)
p.add_argument("trajectory",type=Path)
p.add_argument("visible",type=Path)
p.add_argument("output",type=Path)
p.add_argument("frames",nargs="+",type=int)
a=p.parse_args()
with a.trajectory.open() as f:
    poses={int(row["frame"]):row for row in csv.DictReader(f)}
with a.visible.open() as f:
    axes={int(row["frame"]):row for row in csv.DictReader(f)}
for frame in a.frames:
    row=poses[frame]
    m=np.array([[float(row[f"ndt{i}{j}"]) for j in range(4)] for i in range(4)])
    nearest=min(axes,key=lambda n:abs(n-frame))
    if abs(nearest-frame)>20:raise ValueError("weak-axis diagnostics not covered")
    axis=json.loads(axes[nearest]["weak_map_axis"])
    pose=np.r_[m[:3,3],Rotation.from_matrix(m[:3,:3]).as_euler("XYZ")]
    np.savetxt(a.output/f"{frame}.txt",np.r_[pose,axis][None,:])
