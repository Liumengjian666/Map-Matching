"""Freeze map samples and R5 pose/covariance inputs without fitting to references."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from verify_theory import load_map
from beam_surface import voxel_ids

p=argparse.ArgumentParser(description=__doc__)
for name in ("map","target","trajectory","visible","diagnostics","output"):p.add_argument(name,type=Path)
p.add_argument("frames",nargs="+",type=int)
a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=True)
need=set(a.frames)
def records(path,filter_frames=None):
    with path.open() as f:
        return {int(r["frame"]):r for r in csv.DictReader(f) if filter_frames is None or int(r["frame"]) in filter_frames}
tr=records(a.trajectory,need|{i-1 for i in need})
geo=records(a.visible)
cov=records(a.diagnostics,need)
def mat(row,tag):
    return np.array([[float(row[f"{tag}{i}{j}"]) for j in range(4)] for i in range(4)])
for frame in a.frames:
    row=tr[frame];T=mat(row,"ndt");pred=mat(row,"pred")
    axis=np.array(json.loads(geo[min(geo,key=lambda x:abs(x-frame))]["weak_map_axis"]))
    axis/=np.linalg.norm(axis)
    p_cov=np.fromstring(cov[frame]["covariance_before"],sep=";").reshape(16,16)
    speed=np.linalg.norm(pred[:3,3]-mat(tr[frame-1],"pred")[:3,3])
    radius=np.clip(.50+3*abs(axis@(T[:3,3]-pred[:3,3]))+4*speed,.50,2.)
    if not (a.output/f"context{frame}.tsv").exists():
        np.savetxt(a.output/f"context{frame}.tsv",
                   np.r_[T[:3,3],Rotation.from_matrix(T[:3,:3]).as_euler("XYZ"),axis,radius,np.sqrt(axis@p_cov[:3,:3]@axis)][None,:])
# Complete independent corridor footprint for 8 m, 15 m and map-coverage-limited runs.
q=load_map(a.map)
np.save(a.output/"RAW.npy",q)
for label,leaf in (("10CM",.10),("35MM",.035)):
    # A representative is a real map point. Global cells are de-duplicated across sorted chunks.
    groups=[group[voxel_ids(group,leaf)] for group in np.array_split(q,48)]
    if groups:
        reduced=np.concatenate(groups)
        np.save(a.output/(label+".npy"),reduced[voxel_ids(reduced,leaf)])
np.save(a.output/"TARGET.npy",load_map(a.target))
