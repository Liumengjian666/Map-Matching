"""Finalize a completed streamed corridor baseline and preserve valid-frame coverage."""

import argparse
from itertools import groupby
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from summarize_corridor import errors, rows, save


def finalize(root, assets, frames):
    data = rows(root/"track/trajectory.csv")
    if len(data) != frames or any(int(row["frame"]) != i for i,row in enumerate(data)):
        raise ValueError("incomplete full-stream trajectory")
    t = np.array([int(x["stamp_ns"]) for x in data], dtype=np.int64)
    if not np.all(np.diff(t)>0):
        raise ValueError("non-monotone scan timestamps")
    xyz = np.array([[float(x[f"state{i}3"]) for i in range(3)] for x in data])
    orient = Rotation.from_matrix(np.array([
        [float(x[f"state{i}{j}"]) for i in range(3) for j in range(3)]
        for x in data]).reshape(-1,3,3))
    updates = np.array([int(x["updates"]) for x in data])
    support = np.array([int(x["supported"]) for x in data])
    elapsed = np.array([float(x["total_s"]) for x in data])
    refs = []
    for name in ("official","paloc"):
        r = np.loadtxt(assets/f"{name}_corridor_day.txt")
        refs.append(dict(reference=name,
                         status="AS_PUBLISHED_UNVERIFIED_ORIGIN_NO_ALIGNMENT",
                         **errors(t*1e-9,xyz,orient,r)))
    save(root/"REFERENCE_RESIDUALS.csv", refs)
    intervals = []
    for _, seq in groupby(enumerate(np.flatnonzero(support==0)),lambda q:q[1]-q[0]):
        indices = [i for _,i in seq]
        start,end = indices[0],indices[-1]
        intervals.append(dict(start_frame=int(start),end_frame=int(end),samples=len(indices),
                              duration_between_samples_s=(int(t[end])-int(t[start]))*1e-9))
    result = dict(frames=frames, duration_s=(int(t[-1])-int(t[0]))*1e-9,
                  reported_converged=sum(int(x["converged"]) for x in data),
                  zero_associations=int((support==0).sum()),zero_association_intervals=intervals,
                  single_map_update_frames=int((updates==1).sum()),
                  max_map_updates_per_scan=int(updates.max()),mean_s=float(elapsed.mean()),
                  p95_s=float(np.percentile(elapsed,95)),max_s=float(elapsed.max()))
    (root/"FULL_STREAM_SUMMARY.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("assets",type=Path)
    p.add_argument("frames",type=int)
    a=p.parse_args()
    finalize(a.root,a.assets,a.frames)
