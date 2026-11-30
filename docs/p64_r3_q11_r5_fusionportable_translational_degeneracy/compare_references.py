"""Compare published TUM rows without fitting a spatial or temporal transform."""
import argparse
import csv
from decimal import Decimal
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

def load(path):
    raw = [line.split() for line in path.read_text().splitlines()
           if line.strip() and not line.lstrip().startswith("#")]
    if not raw or any(len(r) != 8 for r in raw):
        raise ValueError(f"{path}: expected timestamp + xyz + xyzw")
    ns = np.array([int(Decimal(r[0])*10**9) for r in raw], dtype=np.int64)
    poses = np.array([r[1:] for r in raw], dtype=np.float64)
    if not np.all(np.isfinite(poses)) or np.any(np.diff(ns) <= 0):
        raise ValueError(f"{path}: nonfinite or nonmonotonic trajectory")
    if np.max(abs(np.linalg.norm(poses[:, 3:],axis=1)-1)) > 1e-3:
        raise ValueError(f"{path}: non-unit quaternion")
    return ns, poses[:,:3], Rotation.from_quat(poses[:,3:])

def summarize(t):
    gap = np.diff(t) / 1e9
    return dict(rows=len(t), first_ns=int(t[0]), last_ns=int(t[-1]),
                duration_s=float((t[-1]-t[0])/1e9), median_interval_s=float(np.median(gap)))

def compare(official, paloc, dest):
    t, a, ra = load(official)
    u, b, rb = load(paloc)
    k = np.searchsorted(u, t).clip(1,len(u)-1)
    k -= (t-u[k-1] <= u[k]-t)
    good = np.flatnonzero((t >= u[0]) & (t <= u[-1]) & (abs(u[k]-t) <= 25_000_000))
    dest.mkdir(parents=True,exist_ok=True)
    j = k[good]
    delta = b[j]-a[good]
    rot = np.rad2deg((ra[good].inv()*rb[j]).magnitude())
    # Both relative transforms describe the as-published sensor origins.
    ti=t[good]
    window=np.searchsorted(ti,ti+1_000_000_000)
    valid=np.flatnonzero(window < len(ti))
    valid=valid[ti[window[valid]]-ti[valid] <= 1_150_000_000]
    ahead=window[valid]
    dto=ra[good[valid]].inv().apply(a[good[ahead]]-a[good[valid]])
    dtp=rb[j[valid]].inv().apply(b[j[ahead]]-b[j[valid]])
    rel_t = np.linalg.norm(dto-dtp,axis=1)
    dro=ra[good[valid]].inv()*ra[good[ahead]]
    drp=rb[j[valid]].inv()*rb[j[ahead]]
    rel_r=np.rad2deg((dro.inv()*drp).magnitude())
    deviation = np.linalg.norm(delta,axis=1)
    with (dest/"REFERENCE_TRAJECTORY_COMPARISON.csv").open("w") as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow(("official_ns","paloc_ns","signed_time_s","delta_map_x_as_published_m",
                    "delta_map_y_as_published_m","delta_map_z_as_published_m","position_difference_m","rotation_difference_deg"))
        w.writerows(zip(t[good],u[j],(u[j]-t[good])/1e9,*delta.T,deviation,rot))
    rmse=lambda v: float(np.sqrt(np.mean(v**2)))
    receipt={"scope":"AS_PUBLISHED_NO_ALIGNMENT_NO_PHYSICAL_ORIGIN_CERTIFICATION",
             "official":summarize(t),"paloc":summarize(u),"time_tolerance_ms":25,
             "matched":len(good),"median_abs_time_s":float(np.median(abs(u[j]-t[good]))/1e9),
             "position_rmse_m":rmse(deviation),"position_p95_m":float(np.percentile(deviation,95)),
             "position_max_m":float(max(deviation)),"rotation_rmse_deg":rmse(rot),
             "xyz_rmse_m":np.sqrt(np.mean(delta**2,axis=0)).tolist(),
             "relative_1s_pairs":len(valid),"relative_1s_position_difference_rmse_m":rmse(rel_t),
             "relative_1s_rotation_difference_rmse_deg":rmse(rel_r)}
    print(json.dumps(receipt,indent=2))
    return receipt

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("official",type=Path)
    p.add_argument("paloc",type=Path)
    p.add_argument("out",type=Path)
    args=p.parse_args()
    compare(args.official,args.paloc,args.out)
