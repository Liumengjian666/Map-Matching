"""Extract independent map tiles and data-derived candidate context."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from fixture import pose,records
from verify_theory import load_map

p=argparse.ArgumentParser(description=__doc__)
for name in ("raw_map","trajectory","visible","diagnostics","out"):p.add_argument(name,type=Path)
p.add_argument("frames",nargs="+",type=int)
a=p.parse_args()
a.out.mkdir(parents=True,exist_ok=True)
history={int(r["frame"]):r for r in records(a.trajectory)}
visible={int(r["frame"]):r for r in records(a.visible)}
requested=set(a.frames)
diag={}
with a.diagnostics.open() as f:
    for r in csv.DictReader(f):
        k=int(r["frame"])
        if k in requested:diag[k]=r
raw=load_map(a.raw_map)
for i in a.frames:
    x=pose(history[i],"ndt")
    nearest=min(visible.keys(),key=lambda k:abs(i-k))
    if abs(nearest-i)>10:raise ValueError(f"Missing prior visibility case near {i}")
    axis=np.array(json.loads(visible[nearest]["weak_map_axis"]))
    state=pose(history[i],"pred")
    prior=pose(history[i-1],"pred")
    dt=(int(history[i]["stamp_ns"])-int(history[i-1]["stamp_ns"]))*1e-9
    innovation=abs(axis@(x[:3]-state[:3]))
    radius=np.clip(.50+3*innovation+4*np.linalg.norm(state[:3]-prior[:3]),.50,2.0)
    P=np.fromstring(diag[i]["covariance_before"],sep=";").reshape(16,16)
    sigma=np.sqrt(max(0,axis@P[:3,:3]@axis))
    np.savetxt(a.out/f"context{i}.tsv",np.r_[x,axis,radius,sigma,dt][None,:])
    mask=(np.abs(raw-x[:3])<10.5).all(1)
    cloud=raw[mask].astype("<f4")
    for leaf in (0.,.10):
        if leaf:
            _,idx=np.unique(np.floor(cloud/leaf),axis=0,return_index=True)
            cloud=cloud[np.sort(idx)]
        with (a.out/f"tile{i}_{'RAW' if not leaf else '10CM'}.pcd").open("wb") as f:
            f.write(("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                     f"WIDTH {len(cloud)}\nHEIGHT 1\nPOINTS {len(cloud)}\nDATA binary\n").encode())
            cloud.tofile(f)
        print(i,leaf,len(cloud),flush=True)
