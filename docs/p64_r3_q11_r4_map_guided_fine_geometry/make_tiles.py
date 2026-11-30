"""Build bounded local raw-map tiles for three separated public Xiang/Exp18 regions."""
import argparse
from pathlib import Path

import numpy as np
from surface import cache_file,subsample

REGIONS={
 "platform_west":([108.042919,35.0172958,-.521002],1.20),
 "interior_landing":([113.0,35.6,1.20],1.25),
 "away_wall":([106.8,30.35,-.05],1.30)
}


def build(path,out):
    out.mkdir(parents=True,exist_ok=True)
    a=np.memmap(path,mode="r",dtype="<f4").reshape(-1,3)
    pieces={k:[] for k in REGIONS}
    for i in range(0,len(a),250000):
        z=a[i:i+250000]
        for key,(p,r) in REGIONS.items():
            val=z[(abs(z-p)<r).all(1)]
            if len(val):
                pieces[key].append(val)
    for key,(p,r) in REGIONS.items():
        if not pieces[key]:
            raise ValueError(key)
        cloud=np.concatenate(pieces[key]).astype(float)
        xyz=np.array(p)+np.array([-1.3,-1.7,.4])
        for scale,points in (("raw",cloud),("035",subsample(cloud,.035)),("070",subsample(cloud,.07))):
            if len(points)<90:continue
            cache_file(points,xyz,out/f"{key}_{scale}.npz")
        with (out/"crops.tsv").open("a") as f:
            print(key,*p,r,len(cloud),file=f)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("map",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    build(a.map,a.out)
