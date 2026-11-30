"""One coverage repair, centered at the same frozen surveyed landmark."""
from pathlib import Path
from shutil import copy2
import sys

import numpy as np

from surface import cache_file,subsample
from make_tiles import REGIONS

if __name__=="__main__":
    file,out,previous=map(Path,sys.argv[1:])
    out.mkdir(exist_ok=True,parents=True)
    for role in ("away_wall","interior_landing"):
        copy2(previous/f"{role}_035.npz",out/f"{role}_035.npz")
    center=np.array(REGIONS["platform_west"][0])
    p=np.memmap(file,mode="r",dtype="<f4").reshape(-1,3)
    boxes=[]
    for i in range(0,len(p),250000):
        a=p[i:i+250000]
        mask=(abs(a-center)<[2.2,2.2,1.65]).all(1)
        if mask.any():
            boxes.append(a[mask])
    cloud=subsample(np.concatenate(boxes).astype(float),.035)
    cache_file(cloud,center+[-1.3,-1.7,.4],out/"platform_west_expanded_035.npz")
