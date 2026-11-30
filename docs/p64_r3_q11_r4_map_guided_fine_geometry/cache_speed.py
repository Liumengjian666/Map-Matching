"""Check the runtime effect of an exact KD-tree search bound."""
from pathlib import Path
import sys
from time import perf_counter

import numpy as np

from surface import Bank,read_pcd,write
from assets import R1


if __name__=="__main__":
    root=Path(sys.argv[1])
    bank=Bank(sorted((root/"tiles_refit").glob("*_035.npz")))
    receipt=[]
    for frame in (55,84):
        event=root/"refit/C"/f"r2_{frame}"
        cloud=read_pcd(R1/f"qualified/input100/scan_{frame:04d}.pcd")
        d=np.linalg.norm(cloud,axis=1)
        p=cloud[(d>.42)&(d<8)]
        poses=np.loadtxt(event/"slots.tsv")[:,4:].reshape(-1,4,4)
        variants={}
        for flag in (False,True):
            t=perf_counter()
            z=[bank.visible(p,T,bounded=flag) for T in poses]
            variants[flag]=(z,perf_counter()-t)
        keys=("hit","detail","tiles","targets","e","hm")
        assert all(np.array_equal(left[k],right[k]) for left,right in zip(variants[False][0],variants[True][0]) for k in keys)
        receipt.append(dict(stage="EXACT_KD_BOUND_EQUIVALENCE",frame=frame,slots=len(poses),
                            former_query_s=variants[False][1],bounded_query_s=variants[True][1],
                            compared_keys=";".join(keys),identical=True))
    write(root/"cache_speed.csv",receipt)
