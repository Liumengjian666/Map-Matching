"""Mature multi-start NDT comparator with the same measured warm-search budget."""
import argparse
from pathlib import Path
from time import perf_counter

import numpy as np
from model import read_pcd,write,delta,rows
from core import Native

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("root",type=Path)
    parser.add_argument("out",type=Path)
    a=parser.parse_args()
    q=Path("/home/jian/p64_r3_q10_ws")
    library=Path("/home/jian/p64_r3_q11_ws/run/q11/native.so")
    m=q/"run/r1/full_map/products/map.pcd"
    arm=a.root/"hilti/H0"
    out=[]
    for f in (55,84):
        trace=rows(arm/"trajectory.csv")[f]
        pred=np.array([[float(trace[f"pred{i}{j}"]) for j in range(4)] for i in range(4)])
        w=np.loadtxt(arm/f"r2_{f}/axis.tsv")
        source=a.root/f"h3_{f:04d}.pcd"
        solver=Native(library,m,source)
        solver.select(np.arange(len(read_pcd(source))))
        start=perf_counter()
        for idx in sorted(range(-10,11),key=abs):
            p=pred@delta(w*.05*idx,5)
            z,it,converged=solver.fit(p)
            value,associated=solver.score(z)
            elapsed=perf_counter()-start
            out.append(dict(frame=f,arm="H3",weak_slot=.05*idx,native=value,associated=associated,iters=it,
                            seconds=elapsed,eligible=bool(elapsed<=1.5 and converged and associated>24),
                            pose=";".join(map(str,z.ravel()))))
            if elapsed>1.5:
                break
        solver.close()
    write(a.out,out)
