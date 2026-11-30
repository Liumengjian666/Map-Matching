"""Check block selection, dense annular support and causal query aggregation."""
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree
from model import HERE,Map,extracted,subsample,read_pcd,write,rows,transform,pcd
from fine import features
from assets import R1
from match import run
from core import chart
from fixed_audit import scale_study


def check(root):
    out=root/"extras"
    out.mkdir(exist_ok=True)
    frozen=root/"fixed"
    from assets import public_cases
    import json
    cfg=json.loads((HERE.parent/"p64_r3_q11_strong_subspace_fine_geometric_discrimination/protocol.json").read_text())
    for case in public_cases(cfg):
        key=case.name[:2].lower() if case.name.startswith("W") else "hilti"
        folder=out/case.name
        folder.mkdir(exist_ok=True)
        for name in ("axis.tsv","pred.tsv","slots.tsv"):
            (folder/name).write_bytes((frozen/case.name/name).read_bytes())
        run(folder,case.scan,Map(root/f"{key}.npz"),arm="D6",audit=False,write_winner=False)
    scale_study(out)
    trace=rows(root/"hilti/H0/trajectory.csv")
    end=55
    def pose(i):
        return np.array([[float(trace[i][f"state{r}{c}"]) for c in range(4)] for r in range(4)])
    anchor=np.linalg.inv(pose(end))
    samples=[]
    past=[]
    for i in (end-2,end-1,end):
        p=read_pcd(R1/f"qualified/input_full/scan_{i:04d}.pcd")
        rad=np.linalg.norm(p,axis=1)
        p=p[(rad>.4)&(rad<7)]
        past.append(transform(p,anchor@pose(i)))
    for n in (1,3):
        p=subsample(np.concatenate(past[-n:]),.07)
        x,sec=extracted(p,np.zeros(3))
        y=p[x["accepted"]]
        if n==1:
            single=y
        close=int((cKDTree(y).query(single)[0]<=.045).sum()) if len(single) and len(y) else 0
        samples.append(dict(case="Hilti55",causal_scans=n,points=len(p),physical_proposals=len(y),
                            single_supported_within_45mm=close,describe_s=sec))
    write(out/"CAUSAL_OBSERVATION.csv", samples)


if __name__=="__main__":
    check(Path(sys.argv[1]))
