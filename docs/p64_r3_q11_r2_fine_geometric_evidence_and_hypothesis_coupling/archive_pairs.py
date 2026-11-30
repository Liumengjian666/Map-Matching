"""Archive representative correspondence witnesses for all tested frames."""
import argparse
from pathlib import Path
import csv

import numpy as np
from fine import PRIOR, pcd, read_pcd, rows, write


def collect(root,out):
    folders=[]
    folders.extend(("FIXED",p.name,p) for p in sorted((root/"fixed").iterdir()) if p.is_dir())
    for key,case in (("causal","Hilti"),("W1","IILABS_W1")):
        d=root/f"{key}_R2_FINE"
        folders.extend(("CAUSAL",f"{case}_{p.name[3:]}",p) for p in sorted(d.glob("r2_*")) if p.is_dir())
    data=[]
    for scope,case,folder in folders:
        if not (folder/"fine_ranking.csv").is_file():
            continue
        rank=next(r for r in rows(folder/"fine_ranking.csv") if r["arm"]=="FULL" and r["rank"]=="1")
        evidence=[r for r in rows(folder/"correspondences.csv") if r["index"]==rank["index"] and r["inlier"]=="1"]
        for r in evidence:
            o=dict(scope=scope,case=case,admitted=rank["selected"],**r)
            if not case.startswith("Hilti"):
                for k in ("px","py","pz","qx","qy","qz"):
                    o.pop(k)
            data.append(o)
        if case.startswith("Hilti") and scope=="CAUSAL" and evidence:
            for prefix,label in (("p","returns"),("q","map_structures")):
                vertices=np.array([[float(r[prefix+k]) for k in "xyz"] for r in evidence])
                pcd(out/f"{case}_{label}.pcd",vertices)
    write(out/"FINE_CORRESPONDENCES.csv",data)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    collect(a.root,a.out)
