"""Replay positive correspondence matching on the sealed Q11 candidate bank."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from fine import PRIOR, run, read_pcd, write, rows
from assets import public_cases, matrix
from core import transform
from run import digest

PARENT=Path("/home/jian/p64_r3_q11_ws/run/q11/final")


def watershed(u,reward):
    modes=[]
    for i in range(len(u)):
        j=i
        while True:
            best=j
            if j>0 and u[j]-u[j-1]<.051 and reward[j-1]>=reward[best]:
                best=j-1
            if j+1<len(u) and u[j+1]-u[j]<.051 and reward[j+1]>reward[best]:
                best=j+1
            if best==j:
                break
            j=best
        modes.append(j)
    return modes


def replay(out):
    out.mkdir(parents=True,exist_ok=False)
    cfg=json.loads((PRIOR/"protocol.json").read_text())
    seal=json.loads((PARENT/"seal.json").read_text())
    generation=PARENT/"WEAK_SUBSPACE_HYPOTHESIS_GENERATION.csv"
    assert digest(generation)==seal["tables"][generation.name]
    records=rows(generation)
    manifests={x["case"]:x for x in rows(PARENT/"DEGENERACY_EVENT_MANIFEST.csv")}
    reports=[]
    for c in public_cases(cfg):
        start=perf_counter()
        folder=out/c.name
        folder.mkdir()
        cand=[r for r in records if r["case"]==c.name and r["arm"]=="H1" and r["qualified"]=="True"]
        if not cand:
            reports.append(dict(case=c.name,status="NO_QUALIFIED_BANK"))
            continue
        u=np.array([float(r["u"]) for r in cand])
        score=[float(x["native_reward"]) for x in cand]
        modes=watershed(u,score)
        entries=[np.r_[m,float(x["u"]),float(x["native_reward"]),float(x["associated"]),matrix(x["pose"]).ravel()]
                 for m,x in zip(modes,cand)]
        np.savetxt(folder/"slots.tsv",entries,fmt="%.16g")
        np.savetxt(folder/"axis.tsv",np.fromstring(manifests[c.name]["axis_scaled"],sep=";"))
        run(folder,c.scan,c.fine_map,ablate=True)
        for r in rows(folder/"fine_summary.csv"):
            reports.append(dict(case=c.name,elapsed_s=perf_counter()-start,**r))
        print(c.name,reports[-1],flush=True)
    write(out/"fixed_summary.csv",reports)
    signatures={str(p.relative_to(out)):digest(p) for p in sorted(out.glob("*/fine_ranking.csv"))}
    (out/"seal.json").write_text(json.dumps(signatures,indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("out",type=Path)
    replay(p.parse_args().out)
