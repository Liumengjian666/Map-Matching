"""Pair opposite perturbations and find physical blocks dominating the fitted score."""
import argparse
import csv
from pathlib import Path
from collections import defaultdict

import numpy as np

p=argparse.ArgumentParser(description=__doc__)
p.add_argument("probe",type=Path);p.add_argument("output",type=Path)
a=p.parse_args()
rows=[]
def table(path):
    with path.open() as f:return list(csv.DictReader(f))
for file in sorted(a.probe.glob("*_local.csv")):
    data={(r["level"],r["selection"],r["seed"],np.sign(float(r["perturb_m"]))):r for r in table(file)}
    blocks=defaultdict(list)
    for r in table(file.with_name(file.name.replace("_local","_blocks"))):
        blocks[(r["level"],r["selection"],r["seed"],np.sign(float(r["perturb_m"])))].append(r)
    for k,first in data.items():
        if k[-1]>=0:continue
        other=k[:3]+(1,)
        second=data[other]
        n=float(first["signed_anchor_error_m"]);q=float(second["signed_anchor_error_m"])
        left=blocks[k];right=blocks[other]
        groups=[*left,*right]
        def active_mass(g):
            return sum(float(x["weight"]) for x in g)
        def amount(g,key):
            return float(sum(float(x[key]) for x in g))
        mag=sum(abs(float(x["gradient"])) for x in groups)
        top=sorted((abs(float(x["gradient"])) for x in groups),reverse=True)[:5]
        # Signed anchor displacement is relative to the native rough solution.
        rows.append(dict(frame=first["frame"],level=k[0],selection=k[1],seed=k[2],
                         left_final_m=n,right_final_m=q,bilateral_midpoint_m=(n+q)/2,
                         final_span_m=q-n,negative_gradient=first["gradient"],positive_gradient=second["gradient"],
                         negative_H_per_active_mass=amount(left,"curvature")/max(active_mass(left),1e-12),
                         positive_H_per_active_mass=amount(right,"curvature")/max(active_mass(right),1e-12),
                         gradient_share_top_five_blocks_percent=100*sum(top)/max(mag,1e-12),
                         negative_identity_changes=first["changed"],positive_identity_changes=second["changed"],
                         negative_active_before=first["active_before"],negative_active_after=first["active_after"],
                         positive_active_before=second["active_before"],positive_active_after=second["active_after"]))
with a.output.open("w",newline="") as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n");w.writeheader();w.writerows(rows)
