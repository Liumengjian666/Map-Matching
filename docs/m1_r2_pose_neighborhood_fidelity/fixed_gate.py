#!/usr/bin/env python3
import csv
import json
import statistics
import sys

with open(sys.argv[1],newline="") as stream:
    rows=list(csv.DictReader(stream))
audit={f"ENWIDE_{i}" for i in (221,222,249,257,329,346,361,373,586,815,838,839)}
stats={}
def quantile(values,f):
    ordered=sorted(values)
    x=f*(len(ordered)-1)
    k=int(x)
    return ordered[k]+(x-k)*(ordered[min(k+1,len(ordered)-1)]-ordered[k])
for method in ("FULL","RANDOM","VOXEL","M1","R2_FIXED","R2_ADAPT"):
    arm=[r for r in rows if r["method"]==method and r["frame"] in audit]
    assert len(arm)==12,(method,len(arm))
    diff=[float(r["terminal_delta_m"]) for r in arm]
    n=sum(int(r["n"]) for r in arm)
    k=sum(int(r["k"]) for r in arm)
    stats[method]=dict(median_terminal_delta_m=statistics.median(diff),p95_terminal_delta_m=quantile(diff,.95),
                       maximum_terminal_delta_m=max(diff),converged=sum(int(r["converged"]) for r in arm),
                       total_n=n,total_k=k,actual_reduction=1-k/n)
base=stats["M1"]
qualifies=lambda s: s["converged"]>=base["converged"] and (
    s["median_terminal_delta_m"]<base["median_terminal_delta_m"] or
    s["p95_terminal_delta_m"]<base["p95_terminal_delta_m"])
qualified=[m for m in ("R2_FIXED","R2_ADAPT") if qualifies(stats[m])]
print(json.dumps(dict(gate="PASS" if qualified else "FAIL",qualified=qualified,statistics=stats),indent=2))
sys.exit(0 if qualified else 1)
