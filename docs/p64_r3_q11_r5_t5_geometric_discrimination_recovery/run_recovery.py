"""Causal same-state branching on actual LiDAR/IMU windows."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import os
from pathlib import Path
import subprocess
from time import perf_counter

def rows(path):
    if not path.is_file():return []
    with path.open() as f:return list(csv.DictReader(f))

p=argparse.ArgumentParser(description=__doc__)
for name in ("binary","window","target","tile","output"):
    p.add_argument(name,type=Path)
p.add_argument("--arms",default="ABCDEFG")
p.add_argument("--cases",nargs="+",default=["STATE:0","STATE:0.1","STATE:1.9"])
p.add_argument("--warmup",type=int,default=12)
p.add_argument("--jobs",type=int,default=4)
a=p.parse_args()
expected=sum(1 for _ in (a.window/"scans.tsv").open())
def run(item):
    arm,case=item
    typ,amount=case.split(":")
    dest=a.output/(typ+"_"+amount)/arm
    dest.parent.mkdir(parents=True,exist_ok=True)
    env=dict(os.environ, T3_FINE_TILE=str(a.tile.resolve()),OMP_NUM_THREADS="1",OPENBLAS_NUM_THREADS="1",
             LD_LIBRARY_PATH="/opt/ros/noetic/lib",LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0",
             T5_DELTA=amount,T5_WARMUP=str(a.warmup),T5_INJECTION=typ)
    with (dest.parent/(arm+".runner.log")).open("w") as f:
        start=perf_counter()
        child=subprocess.run([str(a.binary),str(a.window),str(a.target),str(dest),"T5_"+arm,"-1","8","S3",str(a.tile)],
                             env=env,stdout=f,stderr=subprocess.STDOUT)
        wall=perf_counter()-start
    traj=rows(dest/"trajectory.csv")
    if child.returncode or len(traj)!=expected or max(int(x["updates"]) for x in traj)>1:
        raise RuntimeError(f"incomplete {dest} ({child.returncode}/{len(traj)})")
    receipt=dict(arm=arm,kind=typ,perturbation_m=float(amount),scans=len(traj),expected=expected,
                 physical_updates=sum(int(x["updates"]) for x in traj),seconds=wall,warmup=a.warmup)
    (dest/"receipt.json").write_text(json.dumps(receipt,indent=2)+"\n")
    print(json.dumps(receipt),flush=True)
with ThreadPoolExecutor(a.jobs) as pool:
    list(pool.map(run,[(arm,case) for case in a.cases for arm in a.arms]))
