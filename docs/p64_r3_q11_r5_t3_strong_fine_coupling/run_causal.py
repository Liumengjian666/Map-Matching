"""Replay genuine LiDAR/IMU in the inherited single-update localization runner."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
from time import perf_counter

from fixture import records


MODES={"A":"OFF","B":"R2_NATIVE","C":"T3_C","D":"T3_D","E":"T3_E","F":"T3_F","G":"T3_G","E_S":"T3_ES"}


def run(a,arm):
    out=a.output/arm
    out.parent.mkdir(parents=True,exist_ok=True)
    env=dict(os.environ,T3_FINE_TILE=str(a.tile.resolve()),LD_LIBRARY_PATH="/opt/ros/noetic/lib",
             LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0",OMP_NUM_THREADS="1",OPENBLAS_NUM_THREADS="1",R2_SEARCH_S="1.5")
    input=a.input.resolve()
    cmd=[a.binary,a.input,a.target,out,MODES[arm],"-1","8","S3",a.tile]
    t=perf_counter()
    with (a.output/(arm+".log")).open("w") as log:
        p=subprocess.run([str(x) for x in cmd],env=env,stdout=log,stderr=subprocess.STDOUT)
    rows=records(out/"trajectory.csv") if (out/"trajectory.csv").is_file() else []
    count=sum(1 for _ in (input/"scans.tsv").open())
    status=dict(arm=arm,scans=len(rows),expected=count,map_updates=sum(int(r["updates"]) for r in rows),
      largest_update_count=max((int(r["updates"]) for r in rows),default=0),
      exit=p.returncode,whole_runner_s=perf_counter()-t)
    if status["largest_update_count"]>1:raise RuntimeError("duplicate map submission")
    (a.output/f"{arm}.json").write_text(json.dumps(status,indent=2)+"\n")
    print(status,flush=True)
    if len(rows)!=count or p.returncode!=0:raise RuntimeError(f"arm {arm} incomplete")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("binary","input","target","tile","output"):
        p.add_argument(key,type=Path)
    p.add_argument("arms",nargs="+",choices=list(MODES))
    a=p.parse_args()
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(lambda arm:run(a,arm),a.arms))
