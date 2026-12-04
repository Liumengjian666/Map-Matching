"""One fixed-seed permutation fixes the raster-order shortlist confound."""
import argparse
import json
from pathlib import Path
import os
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation
from fixture import records,write


def run(a):
    rows=[]
    for result in a.profiles:
        for d in sorted(result.glob("f*")):
            if not (d/"context.json").is_file():continue
            ctx=json.loads((d/"context.json").read_text())
            frame=ctx["frame"]
            prior=[r for r in records(d/"conditional.csv") if r["arm"]=="C0"]
            actual=a.old if frame in (0,1350,1370,1410) else a.test
            scan=actual/f"scan{frame}.pcd"
            path=d/"repair_cases.tsv"
            with path.open("w") as f:
                for arm in ("C5","C5S"):
                    for i,row in enumerate(prior):
                        print(f"{arm}:{i}",scan,arm,"-",*ctx["pose"],*ctx["axis"],row["u_m"],file=f)
            env=dict(os.environ,LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0",OMP_NUM_THREADS="1")
            cmd=subprocess.run([a.profile,a.map,path,"1"],env=env,capture_output=True,text=True,check=True)
            for line in cmd.stdout.splitlines():
                key,*rest=line.split();arm,i=key.split(":")
                val=np.array(rest,float)
                src=prior[int(i)]
                measured=val[13:19];base=np.array(json.loads(src["pose"]))
                dpos=np.linalg.norm(measured[:3]-base[:3])
                angle=np.rad2deg((Rotation.from_euler("XYZ",base[3:]).inv()*Rotation.from_euler("XYZ",measured[3:])).magnitude())
                rows.append(dict(frame=frame,arm=arm,u_m=src["u_m"],points=int(val[0]),strong_m=dpos,rotation_deg=angle,
                    pass_relative=dpos<=.02 and angle<=.2,kkt=val[2],point_selection_s=val[6],
                    matching_s=val[7]))
    write(a.output,rows)


if __name__=="__main__":
 p=argparse.ArgumentParser(description=__doc__)
 for name in ("profile","map","old","test","output"):p.add_argument(name,type=Path)
 p.add_argument("profiles",nargs="+",type=Path)
 run(p.parse_args())
