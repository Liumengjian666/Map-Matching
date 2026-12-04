"""Add voxel and three random controls at the actual exact-representative supports."""
import argparse
import json
from pathlib import Path

import numpy as np

from fixture import call,case_file,pose,records,rotation_delta,selection,write
from regional import SEEDS,basis,spatial_control
from selection import voxel_equal


def run(a):
    trajectory={int(r["frame"]):r for r in records(a.trajectory)}
    rows=[]
    for directory in a.regions:
        for context_file in sorted(directory.glob("f*/candidate_context.json")):
            case=context_file.parent
            c=json.loads(context_file.read_text())
            frame=int(c["frame"])
            points=np.loadtxt(case/"native.xyz")
            source=(a.heldout if frame>=2000 else a.development)/f"scan{frame}.pcd"
            axis=np.array(c["axis"])
            weak=np.r_[axis,[0.,0.,0.]]
            side=basis(axis)@np.array([.025,0.,0.,.035,0.])
            pred=pose(trajectory[frame],"pred")
            starts={"HISTORICAL":pred,"PLUS":pred+.25*weak+side,"MINUS":pred-.25*weak-side}
            arm_table=records(case/"REPRESENTATIVE_POINT_RESULTS.csv")
            arms={r["arm"]:int(r["points"]) for r in arm_table
                  if r["arm"] in ("W3_EXACT_COST_G_B_A","W4_EXACT_REGIONAL_COST_G_B_A","W5_EXACT_REGIONAL_6D")}
            job=[]
            counts=sorted(set(arms.values()))
            for count in counts:
                controls=[("VOXEL",voxel_equal(points,count)),
                          *((f"RANDOM_{seed}",spatial_control(points,count,seed)) for seed in SEEDS)]
                for label,ids in controls:
                    name=selection(case/f"exact_size_{count}_{label}.txt",ids,np.ones(len(ids)))
                    for origin,initial in starts.items():
                        job.append((f"{count}.{label}.{origin}","N",name,initial))
            options=case/"equal_support_cases.txt"
            case_file(options,job)
            outcomes,_=call(a,source,options,"align")
            previous=records(case/"NATIVE_REMATCH_RESULTS.csv")
            baseline={r["initial"]:np.array(json.loads(r["pose"])) for r in previous if r["arm"]=="W0_FULL"}
            for key,z in outcomes.items():
                count,label,origin=key.split(".")
                value=z[4:16].reshape(3,4)
                old=baseline[origin]
                delta=value[:,3]-old[:,3]
                weak_diff=delta@axis
                rows.append(dict(frame=frame,points=int(count),method=label,initial=origin,
                    primary_position_m=np.linalg.norm(delta),weak_difference_m=weak_diff,
                    strong_difference_m=np.linalg.norm(delta-weak_diff*axis),rot_difference_deg=rotation_delta(value,old),
                    converged=int(z[0]),seconds=z[2]))
            for r in previous:
                if r["arm"] not in arms:continue
                rows.append(dict(frame=frame,points=arms[r["arm"]],method=r["arm"],initial=r["initial"],
                    primary_position_m=r["native_translation_change_m"],weak_difference_m=r["weak_change_m"],
                    strong_difference_m=r["strong_translation_m"],rot_difference_deg=r["rotation_change_deg"],
                    converged=r["converged"],seconds=r["seconds"]))
    write(a.output,rows)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("probe","target","trajectory","development","heldout","output"):
        p.add_argument(name,type=Path)
    p.add_argument("regions",type=Path,nargs="+")
    run(p.parse_args())
