"""Run the frozen R4 fine geometry on T2 candidate banks, offline."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from fixture import records,write
from guided import choose
from ndt_model import Grid
from surface import Bank,cache_file,subsample
from verify_theory import load_map


def matrix(chart):
    t=np.eye(4)
    t[:3,:3]=Rotation.from_euler("XYZ",chart[3:]).as_matrix()
    t[:3,3]=chart[:3]
    return t


def local_map(path, origin, radius):
    raw=load_map(path)
    result=[part[np.all(abs(part-origin)<=radius,axis=1)] for part in np.array_split(raw,64)]
    crop=np.concatenate(result)
    return crop[np.isfinite(crop).all(axis=1)]


def run(a):
    source=a.regional/f"f{a.frame}"
    context=json.loads((source/"candidate_context.json").read_text())
    center=np.array(context["center"])
    axis=np.array(context["axis"])
    weak=np.r_[axis,[0.,0.,0.]]
    anchor=matrix(center)
    points=np.loadtxt(source/"native.xyz")
    direct=Grid.load(source/"native.cells",1.)
    scan=a.scans/f"scan{a.frame}.pcd"
    raw=local_map(a.leica,center[:3],9.5)
    variants=[("M4_SPARSE",context["proposed_native_offsets"]),
              ("M4_GUARDED",context["guarded_native_offsets"]),
              ("NATIVE_MODES_DIAGNOSTIC",context["native_mode_offsets"])]
    report=[]
    for scale in (0.,.015,.035):
        t=perf_counter()
        a.output.mkdir(parents=True,exist_ok=True)
        tile=a.output/f"f{a.frame}_tile_{scale}.npz"
        derived=raw if scale==0 else subsample(raw,scale)
        cache_file(derived,center[:3],tile)
        cache_s=perf_counter()-t
        bank=Bank([tile])
        for label,offsets in variants:
            # Collapse adjacent raw slots using a frozen physical mode separation.
            ranked=sorted(set([0.]+offsets),key=lambda u:float(direct.eval(center+u*weak,points,0)[0].mean()))
            keep=[0.]
            for u in ranked:
                if all(abs(u-v)>=.49 for v in keep):
                    keep.append(u)
                if len(keep)>=3:
                    break
            points_in_slot=[center+u*weak for u in keep]
            event=a.output/f"f{a.frame}_{scale}_{label}"
            event.mkdir(exist_ok=True)
            np.savetxt(event/"pred.tsv",anchor)
            np.savetxt(event/"axis.tsv",np.r_[anchor[:3,:3].T@axis,[0.,0.,0.]])
            (event/"base.txt").write_text("0\n")
            table=np.array([[i,u,float(-direct.eval(x,points,0)[0].mean()),1,*matrix(x).ravel()]
                            for i,(u,x) in enumerate(zip(keep,points_in_slot))])
            np.savetxt(event/"slots.tsv",table)
            choose(event,scan,bank,enabled="D5",audit=True)
            summary=records(event/"summary.csv")[0]
            rows=records(event/"ranking.csv")
            for row in rows:
                if ("selected" not in row) or not row["pose"]:
                    continue
                i=int(row["index"])
                refined=np.array(row["pose"].split(";"),dtype=float).reshape(4,4)
                original=matrix(points_in_slot[i])
                shift=refined[:3,3]-original[:3,3]
                strong=shift-(shift@axis)*axis
                r=(Rotation.from_matrix(original[:3,:3]).inv()*Rotation.from_matrix(refined[:3,:3])).magnitude()
                refined_chart=np.r_[refined[:3,3],Rotation.from_matrix(refined[:3,:3]).as_euler("XYZ")]
                cost_before=float(direct.eval(points_in_slot[i],points,0)[0].mean())
                cost_after=float(direct.eval(refined_chart,points,0)[0].mean())
                admissible=abs(cost_after-cost_before)<=.005*abs(cost_before)
                report.append(dict(frame=a.frame,tiles_leaf_m=scale,map_crop_points=len(derived),
                     bank=label,model=row["model"],arm=row["arm"],slot=i,candidate_m=keep[i],
                     candidate_count=len(keep),score=row["score"],admitted_r4=row["selected"],
                     weak_update_m=shift@axis,strong_violation_m=np.linalg.norm(strong),
                     angle_change_deg=np.degrees(r),full_native_cost_before=cost_before,
                     full_native_cost_after=cost_after,coarse_change_pass=admissible,repeatable_structure_reference="UNAVAILABLE",
                     matched_rays=row["pairs"],blocks=row["blocks"],setup_s=cache_s,match_wall_s=summary["wall_s"],
                     online_submission="NONE_OFFLINE"))
    write(a.output/f"FINE_REFINEMENT_RESULTS_{a.frame}.csv",report)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("regional","leica","scans","output"):
        p.add_argument(name,type=Path)
    p.add_argument("frame",type=int)
    run(p.parse_args())
