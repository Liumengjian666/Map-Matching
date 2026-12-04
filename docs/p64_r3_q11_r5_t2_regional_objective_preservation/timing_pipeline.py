"""Time actual work needed to construct and reuse a sparse native objective."""
import argparse
from pathlib import Path
from time import perf_counter

import numpy as np

from fixture import call,case_file,chart,pose,records,selection,write
from regional import basis,export,terms
from representatives import convex_support,packed


def run(a):
    rows={int(r["frame"]):r for r in records(a.trajectory)}
    output=[]
    for frame in a.frames:
        scan=a.scans/f"scan{frame}.pcd"
        folder=a.output/f"f{frame}"
        folder.mkdir(parents=True,exist_ok=True)
        initial=pose(rows[frame],"pred")
        path=folder/"initial.txt"
        case_file(path,[("INIT","N","-",initial)])
        start=perf_counter()
        full,wall=call(a,scan,path,"align")
        output.append(dict(frame=frame,arm="ONE_NATIVE_1M",candidate_count=1,map_and_process_wall_s=wall,
           primary_optimizer_s=full["INIT"][2],feature_s=0.,solver_s=0.,later_native_optimizer_s=0.,
           end_to_end_s=perf_counter()-start))
        start=perf_counter()
        coarse_initial,wall1=call(a,scan,path,"align",2.)
        coarse,points,load_s=export(a,scan,folder,"coarse",2.,.1)
        center=chart(coarse_initial["INIT"][4:16].reshape(3,4))
        axis=np.array([1.,0.,0.])
        weak=np.r_[axis,[0.,0.,0.]]
        offsets=(-.25,0.,.25)
        starts=[center+u*weak for u in offsets]
        common=perf_counter()-start
        t=perf_counter()
        # Six fixed coarse poses around the historical prediction and coarse result.
        # This timing trial is independent of the offline region truth diagnostics.
        L=basis(axis)
        samples=starts+[initial+u*weak for u in offsets]
        feature=np.column_stack([packed(*terms(coarse,x,points,L)[:4]) for x in samples])
        feature_time=perf_counter()-t
        t=perf_counter()
        ids,weights=convex_support(feature)
        name=selection(folder/"coarse_weights.txt",ids,len(points)*weights)
        solve_time=perf_counter()-t
        for label,engine,subset in (("COARSE_INIT_AND_THREE_FULL", "N","-"),
                                     ("COARSE_INIT_AND_THREE_WEIGHTED","W",name)):
            t=perf_counter()
            case_file(path,[(str(i),engine,subset,x) for i,x in enumerate(starts)])
            calls,wall2=call(a,scan,path,"align",2.)
            later=perf_counter()-t
            sparse=engine=="W"
            # The full arm can reuse the coarse match without exporting per-cell records.
            staging=common if sparse else wall1
            output.append(dict(frame=frame,arm=label,candidate_count=len(starts),map_and_process_wall_s=wall1+(load_s if sparse else 0)+wall2,
               primary_optimizer_s=coarse_initial["INIT"][2],feature_s=feature_time if sparse else 0.,
               solver_s=solve_time if sparse else 0.,later_native_optimizer_s=sum(r[2] for r in calls.values()),
               end_to_end_s=staging+later+(feature_time+solve_time if sparse else 0)))
    write(a.output/"PIPELINE_WALL_CLOCK.csv",output)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("probe","target","trajectory","scans","output"):
        p.add_argument(name,type=Path)
    p.add_argument("frames",nargs="+",type=int)
    run(p.parse_args())
