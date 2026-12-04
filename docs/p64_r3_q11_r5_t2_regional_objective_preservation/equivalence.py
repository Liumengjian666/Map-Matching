"""Compare native and weighted scoring, scalar Hessian and actual optimizer traces."""
import argparse
from pathlib import Path

import numpy as np

from fixture import call, case_file, pose, records, selection, write


def verify(a):
    a.output.mkdir(parents=True,exist_ok=True)
    rows={int(row["frame"]):row for row in records(a.trajectory)}
    output=[]
    for frame in (0,1350,1410):
        scan=a.scans/f"scan{frame}.pcd"
        points=np.loadtxt(a.t1/("early" if frame<=1380 else "late")/f"f{frame}/base.xyz")
        ids=np.arange(len(points))
        scale=selection(a.output/"scale.txt",ids,np.full(len(ids),3.7))
        for perturb in (0.,.13):
            x=pose(rows[frame],"pred")+np.array([perturb,0,.1*perturb,0,.2*perturb,0])
            path=a.output/"cases.txt"
            case_file(path,[("N","N","-",x),("UNIT","W","-",x),("SCALED","W",scale,x)])
            cases={name:call(a,scan,path,name)[0] for name in ("score","scalar","align")}
            for key in ("UNIT","SCALED"):
                score,scalar,align=(cases[name] for name in ("score","scalar","align"))
                factor=1 if key=="UNIT" else 3.7
                e=abs(score[key]/factor-score["N"])
                h=abs(scalar[key][7:]/factor-scalar["N"][7:])
                ref=align["UNIT"]
                test=align[key]
                trace=abs(test[17:]-ref[17:]).max(initial=0) if len(test)==len(ref) else np.nan
                output.append(dict(frame=frame,perturb_m=perturb,case=key,
                    reward_abs=e[0],gradient_max_abs=e[1:7].max(),hessian_max_abs=e[7:].max(),
                    scalar_line_search_hessian_max_abs=h.max(),native_iterations=int(align["N"][1]),
                    iterations=int(test[1]),native_converged=bool(align["N"][0]),weighted_converged=bool(test[0]),
                    final_native_matrix_max_abs=abs(test[4:16]-align["N"][4:16]).max(),
                    weighted_iteration_trace_max_abs=trace,weighted_rehessian_calls=int(test[16]),
                    probability_abs=abs(test[3]-align["N"][3])))
    scan=a.scans/"scan1350.pcd"
    x=pose(rows[1350],"pred")
    weights=np.array([0.,1.,.25,4.,.4,2.,8.])
    ids=np.array([535,1743,2928,4017,6823,9427,11353])
    path=a.output/"nonuniform.txt"
    singles=[selection(a.output/f"single{i}.txt",[point],[1.]) for i,point in enumerate(ids)]
    combined=selection(a.output/"nonuniform_points.txt",ids,weights)
    case_file(path,[("NONUNIFORM","W",combined,x)]+[(f"PT{i}","N",file,x) for i,file in enumerate(singles)])
    for mode in ("score","scalar"):
        result,_=call(a,scan,path,mode)
        expected=weights@np.array([result[f"PT{i}"] for i in range(len(ids))])
        error=abs(result["NONUNIFORM"]-expected)
        if error.max()>1e-9:
            raise ValueError("nonuniform weights do not commute with native scoring")
        write(a.output/f"NONUNIFORM_{mode}.csv",[dict(frame=1350,mode=mode,points=len(ids),zero_weights=int(sum(weights==0)),
                 reward_abs=error[0],gradient_max_abs=error[1:7].max(),hessian_max_abs=error[7:].max())])
    write(a.output/"WEIGHTED_NDT_EQUIVALENCE.csv",output)
    units=[row for row in output if row["case"]=="UNIT"]
    assert max(row["hessian_max_abs"] for row in units)==0.
    assert max(row["scalar_line_search_hessian_max_abs"] for row in units)==0.
    assert max(row["final_native_matrix_max_abs"] for row in units)==0.


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("probe","target","trajectory","scans","t1","output"):
        p.add_argument(name,type=Path)
    verify(p.parse_args())
