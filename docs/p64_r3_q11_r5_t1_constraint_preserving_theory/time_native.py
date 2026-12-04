"""Time the same original NDT align calls with the archived fixed selection IDs."""
import argparse
from pathlib import Path
from types import SimpleNamespace

from experiment import native_call, readrows, write


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("probe","map","work","output"):
        p.add_argument(name,type=Path)
    a=p.parse_args()
    cases=readrows(a.output/"POSE_PERTURBATION_PREDICTION.csv")
    output=[]
    for frame in sorted({int(row["frame"]) for row in cases}):
        batch="early" if frame<=1380 else "late"
        prefix=a.work/batch/f"f{frame}"
        params=SimpleNamespace(probe=a.probe,map=a.map,output=a.work)
        timed=native_call(params,a.work/f"scans/scan{frame}.pcd",prefix/"matches.tsv",prefix/"unused","timed-align")
        chosen=[r for r in cases if int(r["frame"])==frame]
        for k,row in enumerate(chosen):
            record=timed[str(k)]
            if int(record[0])!=int(row["native_converged"]) or int(record[1])!=int(row["native_iterations"]):
                raise ValueError(f"frozen matches changed for frame {frame}, arm {k}")
            output.append(dict(frame=frame,arm=row["arm"],fraction=row["fraction"],retained=row["retained"],
                               seconds=record[-1],scope="NATIVE_ALIGN_WITH_PRELOADED_MAP_AND_SELECTED_SOURCE"))
    write(a.output/"NATIVE_REMATCH_RUNTIME.csv",output)
