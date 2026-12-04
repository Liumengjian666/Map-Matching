"""Verify switch counts against the upstream C++ getNeighborhoodAtPoint7."""
import argparse
import json
from pathlib import Path

import numpy as np

from fixture import call,case_file,records,write


def verify(a):
    output=[]
    for scan in a.results:
        for context_file in sorted(scan.glob("f*/candidate_context.json")):
            frame_dir=context_file.parent
            context=json.loads(context_file.read_text())
            frame=int(context["frame"])
            center=np.array(context["center"])
            delta=np.r_[context["axis"],[0.,0.,0.]]
            source=a.heldout if frame>=2000 else a.development
            cases=frame_dir/"native_association_cases.tsv"
            offsets=("0","0.001","0.03","0.12","0.35")
            case_file(cases,[(name,"N","-",center+float(name)*delta) for name in offsets])
            _,elapsed=call(a,source/f"scan{frame}.pcd",cases,"association",prefix=str(frame_dir/"association_"))
            traces={name:np.loadtxt(frame_dir/f"association_{name}.cells.tsv",dtype=np.int64) for name in offsets}
            baseline=traces["0"]
            matrix=records(frame_dir/"ASSOCIATION_SWITCH_RESULTS.csv")
            for entry in matrix:
                state=traces[entry["shift_m"]]
                differs=np.any(state!=baseline,axis=1)
                ids,w=np.loadtxt(frame_dir/(entry["arm"]+".txt"),ndmin=2).T
                ids=ids.astype(int)
                output.append(dict(frame=frame,arm=entry["arm"],shift_m=entry["shift_m"],source_count=len(differs),
                    full_native_switches=int(differs.sum()),selected_native_switches=int(differs[ids].sum()),
                    full_diagnostic_switches=entry["full_switches"],selected_diagnostic_switches=entry["selected_switches"],
                    native_proxy_mass=float(w@differs[ids]/w.sum()),elapsed_shared_s=elapsed))
    write(a.output,output)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("probe","target","development","heldout","output"):
        p.add_argument(name,type=Path)
    p.add_argument("results",type=Path,nargs="+")
    verify(p.parse_args())
