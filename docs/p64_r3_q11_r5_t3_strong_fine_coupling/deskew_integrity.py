"""Apply the paired offset hypothesis to raw timestamp anomalies before a controlled deskew."""
import argparse
from pathlib import Path

import numpy as np

import deskew_probe


def paired_decode(t):
    step=np.diff(t.astype(np.int64),axis=1).astype(float)
    regular=np.abs(step-950000000)<1000000
    step[regular]-=950000000
    for row in step:
        indices=np.flatnonzero(abs(row)>1000000)
        if not len(indices):
            continue
        if len(indices)!=2:
            continue
        first,last=indices
        common=(row[first]+row[last])/2
        if row[first]>0 and row[last]<0 and 0<common<100000 and last-first<=128:
            row[first]=row[last]=common
    out=t[:,:1].astype(float)+np.pad(np.cumsum(step,axis=1),((0,0),(1,0)))
    return out,regular


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("archive","archive_contract","probe","target","trajectory","output"):
        p.add_argument(k,type=Path)
    p.add_argument("frame",type=int)
    a=p.parse_args()
    deskew_probe.decode=paired_decode
    deskew_probe.run(a)
