"""Fixed-frame full-sequence metrics. The online runner never reads this module."""
import argparse
import csv
from decimal import Decimal
import gzip
import json
from pathlib import Path
import re

import numpy as np
from scipy.spatial.transform import Rotation


def read_reference(path,dataset):
    if dataset=='Boreas':
        x=np.loadtxt(path,delimiter=',',skiprows=1)
        return x[:,0].astype(np.int64)*1000,x[:,1:4],Rotation.from_euler('XYZ',-x[:,7:10]).as_matrix()
    with path.open() as f:
        rows=[line.split() for line in f if line.strip()]
    ts=np.array([int(Decimal(row[0])*1_000_000_000) for row in rows],dtype=np.int64)
    p=np.array([row[1:] for row in rows],dtype=float)
    return ts,p[:,:3],Rotation.from_quat(p[:,3:7]).as_matrix()

def nearest(target,query):
    high=np.clip(np.searchsorted(target,query),0,len(target)-1)
    low=np.maximum(0,high-1)
    return np.where(abs(target[high]-query)<abs(target[low]-query),high,low)

def losses(times,errors):
    indices=np.flatnonzero(errors>.5)
    gaps=np.flatnonzero((np.diff(indices)>1)|(np.diff(times[indices])>200_000_000))+1
    return [(int(times[g[0]]),int(times[g[-1]])) for g in np.split(indices,gaps)
            if len(g) and times[g[-1]]-times[g[0]]>=1_000_000_000]

