"""Frozen corridor window and weighted probe I/O for offline tests."""
import csv
import os
from pathlib import Path
import subprocess
import time

import numpy as np
from scipy.spatial.transform import Rotation


def records(path):
    with open(path) as file:
        return list(csv.DictReader(file))


def write(path, rows):
    path.parent.mkdir(parents=True,exist_ok=True)
    with open(path,"w",newline="") as file:
        writer=csv.DictWriter(file,fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def pose(row,prefix):
    t=np.array([[float(row[f"{prefix}{i}{j}"]) for j in range(4)] for i in range(3)])
    return chart(t)


def chart(matrix):
    return np.r_[matrix[:,3],Rotation.from_matrix(matrix[:,:3]).as_euler("XYZ")]


def call(args,scan,case,mode,grid=1,leaf=.1,prefix="-"):
    command=[args.probe,args.target,str(grid),"0",scan,str(leaf),case,mode,prefix]
    env=dict(os.environ,LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0",OMP_NUM_THREADS="1")
    start=time.perf_counter()
    run=subprocess.run([str(x) for x in command],env=env,check=True,text=True,capture_output=True)
    return {line.split()[0]:np.array(line.split()[1:],dtype=float) for line in run.stdout.splitlines()},time.perf_counter()-start


def case_file(path,jobs):
    with path.open("w") as f:
        for key,engine,selection,pose in jobs:
            print(key,engine,selection,*pose,file=f)


def selection(path, ids, mass):
    with path.open("w") as f:
        for i,w in zip(ids,mass):
            print(int(i),float(w),file=f)
    return path


def rotation_delta(a,b):
    return np.degrees((Rotation.from_matrix(a[:,:3]).inv()*Rotation.from_matrix(b[:,:3])).magnitude())
