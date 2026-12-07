#!/usr/bin/env python3
"""Offline causal input sensitivity: previous estimate's velocity, current IMU attitude."""
import argparse
import csv
from pathlib import Path
import sys

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

p=argparse.ArgumentParser()
p.add_argument("t12",type=Path)
p.add_argument("t12_source",type=Path)
p.add_argument("prefix",type=Path)
p.add_argument("states",type=Path)
p.add_argument("out",type=Path)
a=p.parse_args()
sys.path.insert(0,str(a.t12_source))
from prepare_enwide_full import unpack_points
from prepare_enwide_smoke import pcd

a.out.mkdir()
for name in ("anchor.tsv","scans.tsv","imu.tsv"):
    (a.out/name).write_bytes((a.prefix/name).read_bytes())
rows=list(csv.DictReader(a.states.open()))
files=(a.prefix/"scans.tsv").read_text().splitlines()
with rosbag.Bag(str(a.t12/"assets/tunnel_d.bag")) as bag, (a.out/"translation_correction.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["frame","applied","max_shift_m"])
    for i,(_,msg,_) in enumerate(bag.read_messages(topics=["/ouster/points"])):
        if i>=len(files):
            break
        end,name=files[i].split()
        _,offset=unpack_points(msg)
        src=a.prefix/name
        pre=np.fromstring(rows[i]["pred"],sep=";")
        prev=np.fromstring(rows[i]["prev"],sep=";")
        regular=(offset.min()<=25_000_000 and 25_000_000<=offset.max()<=120_000_000)
        if not regular:
            (a.out/name).symlink_to(src.resolve())
            w.writerow([i,0,0])
            continue
        qxyzw=pre[[7,8,9,6]]
        velocity=Rotation.from_quat(qxyzw).inv().apply(prev[3:6])
        dt=(msg.header.stamp.to_nsec()+offset-int(end))*1e-9
        shift=dt[:,None]*velocity
        _,payload=src.read_bytes().split(b"DATA binary\n",1)
        points=np.frombuffer(payload,"<f4").reshape(-1,4).copy()
        if len(points)!=len(shift):
            raise ValueError("point identity mismatch")
        points[:,:3]+=shift
        pcd(a.out/name,points,["x","y","z","intensity"])
        w.writerow([i,1,np.max(np.linalg.norm(shift,axis=1))])
