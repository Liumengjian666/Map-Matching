"""Apply contemporaneous Ouster-clock LiDAR/IMU compensation with explicit ray origins."""
import argparse
from collections import deque
import io
import json
import lzma
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from audit_sensor_stream import BoundedMember, LIDAR, timestamp
from deskew_probe import sensor_points,transform
from filter_raw_rosbag import TYPES,messages
from fixture import pose,records,write
from prepare_prefix_replay import write_pcd

p=argparse.ArgumentParser(description=__doc__)
for f in ("archive","contract","history","out"):p.add_argument(f,type=Path)
p.add_argument("frames",type=int,nargs="+")
a=p.parse_args()
a.out.mkdir(parents=True,exist_ok=True)
history={int(x["frame"]):x for x in records(a.history)}
wanted={int(history[k]["stamp_ns"]):k for k in a.frames}
extent=json.loads(a.contract.read_text())
imu=deque();pending={};done=[]
topic="/os_cloud_node/imu/data_raw"
def process(ns,source):
    f=wanted[ns]
    try:
        xyz,relt=sensor_points(source)
        time_valid=True
    except ValueError:
        from prepare_prefix_replay import pointcloud_xyzi
        xyz=pointcloud_xyzi(source).reshape(-1,4)
        relt=np.zeros(len(xyz))
        time_valid=False
    true_offset=relt-relt.min()
    selected=[x for x in imu if ns-150000000<x[0]<ns+170000000]
    clock=np.array([x[0] for x in selected],dtype="int64")
    values=np.c_[(clock-ns)*1e-9,[x[1:] for x in selected]]
    if not len(values) or not np.all(np.diff(values[:,0])>0):raise ValueError(f"nonmonotonic Ouster sample at {f}")
    x=pose(history[f],"pred")
    y=history[f-1];z=history[f-2]
    v=(pose(y,"state")[:3]-pose(z,"state")[:3])/((int(y["stamp_ns"])-int(z["stamp_ns"]))*1e-9)
    r=Rotation.identity()
    t_il=np.array([.006253,-.011775,.007645])
    mat=Rotation.from_euler("XYZ",x[3:]).as_matrix()@r.as_matrix().T
    if time_valid:
        output=transform(xyz,relt,values,mat,r,t_il,mat.T@v,False)
        origin=transform(np.zeros_like(xyz),relt,values,mat,r,t_il,mat.T@v,False)
        if not np.allclose(np.linalg.norm(output-origin,axis=1),np.linalg.norm(xyz[:,:3].astype(float),axis=1),atol=1e-8,rtol=0.):
            raise ValueError("range preservation failed")
    else:
        output=xyz[:,:3]
        origin=np.zeros_like(output)
    scan=a.out/f"scan{f}.pcd"
    np.savez(a.out/f"scan{f}.npz",points=output.astype("<f4"),origin=origin.astype("<f4"),
             raw=xyz[:,:3].astype("<f4"), compensated=time_valid)
    write_pcd(scan,xyz)
    done.append(dict(frame=f,stamp_ns=ns,returns=len(xyz),span_ms=1000*true_offset.max(),imu_count=len(values),
                     origin_p95_m=np.percentile(np.linalg.norm(origin,axis=1),95),
                     point_change_p95_m=np.percentile(np.linalg.norm(output-xyz[:,:3],axis=1),95),
                     prepass_initial_speed_mps=np.linalg.norm(v),clock="OUSTER_INTERNAL_START_HYPOTHESIS" if time_valid else "INVALID_POINT_TIME_RAW_ONLY"))
    write(a.out/"DESKEW_RECEIPT.csv",done)
    print(f,len(xyz),flush=True)
with a.archive.open("rb") as f:
    member=BoundedMember(f,extent["packed_from"],extent["packed_to_exclusive"])
    with lzma.LZMAFile(io.BufferedReader(member),format=lzma.FORMAT_RAW,filters=[dict(id=lzma.FILTER_LZMA2,dict_size=1<<24)]) as stream:
        for name,dtype,_,_,payload in messages(stream,(LIDAR,topic)):
            if name==LIDAR:
                h=np.frombuffer(payload,"<u4",3)
                ns=int(h[1])*10**9+int(h[2])
                if ns in wanted:pending[ns]=TYPES[dtype]().deserialize(payload)
                continue
            m=TYPES[dtype]().deserialize(payload);t=timestamp(m)
            if t<min(wanted)-180000000:continue
            w,b=m.angular_velocity,m.linear_acceleration
            imu.append((t,w.x,w.y,w.z,b.x,b.y,b.z))
            while imu and imu[0][0]<t-450000000:imu.popleft()
            for ns in sorted(pending):
                if t>=ns+160000000:
                    process(ns,pending.pop(ns))
            if len(done)==len(wanted):break
if len(done)!=len(wanted):raise ValueError("incomplete deskew window")
write(a.out/"DESKEW_RECEIPT.csv",done)
