"""Run independent start-anchor deskew with observed inter-IMU lag hypotheses."""
import argparse
import io
import json
import lzma
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from audit_sensor_stream import BoundedMember, IMU, LIDAR, timestamp
import deskew_probe as t2
from filter_raw_rosbag import TYPES, messages
from fixture import call, case_file, pose, records, rotation_delta, write
from prepare_prefix_replay import write_pcd

p=argparse.ArgumentParser(description=__doc__)
for name in ("archive","archive_contract","probe","target","trajectory","output","clock"):
    p.add_argument(name,type=Path)
p.add_argument("frames",nargs="+",type=int)
a=p.parse_args()
a.output.mkdir(exist_ok=True,parents=True)
history={int(r["frame"]):r for r in records(a.trajectory)}
wanted={int(history[f]["stamp_ns"]):f for f in a.frames}
clouds={}
imus=[]
extent=json.loads(a.archive_contract.read_text())
with a.archive.open("rb") as raw:
    member=BoundedMember(raw,extent["packed_from"],extent["packed_to_exclusive"])
    with lzma.LZMAFile(io.BufferedReader(member),format=lzma.FORMAT_RAW,
                      filters=[dict(id=lzma.FILTER_LZMA2,dict_size=1<<24)]) as source:
        for topic,dtype,_,_,payload in messages(source,(LIDAR,IMU,"/os_cloud_node/imu/data_raw")):
            if topic==LIDAR:
                hdr=np.frombuffer(payload,"<u4",3)
                nsec=int(hdr[1])*10**9+int(hdr[2])
                if nsec in wanted:clouds[wanted[nsec]]=TYPES[dtype]().deserialize(payload)
                continue
            msg=TYPES[dtype]().deserialize(payload)
            stamp=timestamp(msg)
            if min(abs(t-stamp) for t in wanted)<330000000:
                w=msg.angular_velocity;v=msg.linear_acceleration
                imus.append((topic,stamp,w.x,w.y,w.z,v.x,v.y,v.z))
            if len(clouds)==len(wanted) and stamp>=max(wanted)+330000000:break
body=Rotation.from_quat([.004028,-.002505,.003725,.999982])
ranges=(("RAW",0,None,None,None),("STIM_AS_RECORDED",0,IMU,body,[-.037354,.006824,-.020190]),
        ("OUSTER_LOCAL_CLOCK",0,"/os_cloud_node/imu/data_raw",Rotation.identity(),[.006253,-.011775,.007645]))
measured=sorted({round(e["ouster_plus_lag_to_stim_s"],3) for e in json.loads(a.clock.read_text())["estimates"]})
for offset in measured:
    ranges+=((f"STIM_LAG_{round(offset*1000)}MS",offset,IMU,body,[-.037354,.006824,-.020190]),)
rows=[]
for stamp,frame in wanted.items():
    xyz,pt=t2.sensor_points(clouds[frame])
    seed=pose(history[frame],"pred")
    first,second=history[frame-1],history[frame-2]
    velocity=(pose(first,"state")[:3]-pose(second,"state")[:3])/((int(first["stamp_ns"])-int(second["stamp_ns"]))*1e-9)
    case=a.output/f"f{frame}_cases.tsv"
    case_file(case,[("N","N","-",seed)])
    baseline=None
    for name,offset,topic,rot,t in ranges:
        if topic:
            m=[x for x in imus if x[0]==topic and abs(x[1]-stamp)<310000000]
            ns=np.array([x[1] for x in m],dtype=np.int64)
            data=np.c_[(ns-stamp)*1e-9-offset,np.array([x[2:] for x in m])]
            order=np.argsort(data[:,0]);data=data[order]
            world_imu=Rotation.from_euler("XYZ",seed[3:]).as_matrix()@rot.as_matrix().T
            corrected=t2.transform(xyz,pt,data,world_imu,rot,np.asarray(t),world_imu.T@velocity,False)
        else:
            corrected=xyz[:,:3];data=[]
        sample=a.output/f"f{frame}_{name}.pcd"
        write_pcd(sample,np.c_[corrected,xyz[:,3]])
        values,_=call(a,sample,case,"align")
        actual=values["N"][4:16].reshape(3,4)
        if baseline is None:baseline=actual.copy()
        rows.append(dict(frame=frame,arm=name,physical_clock_hypothesis_s=offset,imu_samples=len(data),points=len(xyz),
                         p95_point_displacement_m=np.quantile(np.linalg.norm(corrected-xyz[:,:3],axis=1),.95),
                         relative_to_raw_position_m=np.linalg.norm(actual[:,3]-baseline[:,3]),
                         relative_to_raw_rotation_deg=rotation_delta(actual,baseline),native_converged=int(values["N"][0])))
write(a.output/"CLOCK_DESKEW_SENSITIVITY.csv",rows)
