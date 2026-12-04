"""Measure clock compatibility from two physical gyro streams only."""
import argparse
from collections import defaultdict
import json
import lzma
from pathlib import Path

import numpy as np

from filter_raw_rosbag import records, fields, unpack
from sensor_msgs.msg import Imu

p=argparse.ArgumentParser(description=__doc__)
p.add_argument("archive",type=Path)
p.add_argument("output",type=Path)
p.add_argument("--duration",type=float,default=30.)
a=p.parse_args()
connections={}
streams=defaultdict(list)
start=None
with a.archive.open("rb") as f:
    f.seek(32)
    with lzma.LZMAFile(f,format=lzma.FORMAT_RAW,filters=[dict(id=lzma.FILTER_LZMA2,dict_size=1<<24)]) as s:
        if s.readline()!=b"#ROSBAG V2.0\n":raise ValueError("not a ROS bag")
        from io import BytesIO
        for header,ch in records(s):
            if header[b"op"]!=b"\x05":continue
            for h,raw in records(BytesIO(unpack(header[b"compression"],ch))):
                if h[b"op"]==b"\x07":
                    connections[h[b"conn"]]=(h[b"topic"].decode(),fields(raw)[b"type"].decode())
                if h[b"op"]!=b"\x02":continue
                topic,dtype=connections[h[b"conn"]]
                if dtype!="sensor_msgs/Imu":continue
                m=Imu().deserialize(raw)
                t=m.header.stamp.to_sec()
                if start is None:start=t
                gyro=m.angular_velocity
                streams[topic].append((t-start,gyro.x,gyro.y,gyro.z))
            if streams and max(x[-1][0] for x in streams.values())>a.duration:break
rows={key:len(value) for key,value in streams.items()}
result={"imu_topics":rows,"duration_s":a.duration,"status":"NO_SECOND_IMU_TOPICS"}
ouster=next((k for k in streams if "stim300" not in k and ("os_" in k or "ouster" in k)),None)
body=next((k for k in streams if "stim300" in k),None)
if ouster and body:
    x=np.array(streams[ouster]);y=np.array(streams[body])
    x=x[np.argsort(x[:,0])];y=y[np.argsort(y[:,0])]
    result["first_header_difference_s"]=float(x[0,0]-y[0,0])
    lags=np.linspace(-.22,.22,441)
    estimates=[]
    for lo,hi in ((1.,10.),(10.,20.),(20.,29.)):
        t=x[(x[:,0]>=lo)&(x[:,0]<hi),0]
        u=np.linalg.norm(x[(x[:,0]>=lo)&(x[:,0]<hi),1:],axis=1)
        if len(t)<100 or t[0]-.22<y[0,0] or t[-1]+.22>y[-1,0]:continue
        v=np.linalg.norm(y[:,1:],axis=1)
        correlations=np.array([np.corrcoef(u,np.interp(t+s,y[:,0],v))[0,1] for s in lags])
        j=int(correlations.argmax())
        estimates.append(dict(begin_s=lo,end_s=hi,ouster_plus_lag_to_stim_s=float(lags[j]),r=float(correlations[j])))
    result.update(status="GYRO_NORM_NO_REFERENCE_FIT",estimates=estimates)
a.output.write_text(json.dumps(result,indent=2)+"\n")
