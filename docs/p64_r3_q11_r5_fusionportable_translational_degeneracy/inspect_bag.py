"""Inspect the recorded wire schema and timing without loading a prior or reference."""
import argparse
import json

import numpy as np
import rosbag
from sensor_msgs.msg import PointField

DTYPE = {PointField.UINT32: "u4", PointField.FLOAT32: "f4", PointField.FLOAT64: "f8"}

def times(ns):
    ns = np.asarray(ns, dtype=np.int64)
    dt = np.diff(ns)/1e9
    return dict(count=len(ns),first_ns=int(ns[0]),last_ns=int(ns[-1]),
                non_increasing=int(np.count_nonzero(dt <= 0)),
                median_period_s=float(np.median(dt)) if len(dt) else None)

def offsets(message):
    fields = {f.name:f for f in message.fields}
    name = next((key for key in ("t","time","timestamp") if key in fields), None)
    if name is None:
        return None
    f = fields[name]
    if f.count != 1 or f.datatype not in DTYPE:
        raise ValueError(f"unsupported point-time field {f}")
    dtype = np.dtype((">" if message.is_bigendian else "<")+DTYPE[f.datatype])
    values=np.ndarray((message.height,message.width),dtype=dtype,buffer=message.data,
                      offset=f.offset,strides=(message.row_step,message.point_step))
    valid=values[np.isfinite(values)]
    if not valid.size:
        raise ValueError("no finite point times")
    return dict(field=name,datatype=f.datatype,minimum=float(valid.min()),maximum=float(valid.max()),
                zero_count=int(np.count_nonzero(valid==0)),raw_spread=float(valid.max())-float(valid.min()))

def inspect(path, lidar, imu, frames):
    scans=[]
    inertial=[]
    details=[]
    accel=[]
    omega=[]
    with rosbag.Bag(path) as bag:
        for topic,message,record in bag.read_messages(topics=[lidar,imu]):
            header=message.header.stamp.to_nsec()
            if topic == imu:
                inertial.append(header)
                a=message.linear_acceleration
                w=message.angular_velocity
                accel.append(np.linalg.norm([a.x,a.y,a.z]))
                omega.append(np.linalg.norm([w.x,w.y,w.z]))
            else:
                scans.append(header)
                details.append(dict(header_ns=header,record_ns=record.to_nsec(),frame_id=message.header.frame_id,
                                    width=message.width,height=message.height,point_time=offsets(message)))
                if len(scans)==frames:
                    break
    if not scans or not inertial:
        raise ValueError("insufficient LiDAR/IMU data")
    return dict(lidar=times(scans),imu=times(inertial),scans=details,
                acceleration_norm_median=float(np.median(accel)),angular_velocity_norm_median=float(np.median(omega)))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("bag")
    p.add_argument("--lidar",default="/os_cloud_node/points")
    p.add_argument("--imu",default="/stim300/imu/data_raw")
    p.add_argument("--frames",type=int,default=100)
    a=p.parse_args()
    if a.frames<1:
        p.error("frames must be positive")
    print(json.dumps(inspect(a.bag,a.lidar,a.imu,a.frames),indent=2))
