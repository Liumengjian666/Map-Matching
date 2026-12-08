#!/usr/bin/env python3
"""Read original PointCloud2/IMU headers and recover the author's scan-end stamps."""
import argparse
from pathlib import Path
import json
import re

import numpy as np
import rosbag


def stats(values):
    return dict(zip(("min","median","max"),[float(x) for x in np.quantile(values,[0.,.5,1.])]))


def main():
    p=argparse.ArgumentParser()
    p.add_argument("bag",type=Path)
    p.add_argument("trajectory",type=Path)
    p.add_argument("log",type=Path)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    clouds,imu,acc,gyro=[],[],[],[]
    found={}
    with rosbag.Bag(str(a.bag)) as bag:
        for topic,m,_ in bag.read_messages(topics=["/ouster/points","/ouster/imu"]):
            stamp=m.header.stamp.to_nsec()
            if topic=="/ouster/imu":
                imu.append(stamp)
                acc.append([m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z])
                gyro.append([m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z])
                continue
            fields={f.name:(f.offset,f.datatype) for f in m.fields}
            if not found:
                found=fields
            if fields!=found or m.is_bigendian or fields["t"][1]!=6 or any(fields[x][1]!=7 for x in "xyz"):
                raise ValueError("PointCloud2 layout differs")
            data=np.ndarray((m.width*m.height,),dtype="<u4",buffer=m.data,offset=fields["t"][0],strides=(m.point_step,))
            kept=data[data<=200000000]
            tail=int(kept.max()) if len(kept) else 0
            clouds.append((stamp,stamp+tail,tail,len(data)-len(kept)))
    rows=np.asarray(clouds,dtype=np.int64)
    imu=np.asarray(imu,dtype=np.int64)
    pose=np.round(np.loadtxt(a.trajectory)[:,0]*1e9).astype(np.int64)
    order=np.argsort(rows[:,1])
    ends=rows[order,1]
    pos=np.searchsorted(ends,pose)
    right=np.clip(pos,0,len(ends)-1)
    left=np.maximum(0,pos-1)
    selected=order[np.where(abs(ends[left]-pose)<abs(ends[right]-pose),left,right)]
    missing=np.setdiff1d(np.arange(len(rows)),selected)
    log=a.log.read_text()
    removal=[]
    for start,next_imu in re.findall(r"Removed pointcloud: (\d+) < (\d+)",log):
        i=np.flatnonzero(rows[:,0]==int(start))
        removal.append({"scan": None if not len(i) else int(i[0]),"cloud_stamp_ns":int(start),
                        "queue_front_imu_ns":int(next_imu),"difference_ms":(int(next_imu)-int(start))*1e-6})
    result={"cloud_count":len(rows),"imu_count":len(imu),"point_cloud_fields":found,
            "scan_head_dt_ms":stats(np.diff(rows[:,0])*1e-6),"imu_dt_ms":stats(np.diff(imu)*1e-6),
            "scan_end_offset_ms":stats(rows[:,2]*1e-6), "cloud_start_time_reversals":int((np.diff(rows[:,0])<0).sum()),
            "cloud_end_time_reversals":int((np.diff(rows[:,1])<0).sum()),
            "removed_for_imu_overlap":removal,"scans_no_saved_pose":missing.tolist(),
            "wrapped_points":int(rows[:,3].sum()),"scans_with_wrapped_points":int((rows[:,3]>0).sum()),
            "acc_norm_m_s2":stats(np.linalg.norm(acc,axis=1)),
            "gyro_norm_rad_s":stats(np.linalg.norm(gyro,axis=1)),
            "initial_first_0p20_s_acc_mean":np.asarray(acc)[imu-imu[0]<=2e8].mean(axis=0).tolist(),
            "pose_end_match_max_us":float(np.max(abs(rows[selected,1]-pose))*1e-3),
            "pose_end_match_within_two_us":int((abs(rows[selected,1]-pose)<=2000).sum()),
            "header_gap_largest_at_scan":int(np.argmax(np.diff(rows[:,0]))+1),
            "reference_frame":"TunnelD original T_W_I at scan end"}
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    main()
