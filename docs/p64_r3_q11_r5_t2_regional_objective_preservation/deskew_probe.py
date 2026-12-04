"""Offline extrinsic and scan-anchor sensitivity on authentic paired LiDAR and IMU."""
import argparse
from collections import deque
import io
import json
import lzma
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from audit_sensor_stream import BoundedMember, IMU, LIDAR, decode, timestamp
from filter_raw_rosbag import TYPES, messages
from prepare_prefix_replay import write_pcd
from fixture import call, case_file, pose, records, rotation_delta, write


def acquire(a, stamp):
    extent=json.loads(a.archive_contract.read_text())
    window=deque()
    cloud=None
    with a.archive.open("rb") as raw:
        member=BoundedMember(raw,extent["packed_from"],extent["packed_to_exclusive"])
        with lzma.LZMAFile(io.BufferedReader(member),format=lzma.FORMAT_RAW,
                          filters=[dict(id=lzma.FILTER_LZMA2,dict_size=1<<24)]) as source:
            for topic,dtype,_,_,payload in messages(source,(LIDAR,IMU)):
                if topic==LIDAR:
                    hdr=np.frombuffer(payload,"<u4",3)
                    nsec=int(hdr[1])*10**9+int(hdr[2])
                    if nsec==stamp:
                        cloud=TYPES[dtype]().deserialize(payload)
                    continue
                msg=TYPES[dtype]().deserialize(payload)
                t=timestamp(msg)
                if t<stamp-180000000:
                    continue
                w=msg.angular_velocity
                v=msg.linear_acceleration
                window.append((t,w.x,w.y,w.z,v.x,v.y,v.z))
                if cloud is not None and t>=stamp+180000000:
                    break
    if cloud is None or not window:
        raise ValueError("LiDAR or IMU acquisition unavailable")
    return cloud,list(window)


def sensor_points(msg):
    fields={f.name:f for f in msg.fields}
    def array(name,dtype):
        return np.ndarray((msg.height,msg.width),dtype=dtype,
                          buffer=msg.data,offset=fields[name].offset,strides=(msg.row_step,msg.point_step))
    order=">" if msg.is_bigendian else "<"
    xyz=np.column_stack([array(n,order+"f4").ravel() for n in ("x","y","z","intensity")])
    raw_time=array("t",order+"u4")
    repaired,_=decode(raw_time)
    if not (90e6<np.ptp(repaired)<110e6 and np.all(np.diff(repaired,axis=1)>=0)):
        raise ValueError("unqualified provisional point timing")
    good=np.isfinite(xyz).all(1)&(np.linalg.norm(xyz[:,:3],axis=1)>.1)
    return xyz[good],repaired.ravel()[good]/1e9


def transform(points, offsets, data, base_to_imu, r_il, t_il, v_imu, stop_anchor):
    t=offsets-(offsets.max() if stop_anchor else offsets.min())
    bins,indices=np.unique(t,return_inverse=True)
    knots=np.unique(np.r_[0.,bins,data[(data[:,0]>bins.min())&(data[:,0]<bins.max()),0]])
    if knots[0]<data[0,0] or knots[-1]>data[-1,0]:
        raise ValueError("IMU does not bracket the scan")
    anchor=np.searchsorted(knots,0.)
    rotations=[None]*len(knots)
    displacement=np.zeros((len(knots),3))
    rotations[anchor]=Rotation.identity()
    for walk in (range(anchor+1,len(knots)),range(anchor-1,-1,-1)):
        speed=v_imu.copy()
        for i in walk:
            prev=i-1 if i>anchor else i+1
            dt=knots[i]-knots[prev]
            middle=(knots[i]+knots[prev])/2
            sample=np.array([np.interp(middle,data[:,0],data[:,j]) for j in range(1,7)])
            turn=Rotation.from_rotvec(sample[:3]*dt)
            acceleration=(rotations[prev]*Rotation.from_rotvec(sample[:3]*dt/2)).apply(sample[3:])+base_to_imu.T@[0.,0.,-9.80665]
            displacement[i]=displacement[prev]+speed*dt+.5*acceleration*dt**2
            speed+=acceleration*dt
            rotations[i]=rotations[prev]*turn
    rot=Rotation.from_quat(np.array([x.as_quat() for x in rotations]))
    k=np.searchsorted(knots,bins)[indices]
    converted=rot[k].apply(r_il.apply(points[:,:3])+t_il)+displacement[k]
    return r_il.inv().apply(converted-t_il)


def run(a):
    a.output.mkdir(parents=True,exist_ok=True)
    history={int(r["frame"]):r for r in records(a.trajectory)}
    row=history[a.frame]
    stamp=int(row["stamp_ns"])
    cloud,imu=acquire(a,stamp)
    source,point_time=sensor_points(cloud)
    clock=np.array([t for t,*_ in imu],dtype=np.int64)
    data=np.c_[(clock-stamp)/1e9,np.array([v for _,*v in imu])]
    if np.any(np.diff(clock)<=0):
        raise ValueError("unqualified IMU ordering")
    r_il=Rotation.from_quat([.004028,-.002505,.003725,.999982])
    t_il=np.array([-.037354,.006824,-.020190])
    e=pose(row,"pred")
    world_imu=Rotation.from_euler("XYZ",e[3:]).as_matrix() @ r_il.as_matrix().T
    last,prev=history[a.frame-1],history[a.frame-2]
    causal_velocity=(pose(last,"state")[:3]-pose(prev,"state")[:3])/((int(last["stamp_ns"])-int(prev["stamp_ns"]))/1e9)
    v=world_imu.T@causal_velocity
    results={}
    path=a.output/"deskew_cases.txt"
    case_file(path,[("N","N","-",e)])
    for name,corrected in (("RAW",source[:,:3]),
                           ("HEADER_AS_START",transform(source,point_time,data,world_imu,r_il,t_il,v,False)),
                           ("HEADER_AS_END",transform(source,point_time,data,world_imu,r_il,t_il,v,True))):
        sample=a.output/f"{name}.pcd"
        write_pcd(sample,np.c_[corrected,source[:,3]])
        values,_=call(a,sample,path,"align")
        results[name]=(values["N"],np.linalg.norm(corrected-source[:,:3],axis=1))
    out=[]
    baseline=results["RAW"][0][4:16].reshape(3,4)
    for name,(val,shift) in results.items():
        actual=val[4:16].reshape(3,4)
        out.append(dict(frame=a.frame,arm=name,source_points=len(source),imu_samples=len(data),
             physical_clock_shift_applied_s=0.,gyro_p95_rad_per_s=np.quantile(np.linalg.norm(data[:,1:4],axis=1),.95),
             median_specific_force_mps2=np.median(np.linalg.norm(data[:,4:7],axis=1)),
             initial_velocity_mps=np.linalg.norm(v),point_displacement_p95_m=np.quantile(shift,.95),
             point_displacement_max_m=shift.max(),relative_to_raw_position_m=np.linalg.norm(actual[:,3]-baseline[:,3]),
             relative_to_raw_rotation_deg=rotation_delta(actual,baseline),native_converged=int(val[0]),
             time_anchor="CONTROLLED_HYPOTHESIS" if name!="RAW" else "RAW_CONTROL"))
    write(a.output/"DESKEW_SENSITIVITY.csv",out)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("archive","archive_contract","probe","target","trajectory","output"):
        p.add_argument(name,type=Path)
    p.add_argument("frame",type=int)
    run(p.parse_args())
