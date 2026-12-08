#!/usr/bin/env python3
"""Freeze Nav A DIFF-only per-return positions and distances for the height map."""
import csv
from pathlib import Path
import struct
import sys
import numpy as np
import rosbag
from nav_a_projection import FIELDS,LIDAR_IN_BODY,ORIGIN_NS,ORIGIN_W,POINT_LAYOUT,Track,point_times_and_xyz

base,dest=map(Path,sys.argv[1:])
lidar=base/'benchmark/livox_mid-360/livox_nav_a_diff_2025-02-05-17-18-07.bag'
mocap=base/'ground-truth/benchmark/livox_mid-360/nav_a_diff/raw_data.bag'
with (base/'gate2_048_diff_map_formal_01/KEYFRAMES.csv').open() as f:
    keys={int(row['raw']):row for row in csv.DictReader(f)}
stamps,positions,quats=[],[],[]
with rosbag.Bag(str(mocap)) as bag:
    for _,msg,_ in bag.read_messages(topics=['/natnet_ros/eve/pose']):
        if msg.header.frame_id!='world':
            raise RuntimeError('unexpected frame')
        p,q=msg.pose.position,msg.pose.orientation
        stamps.append(msg.header.stamp.to_nsec())
        positions.append([p.x,p.y,p.z])
        quats.append([q.x,q.y,q.z,q.w])
if len(stamps)!=181782 or stamps[0]!=ORIGIN_NS or not np.array_equal(positions[0],ORIGIN_W):
    raise RuntimeError('unexpected DIFF motion capture')
track=Track(stamps,positions,quats)
frames=total=0
tmp=dest.with_suffix('.next')
with tmp.open('wb') as out,rosbag.Bag(str(lidar)) as bag:
    for index,(_,msg,_) in enumerate(bag.read_messages(topics=['/eve/lidar3d']),1):
        if index not in keys:
            continue
        row=keys[index]
        fields=[(f.name,f.offset,f.datatype,f.count) for f in msg.fields]
        if msg.header.stamp.to_nsec()!=int(row['header_ns']) or fields!=FIELDS or msg.point_step!=26 or msg.is_bigendian:
            raise RuntimeError('DIFF input differs from frozen map manifest')
        points=np.frombuffer(msg.data,dtype=POINT_LAYOUT)
        times,xyz=point_times_and_xyz(points)
        ranges=np.linalg.norm(xyz,axis=1)
        lower,upper,legal=track.bracket(times)
        keep=legal & np.isfinite(xyz).all(axis=1) & (ranges>.20)
        if keep.sum()!=int(row['projected']):
            raise RuntimeError(f'projected point count differs at {index}')
        position,rotation=track.interpolate(times[keep],lower[keep],upper[keep])
        maps=position-ORIGIN_W+rotation.apply(xyz[keep]+LIDAR_IN_BODY)
        output=np.column_stack((maps,ranges[keep])).astype('<f8')
        out.write(struct.pack('<I',len(output)))
        out.write(output.tobytes())
        frames+=1
        total+=len(output)
        if frames%250==0:
            print(frames,total,flush=True)
if frames!=1513 or total!=28533658:
    raise RuntimeError(f'input not same as sealed population: {frames}, {total}')
tmp.rename(dest)
print(frames,total,flush=True)
