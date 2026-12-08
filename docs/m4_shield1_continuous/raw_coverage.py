#!/usr/bin/env python3
"""Count actual Livox messages and reproduce the ROS1 author's scan tail clock."""
import csv
import struct
import sys

import numpy as np
import rosbag

START = 1706671544699506000
with rosbag.Bag(sys.argv[1]) as bag, open(sys.argv[2],"w",newline="") as stream:
    output=csv.writer(stream,lineterminator="\n")
    output.writerow(("start_ns","end_ns","points"))
    for _,raw,_ in bag.read_messages(topics=["/livox/lidar"],raw=True):
        dtype,data,*_=raw
        if dtype!="livox_ros_driver/CustomMsg":
            raise ValueError(dtype)
        _,sec,nsec,size=struct.unpack_from("<IIII",data)
        end_header=16+size
        count=struct.unpack_from("<I",data,end_header+8)[0]
        repeated=struct.unpack_from("<I",data,end_header+16)[0]
        offset=end_header+20
        if count!=repeated or offset+19*count!=len(data) or count==0:
            raise ValueError("Unexpected ROS1 Livox serialization")
        times=np.ndarray((count,),"<u4",buffer=data,offset=offset,strides=(19,))
        times=np.where(times<=200000000,times,0)
        low,high=int(times.min()),int(times.max())
        stamp=sec*1000000000+nsec-low
        end=stamp+high-low
        if end>=START:
            output.writerow((stamp,end,count))
