#!/usr/bin/env python3
"""Read raw bag IMUs bracketing the exported synchronized endpoint."""
import json
import math
from pathlib import Path
import sys
import rosbag
import rospy

bag_path,snapshot_path=sys.argv[1:]
snapshot_path=Path(snapshot_path)
snapshot=json.loads(snapshot_path.read_text())
at=snapshot['state_ns']
def time_ns(ns):
    return rospy.Time(ns//10**9,ns%10**9)
def sample(msg):
    v,w=msg.linear_acceleration,msg.angular_velocity
    return dict(stamp_ns=msg.header.stamp.to_nsec(),acc=[v.x,v.y,v.z],gyro=[w.x,w.y,w.z])
with rosbag.Bag(bag_path) as bag:
    rows=[sample(m) for _,m,_ in bag.read_messages(topics=['/livox/imu'],
        start_time=time_ns(at-300000000),end_time=time_ns(at+300000000))]
before=max((x for x in rows if x['stamp_ns']<=at),key=lambda x:x['stamp_ns'])
after=min((x for x in rows if x['stamp_ns']>at),key=lambda x:x['stamp_ns'])
fraction=(at-before['stamp_ns'])/(after['stamp_ns']-before['stamp_ns'])
def err(key,endpoint):
    interpolate=[a+fraction*(b-a) for a,b in zip(before[key],after[key])]
    return math.sqrt(sum((x-y)**2 for x,y in zip(interpolate,snapshot[endpoint])))
snapshot['boundary_raw_imu_audit']={
    'before':before,'after':after,'fraction':fraction,
    'acc_interpolated_difference_l2':err('acc','synchronized_imu_acc_raw'),
    'gyro_interpolated_difference_l2':err('gyro','synchronized_imu_gyro_rad_s')
}
snapshot_path.write_text(json.dumps(snapshot,indent=2)+'\n')
print(json.dumps(snapshot['boundary_raw_imu_audit']))
