#!/usr/bin/env python3
"""Read public ROS outputs from the unmodified BIEVR-LIO node."""
from pathlib import Path
import sys
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2

out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
rospy.init_node("m3_r2_capture", anonymous=True)
first = [None]
last = set()
poses = (out / "observed_odom.csv").open("w")
poses.write("ns,x,y,z,qx,qy,qz,qw\n")


def odometry(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    poses.write(f"{msg.header.stamp.to_nsec()},{p.x},{p.y},{p.z},{q.x},{q.y},{q.z},{q.w}\n")
    poses.flush()


def store(msg, name):
    ns = msg.header.stamp.to_nsec()
    if first[0] is None:
        first[0] = ns
    second = (ns-first[0]) / 1e9
    targets = [0, 5, 10, 20, 24, 30, 33, 45, 60, 90, 110, 117]
    nearest = min(targets, key=lambda t: abs(second-t))
    key = name, nearest
    if abs(second-nearest) > .75 or key in last:
        return
    array = np.asarray(list(point_cloud2.read_points(msg, field_names=("x","y","z"), skip_nans=True)),
                       dtype=np.float32).reshape(-1, 3)
    np.save(out / f"{nearest:03d}_{name}_{ns}.npy", array)
    last.add(key)


subs = [rospy.Subscriber("/bievr_lio/odom", Odometry, odometry, queue_size=100)]
for topic in ("fine", "coarse", "registered"):
    subs.append(rospy.Subscriber(f"/bievr_lio/points/{topic}", PointCloud2, store, topic,
                                 queue_size=1, buff_size=16*1024*1024))
rospy.spin()
