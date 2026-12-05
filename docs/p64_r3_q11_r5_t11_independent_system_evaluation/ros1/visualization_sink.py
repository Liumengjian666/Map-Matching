#!/usr/bin/env python3
"""Receive the RViz data topics to exercise real ROS1 serialization."""
from collections import Counter
import json
from pathlib import Path
import sys

from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Path as NavPath
import rospy
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker

counts=Counter()
out=Path(sys.argv[1])


def receive(message,topic):
    counts[topic]+=1
    if counts[topic]%25==1:
        save()


def save():
    out.write_text(json.dumps(dict(counts),indent=2)+"\n")


if __name__=="__main__":
    rospy.init_node("t11_serialization_sink")
    rospy.on_shutdown(save)
    subscriptions=[]
    for suffix,datatype in (("map",PointCloud2),("scan",PointCloud2),("trajectory",NavPath),
                            ("weak_axis",Marker),("risk_state",Marker),("candidates",PoseArray),
                            ("recovery_events",Marker)):
        topic="/r4_live/"+suffix
        subscriptions.append(rospy.Subscriber(topic,datatype,receive,callback_args=suffix,queue_size=50,
                                                buff_size=32*1024*1024))
    rospy.spin()
