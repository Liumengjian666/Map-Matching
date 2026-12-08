#!/usr/bin/env python3
"""Observe unmodified input topic arrivals and actual localization status messages."""
import csv
import sys
import time

import rospy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import UInt64MultiArray


def main():
    with open(sys.argv[1], "w", newline="", buffering=1) as stream:
        rows = csv.writer(stream, lineterminator="\n")
        rows.writerow(("kind","observer_wall_ns","bag_clock_ns","scan_end_ns","count","received","sync_pending","publisher_wall_ns"))
        rospy.init_node("m4_io_observation", anonymous=True)
        sim = [0]
        scan_count = [0]

        def clock(msg):
            sim[0] = msg.clock.to_nsec()

        def lidar(_):
            scan_count[0] += 1
            rows.writerow(("input",time.time_ns(),sim[0],0,scan_count[0],0,0,0))

        def output(msg):
            rows.writerow(("output",time.time_ns(),sim[0],*msg.data))

        subs=[rospy.Subscriber("/clock",Clock,clock,queue_size=100),
              rospy.Subscriber("/livox/lidar",rospy.AnyMsg,lidar,queue_size=1000,buff_size=2**26),
              rospy.Subscriber("/m4/io",UInt64MultiArray,output,queue_size=1000)]
        rospy.spin()
        for sub in subs:
            sub.unregister()

if __name__=="__main__":
    main()
