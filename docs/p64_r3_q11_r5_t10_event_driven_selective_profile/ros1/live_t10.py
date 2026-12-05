#!/usr/bin/env python3
"""Expose real causal outputs, input backlog and the recovery state in ROS1."""
from copy import deepcopy
import csv
import importlib.util
import os
from pathlib import Path
import sys
import time

from geometry_msgs.msg import Point
import rospy
from visualization_msgs.msg import Marker

work = Path(os.environ.get("T9_R5_WORKSPACE","/home/jian/p64_r3_q11_r5_ws"))
bridge = work/"docs/p64_r3_q11_r4_map_guided_fine_geometry/ros1/live.py"
support = [
    work/"run/t3_strong_fine/read/docs/p64_r3_q11_r5_t2_regional_objective_preservation",
    work/"run/t2_regional/read/docs/p64_r3_q11_r5_fusionportable_translational_degeneracy",
    work/"run/t2_regional/read/docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination",
]
paths = [str(path) for path in support]
sys.path[:0] = paths
os.environ["PYTHONPATH"] = os.pathsep.join(paths + [os.environ.get("PYTHONPATH","")])
spec = importlib.util.spec_from_file_location("t10_inherited_ros_bridge",bridge)
bridge_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge_module)


class Live(bridge_module.Live):
    def __init__(self):
        self.arrivals = {}
        self.accepted_count = 0
        self.latest_stamp = 0
        self.processed_count = 0
        self.previous_output = None
        self.previous_stamp = None
        self.peak_backlog = 0
        super().__init__()
        self.risk_marker = rospy.Publisher("~risk_state",Marker,queue_size=10,latch=True)
        self.recovery_marker = rospy.Publisher("~recovery_events",Marker,queue_size=10,latch=True)
        self.telemetry = (self.root/"timing.csv").open("w",buffering=1)
        self.writer = csv.writer(self.telemetry,lineterminator="\n")
        self.writer.writerow(["frame","stamp_ns","arrival_mono_ns","output_mono_ns","latency_ms",
                              "backlog","peak_backlog","stamp_lag_ms","output_gap_ms","sensor_step_ms",
                              "risk_state","risk_reason","search","admitted","guard"])

    def observe_scan(self,message):
        stamp = message.header.stamp.to_nsec()
        arrived = time.monotonic_ns()
        before = self.seen
        super().observe_scan(message)
        if self.seen > before:
            self.arrivals[stamp] = arrived
            self.latest_stamp = max(self.latest_stamp,stamp)
            self.accepted_count += 1
            self.peak_backlog = max(self.peak_backlog,self.accepted_count-self.processed_count)

    def publish_state(self,index,entry,status):
        state,reason,ax,ay,az,search,admitted,guard=status
        marker=Marker(header=entry.header,ns="t10_risk",id=0,type=Marker.TEXT_VIEW_FACING,action=Marker.ADD)
        marker.pose=deepcopy(entry.pose)
        marker.pose.position.z+=.44
        marker.pose.orientation.x=marker.pose.orientation.y=marker.pose.orientation.z=0.
        marker.pose.orientation.w=1.
        marker.scale.z=.19
        marker.color.r,marker.color.g,marker.color.b,marker.color.a=(0.,1.,0.,1.) if state=="0" else (1.,.65,0.,1.)
        marker.text=f"S{state} {reason}"
        self.risk_marker.publish(marker)
        if search=="1":
            recovery=deepcopy(marker)
            recovery.id=index
            recovery.ns="t10_recovery"
            recovery.pose.position.z+=.20
            recovery.lifetime=rospy.Duration(2.)
            recovery.text=f"{guard} accepted={admitted}"
            self.recovery_marker.publish(recovery)
        elif state!="0":
            arrow=Marker(header=entry.header,ns="t10_weak",id=0,type=Marker.ARROW,action=Marker.ADD)
            arrow.pose.orientation.w=1.
            p=entry.pose.position
            arrow.points=[deepcopy(p),Point(p.x+float(ax),p.y+float(ay),p.z+float(az))]
            arrow.scale.x,arrow.scale.y,arrow.scale.z=.04,.09,.15
            arrow.color.r,arrow.color.g,arrow.color.a=1.,.5,1.
            arrow.lifetime=rospy.Duration(1.)
            self.weak_pub.publish(arrow)

    def published(self):
        super().published()
        for index in range(self.processed_count,len(self.path.poses)):
            now=time.monotonic_ns()
            entry=self.path.poses[index]
            stamp=entry.header.stamp.to_nsec()
            arrival=self.arrivals.pop(stamp,None)
            risk_file=self.track/f"t10_risk_{index}.txt"
            status=risk_file.read_text().split() if risk_file.is_file() else None
            if not status or len(status)!=8:
                status=["0","NATIVE_ONLY","1","0","0","0","0","NOT_RUN"]
            if arrival is not None:
                self.writer.writerow([index,stamp,arrival,now,(now-arrival)/1e6,
                    max(0,self.accepted_count-index-1),self.peak_backlog,max(0,self.latest_stamp-stamp)/1e6,
                    (now-self.previous_output)/1e6 if self.previous_output is not None else "",
                    (stamp-self.previous_stamp)/1e6 if self.previous_stamp is not None else "",
                    *status[:2],*status[5:]])
            self.previous_output=now
            self.previous_stamp=stamp
            self.publish_state(index,entry,status)
        self.processed_count=len(self.path.poses)


if __name__=="__main__":
    rospy.init_node("r4_live")
    node=Live()
    node.loop()
    rospy.spin()
