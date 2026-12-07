#!/usr/bin/env python3
"""Visualize the actual subset consumed by native NDT."""
import csv
import importlib.util
from pathlib import Path

from visualization_msgs.msg import Marker
import numpy as np
import rospkg
import rospy

upstream = Path(rospkg.RosPack().get_path("p64_t12_replay"))/"live_enwide.py"
spec = importlib.util.spec_from_file_location("m1_frozen_enwide", upstream)
enwide = importlib.util.module_from_spec(spec)
spec.loader.exec_module(enwide)


class Live(enwide.t11.Live):
    def __init__(self):
        self.selection_reader = None
        self.has_selection = rospy.get_param("~selection", False)
        super().__init__()
        self.selection_status = rospy.Publisher("~m1_quality", Marker, queue_size=1)

    def published(self):
        before = self.processed_count
        super().published()
        if not self.has_selection or before == self.processed_count:
            return
        if self.selection_reader is None:
            self.selection_file = (self.track/"selection.csv").open()
            self.selection_reader = csv.DictReader(self.selection_file)
        for entry in self.path.poses[before:self.processed_count]:
            ns = entry.header.stamp.to_nsec()
            row = next(self.selection_reader)
            if int(row["stamp_ns"]) != ns:
                raise RuntimeError("misaligned M1 selection visualization")
            pose = entry.pose
            rotation = enwide.t11.legacy.bridge_module.Rotation.from_quat([
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
            translation = [pose.position.x, pose.position.y, pose.position.z]
            for kind, topic in (("_keep", "retained"), ("_drop", "removed")):
                path = self.track/(str(ns)+kind+".xyz")
                xyz = np.fromfile(path,dtype=np.float32).reshape(-1,3)
                self.publish_cloud(topic,rotation.apply(xyz)+translation if len(xyz) else xyz,ns)
                path.unlink()
            marker = Marker(header=entry.header,ns="m1_quality",id=0,type=Marker.TEXT_VIEW_FACING,
                            action=Marker.ADD)
            marker.pose.position.x,marker.pose.position.y,marker.pose.position.z=translation
            marker.pose.position.z+=.7
            marker.pose.orientation.w=1.
            marker.scale.z=.22
            marker.color.g=marker.color.a=1.
            ratio=int(row["actual_ndt_input"])/int(row["available"])
            status = row.get("status", "R1")
            budget = float(row.get("budget", ratio))
            marker.text = f'{status} {ratio:.1%} / {budget:.0%} budget  information {float(row["worst"]):.2f}'
            if int(row["fallback"]):
                marker.text+="  full-cloud fallback"
            self.selection_status.publish(marker)


enwide.t11.Live = Live
enwide.main()
