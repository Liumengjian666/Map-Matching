#!/usr/bin/env python3
"""Use the proven ROS1 sensor bridge to feed the T5 causal executable."""
from copy import deepcopy
import importlib.util
from pathlib import Path

import rospy
from visualization_msgs.msg import Marker

import os
import sys
root=Path(os.environ.get("T9_R5_WORKSPACE","/home/jian/p64_r3_q11_r5_ws"))/"docs"
work=root.parent
support = [
    work/"run/t3_strong_fine/read/docs/p64_r3_q11_r5_t2_regional_objective_preservation",
    work/"run/t2_regional/read/docs/p64_r3_q11_r5_fusionportable_translational_degeneracy",
    work/"run/t2_regional/read/docs/p64_r3_q11_strong_subspace_fine_geometric_discrimination",
]
paths = [str(path) for path in support]
sys.path[:0] = paths
os.environ["PYTHONPATH"] = os.pathsep.join(paths + [os.environ.get("PYTHONPATH", "")])
bridge=root/"p64_r3_q11_r4_map_guided_fine_geometry/ros1/live.py"
spec=importlib.util.spec_from_file_location("t5_inherited_ros_bridge",bridge)
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

class RecoveryLive(module.Live):
    def __init__(self):
        super().__init__()
        self.events = rospy.Publisher("~recovery_events", Marker, queue_size=10, latch=True)
        self.displayed = 0

    def published(self):
        super().published()
        for index in range(self.displayed, len(self.path.poses)):
            event_path = self.track / f"r2_{index}" / "t9_recovery.txt"
            if not event_path.is_file():
                continue
            status = event_path.read_text().split()
            if len(status) != 3:
                continue
            entry = self.path.poses[index]
            marker = Marker(header=entry.header, ns="t9_recovery", id=index,
                            type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
            marker.pose = deepcopy(entry.pose)
            marker.pose.position.z += .45
            marker.pose.orientation.x = marker.pose.orientation.y = marker.pose.orientation.z = 0.
            marker.pose.orientation.w = 1.
            marker.scale.z = .2
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., .7, .2, 1.
            marker.lifetime = rospy.Duration(1.)
            marker.text = f"{status[0]} {status[1]} switch={status[2]}"
            self.events.publish(marker)
        self.displayed = len(self.path.poses)


if __name__=="__main__":
    rospy.init_node("r4_live")
    node=RecoveryLive()
    node.loop()
    rospy.spin()
