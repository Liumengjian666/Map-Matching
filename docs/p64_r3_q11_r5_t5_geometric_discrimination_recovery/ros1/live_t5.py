#!/usr/bin/env python3
"""Use the proven ROS1 sensor bridge to feed the T5 causal executable."""
import importlib.util
from pathlib import Path

import rospy

root=Path(__file__).resolve().parents[2]
bridge=root/"p64_r3_q11_r4_map_guided_fine_geometry/ros1/live.py"
spec=importlib.util.spec_from_file_location("t5_inherited_ros_bridge",bridge)
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

if __name__=="__main__":
    rospy.init_node("r4_live")
    node=module.Live()
    node.loop()
    rospy.spin()
